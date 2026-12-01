# 实船推进适配节点：订阅航控的 thrusters/{left,right}_thrust_cmd，按固定频率经 PCA9685 输出电调脉宽。
"""ROS 2 node that forwards normalized thruster commands to PCA9685 ESC channels.

The node owns no control logic. It arms the ESCs at neutral, stops both motors
when either command goes stale, and writes neutral on shutdown. With
coast_on_brake it also holds neutral while navigation_status reports active
braking, so a forward-only-minded boat coasts instead of reversing on 0332. A killed process
cannot do the latter: the PCA9685 keeps its last pulse, so bench tests must keep
propellers off or a hardware kill switch within reach.
"""
import json
import time

from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float32, String

from usv_navigation.node_runner import run_node

from .pca9685 import PCA9685, LinuxI2CDevice
from .pulse import PulseConfig, PulseScheduler

PARAMETERS = {
    "dry_run": False,
    "i2c_bus": 7,
    "i2c_address": 0x41,
    "pwm_frequency": 50.0,
    "oscillator_hz": 25_000_000.0,
    "left_channel": 1,
    "right_channel": 0,
    "left_inverted": False,
    "right_inverted": False,
    "neutral_us": 1500.0,
    "forward_max_us": 2000.0,
    "reverse_min_us": 1000.0,
    "allow_reverse": False,
    "deadband_us": 0.0,
    # Largest pulse change per output tick; stopping (neutral) is never limited. 0 disables it.
    "max_step_us": 0.0,
    "command_timeout": 0.5,
    "arm_time": 3.0,
    "output_rate": 20.0,
    # 实船电调的刹车方式：true 时导航处于刹停（0332 主动刹车）期间两路只给中位，船靠阻力滑行停下，不反转。
    "coast_on_brake": False,
}
# navigation_status 里表示刹停的状态；超过 COAST_STATUS_TIMEOUT 秒没收到状态就不再认为在刹停。
# STOPPING 是 0332 受理后、刹车控制器第一拍之前的约 1 秒（11-26 实测这 1 秒里漏出过 1560 us 的反转）。
COAST_STATES = frozenset({"STOPPING", "BRAKING", "BRAKE_BLOCKED"})
COAST_STATUS_TIMEOUT = 2.0


# 节点本体：参数校验 → 打开驱动（dry_run 时不碰硬件）→ 立即写中位 → 定时输出并发布状态。
class ThrusterPwmNode(Node):
    """Forward left/right thrust commands to two ESC channels."""

    # 声明并校验参数，建立订阅、状态发布与稳态时钟定时器。
    def __init__(self, **kwargs):
        super().__init__("thruster_pwm", **kwargs)
        values = {name: self.declare_parameter(name, default).value
                  for name, default in PARAMETERS.items()}
        self.config = PulseConfig(
            neutral_us=float(values["neutral_us"]), forward_max_us=float(values["forward_max_us"]),
            reverse_min_us=float(values["reverse_min_us"]), allow_reverse=bool(values["allow_reverse"]),
            deadband_us=float(values["deadband_us"]))
        if not 1.0 <= float(values["output_rate"]) <= 200.0:
            raise ValueError("output_rate must lie in [1, 200] Hz")
        channels = (int(values["left_channel"]), int(values["right_channel"]))
        if channels[0] == channels[1] or not all(0 <= channel < 16 for channel in channels):
            raise ValueError("left_channel and right_channel must be distinct PCA9685 channels")
        self.channels = dict(zip(PulseScheduler.SIDES, channels))
        self.dry_run = bool(values["dry_run"])
        self.scheduler = PulseScheduler(
            self.config, float(values["command_timeout"]), float(values["arm_time"]), time.monotonic(),
            bool(values["left_inverted"]), bool(values["right_inverted"]), float(values["max_step_us"]))
        self.driver = None
        if not self.dry_run:
            device = LinuxI2CDevice(int(values["i2c_bus"]), int(values["i2c_address"]))
            try:
                self.driver = PCA9685(device, float(values["pwm_frequency"]), float(values["oscillator_hz"]))
            except Exception:
                device.close()
                raise
        self.state = ""
        self.pulses = (self.config.neutral_us, self.config.neutral_us)
        self.write_errors = 0
        self._write(*self.pulses)
        for side in PulseScheduler.SIDES:
            self.create_subscription(Float32, f"thrusters/{side}_thrust_cmd",
                                     lambda message, side=side: self._on_command(side, message), 1)
        self.coast_on_brake = bool(values["coast_on_brake"])
        self.nav_state, self.nav_state_at, self.coasting = "", None, False
        self.brake_latched, self.report_at = False, None
        if self.coast_on_brake:
            # Best effort matches both reliable and best-effort status publishers.
            self.create_subscription(String, "navigation_status", self._on_navigation_status,
                                     qos_profile_sensor_data)
            # navigation_status lags the control loop: 11-26 the first ~0.4 s of 0332 braking still
            # reversed at 1532 us. The control report says STOPPING before its first braking tick.
            from usv_navigation_interfaces.msg import ControlReport
            self.create_subscription(ControlReport, "navigation/control_report", self._on_control_report, 10)
        self.status_pub = self.create_publisher(String, "thrusters/pwm_status", 1)
        self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(1.0 / float(values["output_rate"]), self._tick, clock=self.steady_clock)
        target = "dry run (no I2C writes)" if self.dry_run else (
            f"PCA9685 bus {values['i2c_bus']} addr 0x{int(values['i2c_address']):02x} "
            f"{self.driver.frequency_hz:.2f} Hz")
        self.get_logger().info(
            f"thruster_pwm ready: {target}; left ch{channels[0]}, right ch{channels[1]}, "
            f"neutral {self.config.neutral_us:.0f} us, forward {self.config.forward_max_us:.0f} us, "
            f"reverse {'%.0f us' % self.config.reverse_min_us if self.config.allow_reverse else 'disabled'}, "
            f"arming {values['arm_time']} s, "
            f"max step {'%.0f us/tick' % self.scheduler.max_step_us if self.scheduler.max_step_us > 0 else 'unlimited'}, "
            f"coast on brake {'on' if self.coast_on_brake else 'off'}")

    # 记录某一路命令的值和收到时刻（单调时钟）；刹停滑行期间命令按 0 记，仍算新鲜命令。
    def _on_command(self, side, message):
        now = time.monotonic()
        self.scheduler.command(side, 0.0 if self._coasting(now) else message.data, now)

    # 记下导航状态（JSON 的 state 字段）及收到时刻；解析不了的消息忽略。
    def _on_navigation_status(self, message):
        try:
            state = json.loads(message.data).get("state", "")
        except (ValueError, AttributeError):
            return
        self.nav_state, self.nav_state_at = str(state), time.monotonic()

    # 航控报告进入 0332 刹停（STOPPING）就锁住滑行，直到报告离开刹停状态；航行中的安全制动不经过 STOPPING，不受影响。
    def _on_control_report(self, message):
        state = str(message.state)
        if state == "STOPPING":
            self.brake_latched = True
        elif state not in COAST_STATES:
            self.brake_latched = False
        self.report_at = time.monotonic()

    # 是否处于刹停滑行：开关打开，且导航状态或航控报告表明在 0332 刹停中，状态足够新。
    def _coasting(self, now):
        if not self.coast_on_brake:
            return False
        by_status = (self.nav_state in COAST_STATES and self.nav_state_at is not None
                     and now - self.nav_state_at <= COAST_STATUS_TIMEOUT)
        by_report = (self.brake_latched and self.report_at is not None
                     and now - self.report_at <= COAST_STATUS_TIMEOUT)
        return by_status or by_report

    # 每拍算出两路脉宽、写芯片、发布状态；状态变化时记一条日志。
    def _tick(self):
        now = time.monotonic()
        coasting = self._coasting(now)
        if coasting != self.coasting:
            self.coasting = coasting
            self.get_logger().info("刹停：两路回中位滑行，不反转" if coasting else "刹停滑行结束，恢复按命令输出")
        if coasting:
            # Commands that arrived before the status changed must not keep reversing.
            for side in PulseScheduler.SIDES:
                if self.scheduler.latest[side] is not None:
                    self.scheduler.command(side, 0.0, self.scheduler.latest[side][1])
        left, right, state = self.scheduler.output(now)
        self._write(left, right)
        if state != self.state:
            self.get_logger().info(f"thruster_pwm state {self.state or 'START'} -> {state}")
            self.state = state
        self.status_pub.publish(String(data=json.dumps({
            "state": state, "dry_run": self.dry_run, "left_us": round(left, 1), "right_us": round(right, 1),
            "write_errors": self.write_errors, "coasting": coasting}, separators=(",", ":"))))

    # 两路一起写入；I2C 出错只计数并节流告警，下一拍继续重试。
    def _write(self, left, right):
        self.pulses = (left, right)
        if self.driver is None:
            return
        try:
            self.driver.set_pulse_us(self.channels["left"], left)
            self.driver.set_pulse_us(self.channels["right"], right)
        except OSError as error:
            self.write_errors += 1
            self.get_logger().error(f"PCA9685 write failed: {error}", throttle_duration_sec=2.0)

    # 退出前把两路写回中位再关闭设备，防止电机保持最后一拍的转速。
    def destroy_node(self):
        try:
            self._write(self.config.neutral_us, self.config.neutral_us)
        finally:
            if self.driver is not None:
                self.driver.close()
                self.driver = None
        return super().destroy_node()


# 可执行入口：统一的 ROS 生命周期，SIGTERM 也会走 destroy_node 写中位。
def main(args=None):
    run_node(ThrusterPwmNode, args)


if __name__ == "__main__":
    main()
