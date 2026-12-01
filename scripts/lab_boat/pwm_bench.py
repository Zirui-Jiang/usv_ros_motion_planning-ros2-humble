"""台架试转：在进程内启动真实的 thruster_pwm 节点（写 I2C），按固定剧本发左右推力命令。

一次只转一路、小油门、每档后回中位；剧本结束或异常退出都由节点写回中位。
"""
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import Float32

from usv_thruster_pwm.node import ThrusterPwmNode

ARM_TIME = 5.0
# (说明, 左命令, 右命令, 秒)
PROFILE = [
    ("上电解锁：两路中位", 0.0, 0.0, ARM_TIME + 5.0),
    ("只转左桨 正转 +0.15", 0.15, 0.0, 3.0),
    ("停", 0.0, 0.0, 2.0),
    ("只转右桨 正转 +0.15", 0.0, 0.15, 3.0),
    ("停", 0.0, 0.0, 2.0),
    ("两桨同时 正转 +0.25", 0.25, 0.25, 3.0),
    ("停", 0.0, 0.0, 2.0),
    ("只转左桨 反转 -0.15", -0.15, 0.0, 3.0),
    ("停", 0.0, 0.0, 2.0),
    ("只转右桨 反转 -0.15", 0.0, -0.15, 3.0),
    ("停（结束）", 0.0, 0.0, 2.0),
]


def main():
    rclpy.init()
    pwm = ThrusterPwmNode(parameter_overrides=[
        Parameter("dry_run", value=False), Parameter("allow_reverse", value=True),
        Parameter("reverse_min_us", value=1000.0), Parameter("arm_time", value=ARM_TIME)])
    driver = Node("pwm_bench_driver", namespace=pwm.get_namespace())
    pubs = {side: driver.create_publisher(Float32, f"thrusters/{side}_thrust_cmd", 1) for side in ("left", "right")}
    executor = SingleThreadedExecutor()
    executor.add_node(pwm)
    executor.add_node(driver)
    start = time.monotonic()
    try:
        for label, left, right, seconds in PROFILE:
            phase_start = time.monotonic()
            reported = False
            next_publish = 0.0
            while time.monotonic() - phase_start < seconds:
                now = time.monotonic()
                if now >= next_publish:
                    pubs["left"].publish(Float32(data=left))
                    pubs["right"].publish(Float32(data=right))
                    next_publish = now + 0.05
                executor.spin_once(timeout_sec=0.01)
                if not reported and now - phase_start > 0.8:
                    reported = True
                    l_us, r_us = pwm.pulses
                    print(f"t={now - start:5.1f}s  {label:<22} 左 {l_us:6.1f} us  右 {r_us:6.1f} us  "
                          f"状态 {pwm.state}  I2C 错误 {pwm.write_errors}", flush=True)
    finally:
        pwm.destroy_node()  # writes neutral on both channels
        driver.destroy_node()
        rclpy.shutdown()
        print("已写回中位 1500 us，测试结束", flush=True)


if __name__ == "__main__":
    main()
