# 使用真实 ROS 消息和人工传感器输入验证独立控制节点的会话、停车、参数与时钟边界。
"""Control-side ROS contracts using real messages, including ADRC lifecycle."""
import importlib
import json
import math
import time
import uuid
from contextlib import contextmanager

import pytest

rclpy = pytest.importorskip('rclpy')
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, DurabilityPolicy
from nav_msgs.msg import Odometry
from nav2_msgs.msg import Costmap
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Float32


class ControlHarness:
    def __init__(self, simulated=True, extra_args=()):
        try:
            control_module = importlib.import_module('usv_control.control')
        except ModuleNotFoundError as error:
            pytest.fail('Independent control node is not available: ' + str(error))
        from usv_navigation_interfaces.msg import (NavigationReference, ModuleHeartbeat, ControlReport,
                                                   ThrusterCommand, TrajectoryPoint)
        self.Reference, self.Heartbeat, self.Point = NavigationReference, ModuleHeartbeat, TrajectoryPoint
        self.namespace = 'control_' + uuid.uuid4().hex[:10]
        rclpy.init(args=['--ros-args', '-r', '__ns:=/' + self.namespace,
                        '-p', 'use_sim_time:=' + str(simulated).lower(), *extra_args])
        self.control = control_module.ControlNode()
        self.driver = Node('test_driver')
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.control)
        self.executor.add_node(self.driver)
        self.reference_pub = self.driver.create_publisher(NavigationReference, 'navigation/reference', 10)
        self.heartbeat_pub = self.driver.create_publisher(ModuleHeartbeat, 'navigation/heartbeat', 10)
        self.odom_pub = self.driver.create_publisher(Odometry, 'odom', 1)
        self.map_pub = self.driver.create_publisher(Costmap, 'costmap_raw',
                         QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.clock_pub = self.driver.create_publisher(Clock, '/clock', 10)
        self.left, self.right, self.reports, self.vector = [], [], [], []
        self.subscriptions = [
            self.driver.create_subscription(Float32, 'thrusters/left_thrust_cmd', self.left.append, 10),
            self.driver.create_subscription(Float32, 'thrusters/right_thrust_cmd', self.right.append, 10),
            self.driver.create_subscription(ControlReport, 'navigation/control_report', self.reports.append, 10),
            self.driver.create_subscription(ThrusterCommand, 'thrusters/vector_cmd', self.vector.append, 10),
        ]
        self.sessions = {'decision': 'planner-one', 'perception': 'perception-one'}
        self.heartbeat_sequence = 0
        self.sequence = 0
        self.simulated, self.simulated_time = simulated, 10.0
        self.x, self.y, self.speed = 0., 0., 0.
        self.yaw_rate = 0.
        self.block = False
        self.blocked_cells = []
        self.active_reference = None

    def close(self):
        self.executor.shutdown()
        self.control.destroy_node()
        self.driver.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    def spin(self, duration=.035):
        end = time.monotonic() + duration
        while time.monotonic() < end:
            self.executor.spin_once(timeout_sec=.002)

    def step(self, odom=True, grid=True, clock=True, heartbeat=True, reference=False):
        if self.simulated and clock:
            self.simulated_time += .05
            msg = Clock()
            msg.clock.sec = int(self.simulated_time)
            msg.clock.nanosec = round((self.simulated_time % 1) * 1e9)
            self.clock_pub.publish(msg)
            self.spin(.005)
        stamp = self.control.get_clock().now().to_msg()
        if heartbeat:
            self.heartbeat_sequence += 1
            for role, session in self.sessions.items():
                msg = self.Heartbeat(module=role, session=session, sequence=self.heartbeat_sequence, ready=True)
                self.heartbeat_pub.publish(msg)
        if odom:
            msg = Odometry()
            msg.header.frame_id = self.namespace + '/map'
            msg.header.stamp = stamp
            msg.child_frame_id = self.namespace + '/base_link'
            msg.pose.pose.position.x, msg.pose.pose.position.y = self.x, self.y
            msg.pose.pose.orientation.w = 1.
            msg.twist.twist.linear.x = self.speed
            msg.twist.twist.angular.z = self.yaw_rate
            self.odom_pub.publish(msg)
        if grid:
            msg = Costmap()
            msg.header.frame_id = self.namespace + '/map'
            msg.header.stamp = stamp
            msg.metadata.size_x = msg.metadata.size_y = 80
            msg.metadata.resolution = .25
            msg.metadata.origin.position.x = msg.metadata.origin.position.y = -10.
            msg.metadata.origin.orientation.w = 1.
            msg.data = [0] * 6400
            if self.block:
                msg.data[44 * 80 + 44] = 254
            for column, row in self.blocked_cells:
                msg.data[row * 80 + column] = 254
            self.map_pub.publish(msg)
        if isinstance(reference, str):
            self.send_reference(motion_reference(self, reference, task=self.control.task_id or 1))
        elif reference:
            self.send_reference()
        self.spin()

    def until(self, predicate, timeout=4., **kwargs):
        end = time.monotonic() + timeout
        while not predicate() and time.monotonic() < end:
            self.step(**kwargs)
        assert predicate(), (self.control.mode, self.control.reason, dict(self.control.counters))

    def reference(self, task=1, active=True, parameters=None, goal=(5., 0.), points=True):
        self.sequence += 1
        msg = self.Reference()
        msg.header.stamp = self.control.get_clock().now().to_msg()
        msg.header.frame_id = self.namespace + '/map'
        msg.planner_session = self.sessions['decision']
        msg.control_session = self.control.session
        msg.perception_session = self.sessions['perception']
        msg.task_id, msg.revision, msg.sequence = task, 1, self.sequence
        msg.active = active
        msg.goal.x, msg.goal.y = goal
        msg.state = 'WAITING_REFERENCE' if active else 'CANCELLED'
        msg.parameters_json = json.dumps(self.control.config if parameters is None else parameters)
        msg.trajectory_stamp = self.control.now_seconds()
        msg.trajectory_frame = self.namespace + '/map'
        if points:
            msg.points = [self.Point(time=0., s=0., x=0., y=0., theta=0., kappa=0., velocity=.8, acceleration=0.),
                          self.Point(time=10., s=8., x=8., y=0., theta=0., kappa=0., velocity=.8, acceleration=0.)]
        return msg

    def send_reference(self, message=None):
        message = self.reference() if message is None else message
        self.active_reference = message
        self.reference_pub.publish(message)
        return message

    def ready(self):
        self.until(lambda: self.control.state is not None and self.control.grid is not None
                   and self.control.peers_ready('decision', 'perception'))


@contextmanager
def control_harness(**kwargs):
    harness = None
    try:
        harness = ControlHarness(**kwargs)
        yield harness
    finally:
        if harness is not None:
            harness.close()
        elif rclpy.ok():
            rclpy.shutdown()


# 验证跟踪后取消归零，旧序号或错误控制会话不能恢复任务。
@pytest.mark.parametrize("algorithm", ["pid", "adrc"])
def test_control_tracks_then_cancels_and_rejects_old_identity_or_sequence(algorithm):
    with control_harness(extra_args=('-p', 'usv_simulation.controller.controller_name:=' + algorithm)) as h:
        h.ready()
        original = h.send_reference()
        h.until(lambda: any(x.data > 0 for x in h.left))
        assert h.control.trajectory.stamp == original.trajectory_stamp
        stop = h.reference(task=2, active=False, points=False)
        h.send_reference(stop)
        h.until(lambda: h.reports and h.reports[-1].reference_sequence == stop.sequence
                and h.reports[-1].state == 'CANCELLED')
        h.left.clear()
        h.send_reference(original)
        wrong = h.reference(task=3)
        wrong.control_session = 'retired-control'
        h.send_reference(wrong)
        for _ in range(8):
            h.step()
        assert h.left and all(x.data == 0. for x in h.left)
        assert h.reports[-1].task_id == 2


# 桨角/转速话题与归一化推力同源：跟踪时转速对应左右桨命令、桨角为零，取消后转速归零。
def test_vector_command_follows_normalized_thrust_and_zeros_after_cancel():
    def force(rpm):
        return 0.5 * 1000.0 * 0.259 ** 4 * math.copysign((rpm / 60.0) ** 2, rpm)

    with control_harness(extra_args=('-p', 'usv_simulation.controller.controller_name:=adrc')) as h:
        h.ready()
        h.send_reference()
        h.until(lambda: any(v.left_rpm > 0 and v.right_rpm > 0 for v in h.vector))
        moving = next(v for v in reversed(h.vector) if v.left_rpm > 0)
        assert moving.mode == 0 and moving.left_angle == moving.right_angle == 0.
        assert moving.header.frame_id == h.namespace + '/base_link'
        max_force = h.control.model.max_force
        assert any(abs(force(moving.left_rpm) - x.data * max_force) < 1e-3 for x in h.left)
        stop = h.reference(task=2, active=False, points=False)
        h.send_reference(stop)
        h.until(lambda: h.reports and h.reports[-1].reference_sequence == stop.sequence
                and h.reports[-1].state == 'CANCELLED')
        for _ in range(3):
            h.step()
        h.vector.clear()
        for _ in range(5):
            h.step()
        assert h.vector and all(v.left_rpm == v.right_rpm == 0. for v in h.vector)
        assert h.control.counters['thruster_output_errors'] == 0


# Station keeping must consume its own read-only ADRC parameter section,
# independent of the ordinary navigation controller selection.
def test_station_adrc_parameters_are_injected_into_holding_controller():
    with control_harness(extra_args=(
            '-p', 'usv_simulation.controller.station_adrc_controller.k_p_speed:=17.0',
            '-p', 'usv_simulation.controller.station_adrc_controller.command_limit:=0.25')) as h:
        assert h.control.station_controller.config['k_p_speed'] == pytest.approx(17.0)
        assert h.control.station_controller.config['command_limit'] == pytest.approx(.25)


# 热参数在控制拍应用，PID 积分历史保持不变。
def test_control_applies_hot_parameters_on_tick_without_resetting_pid():
    with control_harness() as h:
        from usv_navigation.configuration import C, T
        h.ready()
        h.send_reference()
        h.until(lambda: h.control.mode == 'NAVIGATING')
        h.control.control_timer.cancel()
        h.control.controller.integral_speed = .123
        cfg = dict(h.control.config)
        cfg[C + 'pid_controller.k_p_speed'] = 4.
        cfg[T + 'los.lookahead_distance'] = 2.
        updated = h.reference(parameters=cfg, points=False)
        h.send_reference(updated)
        h.until(lambda: h.control.reference_sequence == updated.sequence)
        assert h.control.controller.config['k_p_speed'] == 2.
        assert h.control.controller.integral_speed == .123
        h.control.control_timer.reset()
        h.until(lambda: h.control.controller.config['k_p_speed'] == 4.)
        assert h.control.controller.integral_speed == .123
        assert h.control.trajectory is None


# 当前船体碰撞撤销参考但保留任务，安全后新参考可恢复。
def test_current_footprint_block_revokes_reference_without_finishing_task():
    with control_harness() as h:
        h.ready()
        h.send_reference()
        h.until(lambda: h.control.mode == 'NAVIGATING')
        h.y, h.block = .6, True
        h.until(lambda: h.reports and h.reports[-1].revoke_reference)
        report = h.reports[-1]
        assert report.state == 'CURRENT_FOOTPRINT_BLOCKED'
        assert not report.task_finished and h.control.goal is not None
        assert report.left == report.right == 0.
        h.y, h.block = 0., False
        h.send_reference()
        h.until(lambda: h.control.mode == 'NAVIGATING')


# 完成任务与对端重启后旧任务号不能重新激活。
def test_finished_task_and_peer_restart_require_new_task():
    with control_harness() as h:
        h.ready()
        completed = h.reference(goal=(.1, 0.))
        h.send_reference(completed)
        h.until(lambda: h.reports and h.reports[-1].task_finished)
        h.left.clear()
        h.send_reference(h.reference(task=1))
        for _ in range(6):
            h.step()
        assert h.left and all(x.data == 0. for x in h.left)
        h.send_reference(h.reference(task=2))
        h.until(lambda: h.control.mode == 'NAVIGATING')
        h.sessions['perception'] = 'perception-two'
        h.until(lambda: h.control.goal is None)
        h.left.clear()
        h.send_reference(h.reference(task=2))
        for _ in range(6):
            h.step()
        assert h.left and all(x.data == 0. for x in h.left)
        h.send_reference(h.reference(task=3))
        h.until(lambda: h.control.mode == 'NAVIGATING')


# 临时状态过期和仿真暂停归零，时钟倒退清理任务。
@pytest.mark.parametrize("algorithm", ["pid", "adrc"])
def test_control_pauses_clock_and_recovers_temporary_state_loss(algorithm):
    with control_harness(simulated=True, extra_args=('-p', 'usv_simulation.controller.controller_name:=' + algorithm)) as h:
        h.ready()
        h.send_reference()
        h.until(lambda: h.control.mode == 'NAVIGATING')
        # 节点状态先于本拍报告改变；等收到该状态的报告再核对推力，避免读到上一拍报告。
        h.until(lambda: h.reports and h.reports[-1].state == 'WAITING_STATE', odom=False, reference=True)
        assert h.reports[-1].left == h.reports[-1].right == 0.
        if algorithm == 'adrc':
            assert h.control.controller.speed_loop.integral_speed == 0.
            assert h.control.controller.heading_loop.heading_filter.position_history == []
        h.until(lambda: h.control.mode == 'NAVIGATING', reference=True)
        h.until(lambda: h.reports and h.reports[-1].state == 'SIMULATION_PAUSED', clock=False)
        assert h.reports[-1].left == h.reports[-1].right == 0.
        h.until(lambda: h.control.mode == 'NAVIGATING', reference=True)
        h.simulated_time = 1.
        h.until(lambda: h.reports and h.reports[-1].clock_reset, odom=False, grid=False)
        assert h.control.goal is None and h.control.trajectory is None


@pytest.mark.parametrize('algorithm', ['pid', 'lqr', 'adrc'])
def test_control_waits_for_clock_sample_without_cutting_thrust_or_reintegrating(algorithm):
    """A slow Gazebo clock may stay unchanged across several wall timer ticks."""
    with control_harness(extra_args=('-p', 'usv_simulation.controller.controller_name:=' + algorithm)) as h:
        h.ready()
        h.send_reference()
        h.until(lambda: h.control.mode == 'NAVIGATING')
        h.control.control_timer.cancel()
        for _ in range(5):
            h.step()
            h.control._control()
            previous = h.control.last_published_command
            assert previous.left > 0 and previous.right > 0
            if algorithm == 'adrc':
                core = h.control.controller
                integral = core.speed_loop.integral_speed
                history = list(core.heading_loop.heading_filter.position_history)
            # Same ROS time, no new observation: keep output, never run the core twice.
            h.control._control()
            assert h.control.mode == 'NAVIGATING'
            assert h.control.last_published_command == previous
            if algorithm == 'adrc':
                assert core.speed_loop.integral_speed == integral
                assert core.heading_loop.heading_filter.position_history == history
        # A sustained clock stop still zeros thrust and resets ADRC history.
        h.control.last_clock_progress_wall -= .6
        h.control._control()
        assert h.control.mode == 'SIMULATION_PAUSED'
        assert h.control.last_published_command.left == h.control.last_published_command.right == 0.
        if algorithm == 'adrc':
            assert core.speed_loop.integral_speed == 0.
            assert core.heading_loop.heading_filter.position_history == []
        h.step()
        h.control._control()
        assert h.control.mode == 'NAVIGATING'
        assert h.control.last_published_command.left > 0


# 对端发现前的空会话参考不能在之后自动生效。
def test_reference_before_peer_discovery_cannot_activate_when_peers_appear():
    with control_harness() as h:
        h.spin(.1)
        message = h.reference()
        message.planner_session = message.perception_session = ''
        h.send_reference(message)
        h.spin(.1)
        h.ready()
        h.left.clear()
        for _ in range(6):
            h.step()
        assert h.left and all(x.data == 0. for x in h.left)
        assert h.control.goal is None


# 不可热改参数不一致导致停止，不能继续旧参考。
def test_immutable_configuration_mismatch_stops_instead_of_using_old_reference():
    with control_harness() as h:
        h.ready()
        h.send_reference()
        h.until(lambda: h.control.mode == 'NAVIGATING')
        cfg = dict(h.control.config)
        cfg['navigation.footprint_length'] = 3.
        h.send_reference(h.reference(parameters=cfg))
        h.until(lambda: h.control.mode == 'CONFIG_MISMATCH')
        h.left.clear()
        for _ in range(6):
            h.step()
        assert h.left and all(x.data == 0. for x in h.left)
        assert h.control.config['navigation.footprint_length'] == 2.2


# 通过 ROS 初始参数选择 LQR 并保留指定预瞄值。
@pytest.mark.parametrize("algorithm", ["lqr", "adrc"])
def test_initial_ros_parameters_select_controller(algorithm):
    from usv_navigation.configuration import C
    with control_harness(extra_args=('-p', C + 'controller_name:=' + algorithm,
                                     '-p', C + algorithm + '_controller.lookahead_time:=1.2')) as h:
        h.ready()
        h.send_reference()
        h.until(lambda: any(x.data > 0. for x in h.left))
        assert h.control.controller_name == algorithm
        assert h.control.controller.config['lookahead_time'] == 1.2


def test_adrc_duplicate_odometry_does_not_advance_core_and_new_task_resets():
    with control_harness(extra_args=('-p', 'usv_simulation.controller.controller_name:=adrc')) as h:
        h.ready()
        h.send_reference()
        h.until(lambda: h.control.mode == 'NAVIGATING')
        h.control.control_timer.cancel()
        algorithm = h.control.controller
        # 先消费当前输入并拍摄历史；随后仅推时钟，故同一 odom 会被多拍读取。
        h.step()
        h.control._control()
        history = list(algorithm.heading_loop.heading_filter.position_history)
        integral = algorithm.speed_loop.integral_speed
        for _ in range(3):
            h.step(odom=False)
            h.control._control()
        assert algorithm.heading_loop.heading_filter.position_history == history
        assert algorithm.speed_loop.integral_speed == integral
        rolling = h.reference(task=1)
        h.send_reference(rolling)
        h.until(lambda: h.control.reference_sequence == rolling.sequence)
        assert algorithm.heading_loop.heading_filter.position_history == history
        fresh = h.reference(task=2)
        h.send_reference(fresh)
        h.until(lambda: h.control.reference_sequence == fresh.sequence)
        assert algorithm.heading_loop.heading_filter.position_history == []
        assert algorithm.speed_loop.integral_speed == 0.


@pytest.mark.parametrize('interruption', ['waiting', 'invalid', 'config'])
def test_adrc_brief_reference_interruption_resets_before_next_tick(interruption):
    with control_harness(extra_args=('-p', 'usv_simulation.controller.controller_name:=adrc')) as h:
        h.ready()
        h.send_reference()
        h.until(lambda: h.control.mode == 'NAVIGATING')
        h.control.control_timer.cancel()
        algorithm = h.control.controller
        assert algorithm.heading_loop.heading_filter.position_history
        message = h.reference(points=interruption != 'waiting')
        if interruption == 'invalid':
            message.goal.x = float('nan')
        elif interruption == 'config':
            candidate = dict(h.control.config)
            candidate['navigation.footprint_length'] = 3.
            message.parameters_json = json.dumps(candidate)
        # 两个参考回调之间没有控制 timer：短暂停推也必须立即清历史。
        h.control._on_reference(message)
        assert algorithm.heading_loop.heading_filter.position_history == []
        assert algorithm.speed_loop.integral_speed == 0.
        assert h.control.last_published_command.left == h.control.last_published_command.right == 0.
        h.control._on_reference(h.reference())
        assert algorithm.last_sample_stamp is None


def motion_reference(h, mode, task=1, goal=(0., 0.), heading=None):
    message = h.reference(task=task, goal=goal, points=False)
    message.motion_mode = mode
    message.guard_heading_enabled = heading is not None
    message.guard_heading = 0. if heading is None else heading
    return message


@pytest.mark.parametrize('speed', [.7, -.7])
def test_active_brake_without_trajectory_opposes_motion_and_confirms_stop(speed):
    with control_harness() as h:
        h.speed = speed
        h.ready()
        h.send_reference(motion_reference(h, 'BRAKE'))
        h.until(lambda: h.reports and h.reports[-1].state == 'BRAKING'
                and speed * (h.reports[-1].left + h.reports[-1].right) < 0)
        assert speed * (h.reports[-1].left + h.reports[-1].right) < 0
        h.speed = 0.
        h.yaw_rate = .03
        for _ in range(24):
            h.send_reference(motion_reference(h, 'BRAKE'))
            h.step()
        assert not h.reports[-1].task_finished
        h.yaw_rate = 0.
        for _ in range(8):
            h.send_reference(motion_reference(h, 'BRAKE'))
            h.step()
        assert not h.reports[-1].task_finished
        for _ in range(24):
            h.send_reference(motion_reference(h, 'BRAKE'))
            h.step()
        assert h.reports[-1].state == 'STOPPED' and h.reports[-1].task_finished
        assert h.reports[-1].left == h.reports[-1].right == 0.
        h.send_reference(h.reference())
        h.step()
        assert h.reports[-1].state == 'STOPPED'


def test_brake_missing_map_never_certifies_stopped_and_reference_expiry_stops_output():
    with control_harness() as h:
        h.until(lambda: h.control.state is not None and h.control.peers_ready('decision', 'perception'), grid=False)
        for _ in range(25):
            h.send_reference(motion_reference(h, 'BRAKE'))
            h.step(grid=False)
        assert h.reports[-1].state == 'WAITING_MAP'
        assert not h.reports[-1].task_finished
        h.speed = .7
        h.send_reference(motion_reference(h, 'BRAKE'))
        h.until(lambda: h.reports and h.reports[-1].state == 'BRAKING' and h.reports[-1].left < 0)
        h.until(lambda: h.reports and h.reports[-1].state == 'WAITING_REFERENCE')
        assert h.reports[-1].left == h.reports[-1].right == 0.


def test_terminal_guard_latches_target_until_new_task_and_does_not_finish():
    with control_harness() as h:
        h.ready()
        terminal = h.reference(goal=(0., 0.))
        terminal.guard_on_arrival = True
        terminal.guard_heading_enabled = True
        terminal.guard_heading = .4
        h.send_reference(terminal)
        h.until(lambda: h.reports and h.reports[-1].state == 'GUARDING')
        assert not h.reports[-1].task_finished
        # A delayed navigation snapshot cannot move the locked centre or yaw.
        h.send_reference(h.reference(goal=(8., 8.)))
        h.step()
        assert h.control.goal[:2] == (0., 0.)
        assert h.control._hold_target == (0., 0., .4)
        h.send_reference(motion_reference(h, 'HOLD', goal=(0., 0.), heading=.4))
        h.until(lambda: h.reports and h.reports[-1].right > h.reports[-1].left)
        cancel = h.reference(task=2, active=False, points=False)
        h.send_reference(cancel)
        h.until(lambda: h.reports and h.reports[-1].state == 'CANCELLED')
        assert h.reports[-1].left == h.reports[-1].right == 0.
        h.send_reference(h.reference(task=3))
        h.until(lambda: h.reports and h.reports[-1].state == 'NAVIGATING')


def test_intermediate_pass_through_does_not_trigger_guard_and_hold_checks_obstacles():
    with control_harness() as h:
        h.ready()
        intermediate = h.reference(goal=(0., 0.))
        intermediate.pass_through = True
        intermediate.guard_on_arrival = True
        h.send_reference(intermediate)
        h.until(lambda: h.reports and h.reports[-1].state == 'NAVIGATING')
        assert not h.reports[-1].task_finished
        h.send_reference(motion_reference(h, 'HOLD', task=2))
        h.until(lambda: h.reports and h.reports[-1].state == 'GUARDING')
        assert h.reports[-1].left == h.reports[-1].right == 0.
        h.y, h.block = .6, True
        h.send_reference(motion_reference(h, 'HOLD', task=2))
        h.until(lambda: h.reports and h.reports[-1].state == 'CURRENT_FOOTPRINT_BLOCKED')
        assert h.reports[-1].left == h.reports[-1].right == 0.
        assert not h.reports[-1].task_finished


@pytest.mark.parametrize('mode', ['BRAKE', 'HOLD'])
def test_motion_modes_keep_state_module_clock_and_frame_safety_gates(mode):
    with control_harness() as h:
        h.ready()
        h.speed = .2
        h.send_reference(motion_reference(h, mode))
        expected = 'BRAKING' if mode == 'BRAKE' else 'GUARDING'
        h.until(lambda: h.reports and h.reports[-1].state == expected, reference=mode)
        h.until(lambda: h.reports and h.reports[-1].state == 'WAITING_STATE', odom=False, reference=mode)
        assert h.reports[-1].left == h.reports[-1].right == 0.
        assert not h.reports[-1].task_finished
        h.until(lambda: h.reports and h.reports[-1].state == expected, reference=mode)
        h.until(lambda: h.reports and h.reports[-1].state == 'SIMULATION_PAUSED', clock=False, reference=mode)
        assert h.reports[-1].left == h.reports[-1].right == 0.
        h.until(lambda: h.reports and h.reports[-1].state == expected, reference=mode)
        invalid = motion_reference(h, mode)
        invalid.header.frame_id = 'other/map'
        h.send_reference(invalid)
        h.until(lambda: h.reports and h.reports[-1].state == 'INVALID_REFERENCE')
        assert h.reports[-1].left == h.reports[-1].right == 0.
        h.send_reference(motion_reference(h, mode))
        h.until(lambda: h.reports and h.reports[-1].state == expected, reference=mode)
        h.sessions['perception'] = 'perception-restarted'
        h.until(lambda: h.reports and h.reports[-1].state == 'MODULE_RESTART')
        assert h.reports[-1].left == h.reports[-1].right == 0.
        h.send_reference(motion_reference(h, mode))
        h.step()
        assert h.reports[-1].state == 'MODULE_RESTART'


def test_guard_handover_is_reported_even_when_first_holding_command_is_blocked():
    with control_harness() as h:
        h.speed = .2
        # x=1.25 m is outside the measured hull, but inside its stopping sweep.
        h.blocked_cells = [(45, 40)]
        h.ready()
        terminal = h.reference(goal=(1.4, 0.))
        terminal.guard_on_arrival = True
        h.send_reference(terminal)
        h.until(lambda: any(report.state == 'GUARD_BLOCKED' for report in h.reports))
        assert any(report.state == 'GUARDING' and not report.task_finished for report in h.reports)
        blocked = next(report for report in h.reports if report.state == 'GUARD_BLOCKED')
        assert blocked.left == blocked.right == 0. and not blocked.task_finished


@pytest.mark.parametrize('mode', ['BRAKE', 'HOLD'])
@pytest.mark.parametrize('gate', ['WAITING_MAP', 'WAITING_REFERENCE'])
def test_motion_lease_refresh_does_not_hide_last_control_tick_safety_gate(mode, gate):
    with control_harness() as h:
        h.speed = .2
        if gate == 'WAITING_MAP':
            h.until(lambda: h.control.state is not None and h.control.peers_ready('decision', 'perception'),
                    grid=False)
        else:
            h.ready()
        h.send_reference(motion_reference(h, mode))
        h.until(lambda: h.reports and h.reports[-1].state == gate, grid=gate != 'WAITING_MAP')
        previous_reason = h.reports[-1].reason
        h.control.control_timer.cancel()
        updated = motion_reference(h, mode)
        h.send_reference(updated)
        h.until(lambda: h.reports and h.reports[-1].reference_sequence == updated.sequence,
                grid=gate != 'WAITING_MAP')
        assert h.reports[-1].state == gate
        assert h.reports[-1].reason == previous_reason
        assert h.reports[-1].left == h.reports[-1].right == 0.
        assert not h.reports[-1].task_finished


# 带独立侧推器的船模并启用 0924 横向环；比例增益 60 N/m、限幅 ±100 N、侧推器最大力 250 N。
LATERAL = 'usv_simulation.controller.lateral_controller.'
LATERAL_VESSEL = tuple(item for assignment in (
    'dynamics.name:=wamv', 'dynamics.type:=Omni', 'dynamics.max_force:=250.0',
    'dynamics.max_lateral_force:=250.0', 'dynamics.D:=1.027',
    LATERAL + 'enabled:=true', LATERAL + 'k_p_lateral:=60.0',
    LATERAL + 'force_min:=-100.0', LATERAL + 'force_max:=100.0') for item in ('-p', assignment))


# 带一段沿 +x 轴航线的导航参考；横向偏差按艇到这条航线最近点计算。
def routed_reference(h, **kwargs):
    message = h.reference(**kwargs)
    message.route_x, message.route_y = [0., 8.], [0., 0.]
    return message


# 导航跟踪时侧推命令指向航线一侧并写入控制报告；桨角/转速指令照常只含左右桨；取消后侧推归零。
@pytest.mark.parametrize('algorithm', ['pid', 'adrc'])
def test_lateral_thruster_follows_reference_side_and_zeros_after_cancel(algorithm):
    arguments = (*LATERAL_VESSEL, '-p', 'usv_simulation.controller.controller_name:=' + algorithm)
    with control_harness(extra_args=arguments) as h:
        lateral = []
        h.subscriptions.append(h.driver.create_subscription(
            Float32, 'thrusters/lateral_thrust_cmd', lateral.append, 10))
        # 航线沿 +x 轴；艇在其右侧 0.5 m，航线位于左舷，侧推应为正。
        h.y = -.5
        h.ready()
        h.send_reference(routed_reference(h))
        h.until(lambda: any(x.data > 0 for x in lateral) and h.reports[-1].lateral > 0)
        assert h.reports[-1].state == 'NAVIGATING'
        assert all(-1. <= x.data <= 1. for x in lateral)
        assert h.vector[-1].mode == 0 and h.vector[-1].left_angle == h.vector[-1].right_angle == 0.
        # 艇换到航线左侧后侧推反向。
        h.y = .5
        h.until(lambda: lateral[-1].data < 0 and h.reports[-1].lateral < 0)
        assert h.control.counters['thruster_output_errors'] == 0
        stop = h.reference(task=2, active=False, points=False)
        h.send_reference(stop)
        h.until(lambda: h.reports and h.reports[-1].reference_sequence == stop.sequence
                and h.reports[-1].state == 'CANCELLED')
        lateral.clear()
        for _ in range(5):
            h.step()
        assert lateral and all(x.data == 0. for x in lateral)
        assert h.reports[-1].lateral == 0.


# 带侧推的导航直接转入值守：交接不被判为无效参考或控制错误，值守期间侧推恒为零。
def test_hold_after_lateral_navigation_drops_lateral_thrust_without_error():
    with control_harness(extra_args=LATERAL_VESSEL) as h:
        lateral = []
        h.subscriptions.append(h.driver.create_subscription(
            Float32, 'thrusters/lateral_thrust_cmd', lateral.append, 10))
        h.y = -.5
        h.ready()
        h.send_reference(routed_reference(h))
        h.until(lambda: h.reports and h.reports[-1].lateral > 0)
        h.reports.clear()
        h.send_reference(motion_reference(h, 'HOLD', goal=(0., -.5)))
        # 交接确认报告仍带上一拍已发布的导航命令；值守的第一个控制拍起侧推归零。
        h.until(lambda: h.reports and h.reports[-1].state == 'GUARDING' and h.reports[-1].lateral == 0.)
        first_hold_tick = len(h.reports) - 1
        lateral.clear()
        for _ in range(6):
            h.send_reference(motion_reference(h, 'HOLD', goal=(0., -.5)))
            h.step()
        assert not any(report.state in ('INVALID_REFERENCE', 'CONTROL_ERROR') for report in h.reports)
        assert h.control.counters['invalid_references'] == 0 and h.control.counters['control_errors'] == 0
        assert lateral and all(x.data == 0. for x in lateral)
        assert all(report.state == 'GUARDING' and report.lateral == 0. for report in h.reports[first_hold_tick:])


# 参考不带航线时横向环不出力：左右桨照常跟踪，侧推保持为零。
def test_reference_without_route_gives_no_lateral_thrust():
    with control_harness(extra_args=LATERAL_VESSEL) as h:
        lateral = []
        h.subscriptions.append(h.driver.create_subscription(
            Float32, 'thrusters/lateral_thrust_cmd', lateral.append, 10))
        h.y = -.5
        h.ready()
        h.send_reference()
        h.until(lambda: any(x.data > 0 for x in h.left) and h.reports[-1].state == 'NAVIGATING')
        for _ in range(6):
            h.step()
        assert h.control.trajectory.route.shape == (0, 2)
        assert lateral and all(x.data == 0. for x in lateral)
        assert all(report.lateral == 0. for report in h.reports)


# x/y 不等长的航线使整条参考无效：航控停止输出，而不是按残缺航线出力。
def test_reference_with_malformed_route_is_rejected():
    with control_harness(extra_args=LATERAL_VESSEL) as h:
        h.ready()
        message = h.reference()
        message.route_x, message.route_y = [0., 8.], [0.]
        h.send_reference(message)
        h.until(lambda: h.reports and h.reports[-1].state == 'INVALID_REFERENCE')
        assert h.reports[-1].left == h.reports[-1].right == h.reports[-1].lateral == 0.
        assert h.control.counters['invalid_references'] == 1


# 两台全回转桨的船模并启用横向环：回转轴在转动中心后 2.374 m，侧推命令 1 对应 200 N 横向力。
AZIMUTH_VESSEL = tuple(item for assignment in (
    'dynamics.name:=wamv', 'dynamics.type:=Azimuth', 'dynamics.max_force:=250.0',
    'dynamics.max_lateral_force:=200.0', 'dynamics.D:=1.027', 'dynamics.thruster_x:=-2.374',
    LATERAL + 'enabled:=true', LATERAL + 'k_p_lateral:=60.0',
    LATERAL + 'force_min:=-100.0', LATERAL + 'force_max:=100.0') for item in ('-p', assignment))


# 全回转桨：横向力分进两台桨，航控发 mode 1 的桨角/转速，并把同一组桨角和沿桨角方向的归一化推力发给仿真推进器；
# 侧推话题没有对应的推进器，恒为零；转入值守后回到 mode 0、桨角归零。
def test_azimuth_vessel_vectors_lateral_force_through_both_thrusters():
    def force(rpm):
        return 0.5 * 1000.0 * 0.259 ** 4 * math.copysign((rpm / 60.0) ** 2, rpm)

    with control_harness(extra_args=AZIMUTH_VESSEL) as h:
        left_angle, right_angle, lateral = [], [], []
        h.subscriptions += [
            h.driver.create_subscription(Float32, 'thrusters/left_thrust_angle', left_angle.append, 10),
            h.driver.create_subscription(Float32, 'thrusters/right_thrust_angle', right_angle.append, 10),
            h.driver.create_subscription(Float32, 'thrusters/lateral_thrust_cmd', lateral.append, 10)]
        # 航线沿 +x 轴；艇在其右侧 0.5 m，需要向左舷的横向力。
        h.y = -.5
        h.ready()
        h.send_reference(routed_reference(h))
        h.until(lambda: h.vector and h.vector[-1].mode == 1 and h.reports[-1].lateral > 0 and left_angle and right_angle)
        for _ in range(3):
            h.step()
        setpoint = h.vector[-1]
        assert setpoint.mode == 1
        # 两台桨的推力都有指向左舷的分量：倒推的那台用负转速和负桨角，正推的那台用正转速和正桨角。
        assert force(setpoint.left_rpm) * math.sin(setpoint.left_angle) > 0
        assert force(setpoint.right_rpm) * math.sin(setpoint.right_angle) > 0
        assert max(abs(setpoint.left_angle), abs(setpoint.right_angle)) > 1e-3
        # 发给仿真推进器的桨角和归一化推力与桨角/转速指令是同一组数。
        assert any(abs(x.data - setpoint.left_angle) < 1e-5 for x in left_angle)
        assert any(abs(x.data - setpoint.right_angle) < 1e-5 for x in right_angle)
        assert any(abs(x.data * 250.0 - force(setpoint.left_rpm)) < 1e-3 for x in h.left)
        assert any(abs(x.data * 250.0 - force(setpoint.right_rpm)) < 1e-3 for x in h.right)
        assert lateral and all(x.data == 0. for x in lateral)
        assert h.control.counters['thruster_output_errors'] == 0
        # 报告里仍是控制器给出的归一化左右桨与侧推命令。
        # 60 N/m × 0.5 m ÷ 200 N = 0.15，另有默认的小积分项。
        assert h.reports[-1].lateral == pytest.approx(.15, abs=2e-3)
        h.send_reference(motion_reference(h, 'HOLD', goal=(0., -.5)))
        h.until(lambda: h.reports and h.reports[-1].state == 'GUARDING' and h.reports[-1].lateral == 0.)
        h.vector.clear(), left_angle.clear(), right_angle.clear()
        for _ in range(6):
            h.send_reference(motion_reference(h, 'HOLD', goal=(0., -.5)))
            h.step()
        assert h.vector and all(v.mode == 0 and v.left_angle == v.right_angle == 0. for v in h.vector)
        assert left_angle and all(x.data == 0. for x in left_angle + right_angle)
        assert not any(report.state in ('INVALID_REFERENCE', 'CONTROL_ERROR') for report in h.reports)


# 固定桨船型不建桨角话题，推力话题仍是控制器的左右桨命令。
def test_fixed_propeller_vessel_has_no_angle_topics():
    with control_harness() as h:
        assert h.control.angle_pubs == []
        names = [name for name, _ in h.control.get_topic_names_and_types()]
        assert not any(name.endswith('_thrust_angle') for name in names)


# ---- 矢量平移（motion_mode: TRANSLATE，靠离泊） ----

TRANSLATION = 'usv_simulation.controller.translation_controller.'
# 测试里艇不会动：到位驻留时间缩短，参考点加速度放大，其余沿用控制器默认值。
TRANSLATING_VESSEL = (*AZIMUTH_VESSEL, '-p', TRANSLATION + 'settle_time:=0.2',
                      '-p', TRANSLATION + 'acceleration:=1.0')


# 平移参考：goal 为终点和保持艏向，折线放在 route_x/route_y，没有轨迹点。
def translate_reference(h, path=((0., 3.),), heading=0., task=1, goal=None):
    goal = path[-1] if goal is None else goal
    message = h.reference(task=task, goal=goal, points=False)
    message.motion_mode = 'TRANSLATE'
    message.goal.theta = heading
    message.route_x, message.route_y = [float(p[0]) for p in path], [float(p[1]) for p in path]
    return message


# 目标在正左舷：只出横向力。两台全回转桨外八约 23.4 度（atan(1.027 / 2.374)），左桨倒推、右桨正推，合成向左舷的力。
def test_translate_pure_sway_vectors_both_azimuth_thrusters():
    with control_harness(extra_args=TRANSLATING_VESSEL) as h:
        h.ready()
        # 先让控制拍跑起来：仿真时钟从 0 跳到 10 秒后的第一拍 dt 过大，筛查会拒绝，那不是这里要看的。
        for _ in range(6):
            h.step()
        h.send_reference(translate_reference(h))
        h.until(lambda: h.reports and h.reports[-1].state == 'TRANSLATING' and h.reports[-1].lateral > 0
                and h.vector and h.vector[-1].mode == 1, reference=False)
        report, setpoint = h.reports[-1], h.vector[-1]
        assert report.reason == 'MOVE' and not report.task_finished
        assert report.left == pytest.approx(0., abs=1e-9) and report.right == pytest.approx(0., abs=1e-9)
        angle = math.atan(1.027 / 2.374)
        assert setpoint.left_angle == pytest.approx(-angle, abs=1e-6)
        assert setpoint.right_angle == pytest.approx(angle, abs=1e-6)
        assert setpoint.left_rpm < 0 < setpoint.right_rpm
        assert h.control.counters['thruster_output_errors'] == 0
        assert h.control.counters['motion_safety_blocks'] == 0


# 艇已在终点且静止：驻留期满后报完成、推力归零、任务关闭；同一任务迟到的参考不能再把它启动。
def test_translate_finishes_with_zero_thrust_and_closes_the_task():
    with control_harness(extra_args=TRANSLATING_VESSEL) as h:
        h.ready()
        h.send_reference(translate_reference(h, path=((0., 0.),)))
        h.until(lambda: h.reports and h.reports[-1].task_finished, reference=False)
        report = h.reports[-1]
        assert report.state == 'GOAL_REACHED'
        assert report.left == report.right == report.lateral == 0.
        assert h.control.motion_mode == 'NAVIGATE' and h.control._translation is None
        h.send_reference(translate_reference(h, path=((0., 3.),)))
        for _ in range(4):
            h.step()
        assert h.control.counters['closed_task_references'] == 1
        assert h.reports[-1].state == 'GOAL_REACHED' and h.reports[-1].lateral == 0.


# 艏向没对准时先原地转（ALIGN），这一阶段不向终点平移。
def test_translate_aligns_heading_before_moving():
    with control_harness(extra_args=TRANSLATING_VESSEL) as h:
        h.ready()
        h.send_reference(translate_reference(h, heading=.5))
        h.until(lambda: h.reports and h.reports[-1].state == 'TRANSLATING'
                and h.reports[-1].right > h.reports[-1].left, reference=False)
        assert h.reports[-1].reason == 'ALIGN'
        assert h.control.translation_controller._distance == 0.


# 没有横向力的船模（Otter）不接受平移参考。
def test_translate_is_rejected_for_a_vessel_without_lateral_force():
    with control_harness() as h:
        h.ready()
        h.send_reference(translate_reference(h))
        h.until(lambda: h.reports and h.reports[-1].state == 'INVALID_REFERENCE')
        assert 'lateral force' in h.reports[-1].reason
        assert h.reports[-1].left == h.reports[-1].right == h.reports[-1].lateral == 0.


# 折线缺失、两数组不等长、点数过多、末点不是 goal、超长、艏向非有限、坐标系不对：整条参考无效，输出为零。
@pytest.mark.parametrize('case', ['empty', 'ragged', 'too_many', 'end', 'long', 'heading', 'frame'])
def test_malformed_translate_reference_is_rejected(case):
    with control_harness(extra_args=TRANSLATING_VESSEL) as h:
        h.ready()
        message = translate_reference(h)
        if case == 'empty':
            message.route_x, message.route_y = [], []
        elif case == 'ragged':
            message.route_y = [3., 4.]
        elif case == 'too_many':
            message.route_x, message.route_y = [0.] * 17, [3. * i / 16 for i in range(17)]
        elif case == 'end':
            message.goal.y = 2.
        elif case == 'long':
            message.route_x, message.route_y, message.goal.y = [0., 0.], [0., 40.], 40.
        elif case == 'heading':
            message.goal.theta = math.nan
        else:
            message.header.frame_id = 'elsewhere/map'
        h.send_reference(message)
        h.until(lambda: h.reports and h.reports[-1].state == 'INVALID_REFERENCE')
        assert h.reports[-1].left == h.reports[-1].right == h.reports[-1].lateral == 0.
        assert h.control._translation is None and h.control.counters['invalid_references'] == 1


# 单点目标离艇太远：折线本身不超长，要等控制器以当时船位为入口连上折线才发现，报控制错误并保持零推力。
def test_translate_to_a_far_single_target_is_refused_by_the_controller():
    with control_harness(extra_args=TRANSLATING_VESSEL) as h:
        h.ready()
        h.send_reference(translate_reference(h, path=((0., 40.),)))
        h.until(lambda: h.reports and h.reports[-1].state == 'CONTROL_ERROR')
        assert 'max_path_length' in h.reports[-1].reason
        assert h.reports[-1].left == h.reports[-1].right == h.reports[-1].lateral == 0.
        assert not h.reports[-1].task_finished


# 首个参考锁存目标：同一任务后续的平移参考只续租，不能挪终点；同一任务也不能改回普通导航。
def test_translate_target_is_latched_for_the_task():
    with control_harness(extra_args=TRANSLATING_VESSEL) as h:
        h.ready()
        h.send_reference(translate_reference(h))
        h.until(lambda: h.reports and h.reports[-1].state == 'TRANSLATING' and h.reports[-1].lateral > 0)
        moved = translate_reference(h, path=((0., -3.),))
        h.send_reference(moved)
        h.until(lambda: h.reports and h.reports[-1].reference_sequence == moved.sequence)
        assert h.control._translation.path == ((0., 3.),) and h.control.goal == (0., 3., 0.)
        assert h.reports[-1].state == 'TRANSLATING' and h.reports[-1].lateral > 0
        h.send_reference(h.reference())
        h.until(lambda: h.reports and h.reports[-1].state == 'INVALID_REFERENCE')
        assert 'new task' in h.reports[-1].reason
        assert h.reports[-1].left == h.reports[-1].right == h.reports[-1].lateral == 0.
        # 新任务可以正常导航。
        h.send_reference(h.reference(task=2))
        h.until(lambda: h.reports and h.reports[-1].state == 'NAVIGATING')


# 平移靠决策续租：参考停发超过 trajectory_timeout 后停推等待，恢复续租后继续平移。
def test_translate_lease_expires_without_refresh_and_resumes():
    with control_harness(extra_args=TRANSLATING_VESSEL) as h:
        h.ready()
        h.send_reference(translate_reference(h))
        h.until(lambda: h.reports and h.reports[-1].state == 'TRANSLATING' and h.reports[-1].lateral > 0)
        h.until(lambda: h.reports and h.reports[-1].state == 'WAITING_REFERENCE')
        assert h.reports[-1].left == h.reports[-1].right == h.reports[-1].lateral == 0.
        assert h.reports[-1].reason == ''
        assert not h.reports[-1].task_finished and h.control._translation is not None
        h.send_reference(translate_reference(h))
        h.until(lambda: h.reports and h.reports[-1].state == 'TRANSLATING' and h.reports[-1].lateral > 0)


# 平移输出同样过滑行尾迹筛查：艇带着前进速度、停止距离内有障碍时，换成制动或停推，状态名带 TRANSLATE 前缀。
def test_translate_output_is_screened_against_the_stopping_tail():
    with control_harness(extra_args=TRANSLATING_VESSEL) as h:
        h.speed = .2
        # x=1.25 m is outside the measured hull, but inside its stopping sweep.
        h.blocked_cells = [(45, 40)]
        h.ready()
        h.send_reference(translate_reference(h))
        screened = ('TRANSLATE_BRAKING', 'TRANSLATE_BLOCKED')
        h.until(lambda: any(report.state in screened for report in h.reports))
        for report in h.reports:
            assert not report.task_finished
            if report.state == 'TRANSLATE_BLOCKED':
                assert report.left == report.right == report.lateral == 0.
            if report.state == 'TRANSLATE_BRAKING':
                # 制动候选不用侧推。
                assert report.lateral == 0.
        assert h.control.counters['motion_safety_blocks'] >= int(
            any(report.state == 'TRANSLATE_BLOCKED' for report in h.reports))


# 主动制动可以打断平移（0331）：平移目标清除，转入制动。
def test_brake_preempts_translation_with_a_new_task():
    with control_harness(extra_args=TRANSLATING_VESSEL) as h:
        h.ready()
        h.send_reference(translate_reference(h))
        h.until(lambda: h.reports and h.reports[-1].state == 'TRANSLATING' and h.reports[-1].lateral > 0)
        h.speed = .3
        h.send_reference(motion_reference(h, 'BRAKE', task=2))
        h.until(lambda: h.reports and h.reports[-1].state == 'BRAKING', reference='BRAKE')
        assert h.control._translation is None and h.reports[-1].lateral == 0.
