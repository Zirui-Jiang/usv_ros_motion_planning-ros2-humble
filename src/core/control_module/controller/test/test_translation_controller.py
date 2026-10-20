# 验证矢量平移控制器：配置校验、交付内环的接法、阶段顺序，以及用 WAM-V 项目参数做的靠泊/离泊确定性闭环。
"""Translation controller contracts and deterministic closed-loop berthing with the WAM-V project YAML."""
import math
from pathlib import Path

import pytest

from common.dynamics import step_dynamics
from common.math_helper import wrap_angle
from common.models import AlgorithmStatus, ControlCommand, USVModel, VesselState
from controller.thruster_output import ThrusterOutput
from controller.translation_controller import TranslationController, TranslationTarget
from usv_navigation.configuration import C, load_project_parameters, section

CONFIG = Path(__file__).resolve().parents[3] / "shared" / "usv_navigation" / "config"
VALUES = load_project_parameters(
    CONFIG / "robots/wamv/dynamics_wamv.yaml", CONFIG / "robots/wamv/controller_params_wamv.yaml",
    CONFIG / "trajectory_planner/trajectory_planner_params.yaml",
    CONFIG / "path_planner/common_planner_params.yaml")
WAMV = USVModel.from_mapping(section(VALUES, "dynamics."))
TRANSLATION = section(VALUES, C + "translation_controller.")
# ocean 世界的泊位：泊前点、靠好船位，艏向 0（左舷靠）。
APPROACH, BERTH = (65., -.75), (65., 8.25)


def controller(**overrides):
    return TranslationController(WAMV, {**TRANSLATION, **overrides})


# 以 10 Hz 闭环推进到完成或超时，返回 (逐拍状态, 逐拍命令, 逐拍阶段, 是否完成)。命令先过推力分配，确认每拍都能分给两台桨。
def run(start, path, heading, seconds=200., **overrides):
    subject = controller(**overrides)
    output = ThrusterOutput(WAMV, section(VALUES, C + "thrust_allocator."))
    state = VesselState(*start, stamp=0., frame_id="wamv/map")
    target = TranslationTarget(tuple(path), heading)
    states, commands, phases = [state], [], []
    for _ in range(round(seconds / .1)):
        command = subject.compute(state, target, .1)
        if command.status == AlgorithmStatus.GOAL_REACHED:
            return states, commands, phases, True
        assert command.status == AlgorithmStatus.SUCCESS and command.is_valid(), command.message
        output.compute(command)
        subject.observe_command(command)
        commands.append(command)
        phases.append(subject.phase)
        state = step_dynamics(state, command, WAMV, .1)
        states.append(state)
    return states, commands, phases, False


# WAM-V 项目 YAML 的内环增益沿用值守和横向环已调好的值；力限幅收在单桨包络内，分配时不必整体缩小。
def test_wamv_yaml_reuses_tuned_gains_inside_the_single_thruster_envelope():
    station = section(VALUES, C + "station_adrc_controller.")
    lateral = section(VALUES, C + "lateral_controller.")
    for key in ("k_p_speed", "k_i_speed", "k_p_heading", "k_d_heading", "k_i_heading"):
        assert TRANSLATION[key] == station[key]
    for key in ("k_p_lateral", "k_d_lateral", "k_i_lateral"):
        assert TRANSLATION[key] == lateral[key]
    worst = (.5 * TRANSLATION["force_max"] + .5 * (TRANSLATION["moment_max"]
             + abs(WAMV.thruster_x) * TRANSLATION["lateral_force_max"]) / WAMV.D)
    assert worst <= WAMV.max_force
    # 死区为零：侧推恰为零时全回转桨会回正。
    assert TRANSLATION["distance_deadband"] == TRANSLATION["velocity_deadband"] == 0.


@pytest.mark.parametrize("overrides, message", [
    ({"unknown": 1.}, "Unknown translation controller config"),
    ({"translate_speed": True}, "finite and numeric"),
    ({"acceleration": math.nan}, "finite and numeric"),
    ({"filter_window_length": 10.}, "must be an integer"),
    ({"settle_time": 0.}, "must be positive"),
    ({"command_limit": 1.5}, "command_limit"),
    ({"approach_speed": TRANSLATION["translate_speed"] + .1}, "approach_speed <= translate_speed"),
    ({"translate_speed": 11.}, "approach_speed <= translate_speed"),
    # 减速段不得长于平移折线上限；上限随船模 YAML 调整，按配置值取。
    ({"slow_distance": TRANSLATION["max_path_length"] + 1.}, "slow_distance"),
    ({"heading_tolerance_deg": 200.}, "180 degrees"),
    # 内环配置由交付类校验。
    ({"k_p_speed": -1.}, "nonnegative"),
    ({"moment_min": 10.}, "moment_min"),
    # 横向力限幅不得超过船模的横向力基准。
    ({"lateral_force_max": 1700.}, "stay within"),
    # 三个限幅合起来超过单桨最大推力（2000 N）。
    ({"force_max": 3800., "force_min": -3800., "command_limit": 1.}, "one azimuth thruster"),
    # 左右桨命令会被 allocate_force 缩小：(200 + 150/1.027)/(2×2000) ≈ 0.087。
    ({"command_limit": .05}, "exceed command_limit"),
])
def test_invalid_configuration_is_rejected(overrides, message):
    with pytest.raises(ValueError, match=message):
        controller(**overrides)


# 没有横向力的船模（Otter）可以构造，便于随默认参数校验；计算一律拒绝且输出为零。
def test_vessel_without_lateral_force_constructs_but_cannot_translate():
    subject = TranslationController(USVModel())
    command = subject.compute(VesselState(), TranslationTarget(((0., 5.),), 0.), .1)
    assert command.status == AlgorithmStatus.INVALID_INPUT
    assert command.left == command.right == command.lateral == 0


# 非法状态、控制周期和目标都立即归零并复位；时间戳倒退同样处理。
def test_bad_inputs_stop_immediately():
    subject = controller()
    target = TranslationTarget(((0., 5.),), 0.)
    for state, goal, dt in [(VesselState(u=math.nan), target, .1), (VesselState(), target, 0.),
                             (VesselState(), TranslationTarget(((0., 5.),), math.inf), .1),
                             (VesselState(), TranslationTarget((), 0.), .1),
                             # 折线比 max_path_length 长。
                             (VesselState(), TranslationTarget(((0., 100.),), 0.), .1)]:
        command = subject.compute(state, goal, dt)
        assert command.status == AlgorithmStatus.INVALID_INPUT
        assert command.left == command.right == command.lateral == 0 and subject.phase is None
    assert subject.compute(VesselState(stamp=1.), target, .1).status == AlgorithmStatus.SUCCESS
    assert subject.compute(VesselState(stamp=.5), target, .1).status == AlgorithmStatus.INVALID_INPUT


# 目标在正左舷：纯横向力，左右桨不出纵向力也不出力矩；目标在正前方：只出纵向力。
def test_axes_use_the_matching_delivered_loop():
    subject = controller(command_slew_rate=100.)
    port = subject.compute(VesselState(), TranslationTarget(((0., 5.),), 0.), .1)
    assert subject.phase == "MOVE" and port.lateral > 0
    assert port.left == pytest.approx(0., abs=1e-9) and port.right == pytest.approx(0., abs=1e-9)
    subject.reset()
    ahead = subject.compute(VesselState(), TranslationTarget(((5., 0.),), 0.), .1)
    assert ahead.left == pytest.approx(ahead.right) and ahead.left > 0
    assert ahead.lateral == pytest.approx(0., abs=1e-9)
    # 艏向偏了：先原地对准，力矩把艏向转回目标（目标在逆时针方向，右桨大于左桨）。
    subject.reset()
    turning = subject.compute(VesselState(psi=-.5), TranslationTarget(((0., 5.),), 0.), .1)
    assert subject.phase == "ALIGN" and turning.right > turning.left


# 每拍变化率受限，且从节点实际发布的命令起算。
def test_slew_limit_starts_from_the_observed_command():
    subject = controller()
    target = TranslationTarget(((0., 5.),), 0.)
    subject.observe_command(ControlCommand(.3, .3, -.2))
    command = subject.compute(VesselState(), target, .1)
    for value, old in ((command.left, .3), (command.right, .3), (command.lateral, -.2)):
        assert abs(value - old) <= .6 * .1 + 1e-12
    # 无效命令和缺字段对象都不抛异常，也不改变起点。
    subject.observe_command(ControlCommand(left=math.nan))
    subject.observe_command(object())
    following = subject.compute(VesselState(stamp=.1), target, .1)
    assert abs(following.lateral - command.lateral) <= .6 * .1 + 1e-12


# 重复时间戳返回上一拍结果，不推进参考点也不累计驻留时间。
def test_duplicate_stamp_does_not_advance_reference_or_dwell():
    subject = controller()
    target = TranslationTarget(((0., 5.),), 0.)
    first = subject.compute(VesselState(stamp=1.), target, .1)
    travelled = subject._distance
    assert subject.compute(VesselState(stamp=1.), target, .1) is first
    assert subject._distance == travelled
    subject.compute(VesselState(stamp=1.1), target, .1)
    assert subject._distance > travelled


# 靠泊：到泊前点时偏了 1 米、艏向差 30 度、还带 0.2 米/秒余速。先原地对准，再沿“入口 → 泊前点 → 泊位”平移并停稳。
def test_closed_loop_berthing_reaches_the_berth_without_overshooting_toward_the_quay():
    states, commands, phases, done = run((65.6, -1.6, .5, .2, 0., 0.), [APPROACH, BERTH], 0.)
    assert done
    ordered = [phase for index, phase in enumerate(phases) if index == 0 or phases[index - 1] != phase]
    assert ordered == ["ALIGN", "MOVE", "SETTLE"]
    final = states[-1]
    assert math.hypot(final.x - BERTH[0], final.y - BERTH[1]) <= .1
    assert abs(final.psi) <= math.radians(2.) and math.hypot(final.u, final.v) <= .03
    # 靠船面在 y = 10：朝岸一侧最多冲过终点 5 厘米。
    assert max(state.y for state in states) <= BERTH[1] + .05
    moving = [state for state, phase in zip(states[1:], phases) if phase != "ALIGN"]
    # 平移过程中艏向保持在 3 度以内，进槽后（y > 3.5）横向偏离中线不超过 0.3 米（槽内艏艉各有 1.15 米余量）。
    assert max(abs(state.psi) for state in moving) <= math.radians(3.)
    assert max(abs(state.x - BERTH[0]) for state in moving if state.y > 3.5) <= .3
    # 对准阶段压住余速，位置漂移有限。
    aligning = [state for state, phase in zip(states[1:], phases) if phase == "ALIGN"]
    assert max(math.hypot(state.x - 65.6, state.y + 1.6) for state in aligning) <= .6
    for before, after in zip(commands, commands[1:]):
        assert max(abs(after.left - before.left), abs(after.right - before.right),
                   abs(after.lateral - before.lateral)) <= .6 * .1 + 1e-9


# 离泊：艏向已对准，直接横移出槽到离泊点并停稳，全程不朝岸移动。
def test_closed_loop_unberthing_translates_out_to_the_departure_point():
    states, _, phases, done = run((65.03, 8.22, .01, 0., 0., 0.), [APPROACH], 0.)
    assert done and phases[0] == "MOVE" and "ALIGN" not in phases
    final = states[-1]
    assert math.hypot(final.x - APPROACH[0], final.y - APPROACH[1]) <= .1
    assert abs(final.psi) <= math.radians(2.)
    assert max(state.y for state in states) <= 8.22 + 1e-6
    assert max(abs(state.x - 65.) for state in states) <= .1
    # 离泊一侧同样不冲过终点太多。
    assert min(state.y for state in states) >= APPROACH[1] - .05


# 斜向长距离平移（纵向分量为主，2026-10-20 前端离泊的几何）：纵向有阻尼前馈，参考点停在终点后船不被积分推过头，
# 很快停稳。没有前馈时船冲过终点约 0.5 米，再用一两牛的净推力挪回来，停稳阶段要约 70 秒。
def test_long_diagonal_translation_stops_at_the_end_without_overshoot():
    end = (36.42, 27.47)
    states, _, phases, done = run((0., 0., 0., 0., 0., 0.), [end], 0., seconds=300.)
    assert done
    direction = (end[0] / math.hypot(*end), end[1] / math.hypot(*end))
    beyond = max((state.x - end[0]) * direction[0] + (state.y - end[1]) * direction[1] for state in states)
    assert beyond <= .1
    assert phases.count("SETTLE") * .1 <= 10.
    final = states[-1]
    assert math.hypot(final.x - end[0], final.y - end[1]) <= .1


# 目标艏向 π、当前 -3.0 弧度：转过 ±π 走短弧，不绕大圈。
def test_alignment_turns_the_short_way_across_the_wrap():
    states, _, _, done = run((0., 0., -3., 0., 0., 0.), [(0., 5.)], math.pi, seconds=120.)
    assert done
    errors = [abs(wrap_angle(math.pi - state.psi)) for state in states]
    assert max(errors) <= abs(wrap_angle(math.pi + 3.)) + 1e-6
    assert errors[-1] <= math.radians(2.)


# 平移途中控制器被复位（节点停止跟踪后恢复）：以当时船位为入口从最近的折线点继续，不退回泊前点。
def test_reset_midway_resumes_from_the_closest_path_point():
    subject = controller()
    target = TranslationTarget((APPROACH, BERTH), 0.)
    state = VesselState(65., -.75, 0., stamp=0., frame_id="wamv/map")
    stamp = 0.
    while state.y < 4.:
        command = subject.compute(state, target, .1)
        subject.observe_command(command)
        state = step_dynamics(state, command, WAMV, .1)
        stamp += .1
    subject.reset()
    lowest = state.y
    for _ in range(100):
        command = subject.compute(state, target, .1)
        assert command.status == AlgorithmStatus.SUCCESS and subject.phase == "MOVE"
        subject.observe_command(command)
        state = step_dynamics(state, command, WAMV, .1)
        lowest = min(lowest, state.y)
    assert lowest >= 4. - .05 and state.y > 4.5


# 安全层换掉了输出（例如改发制动）：下一拍清掉三个内环的积分，不带着对不上实际推力的积分继续。
def test_replaced_output_clears_inner_integrals():
    subject = controller(k_i_lateral=5.)
    target = TranslationTarget(((3., 5.),), 0.)
    state = VesselState(stamp=0.)
    for index in range(5):
        subject.observe_command(subject.compute(VesselState(stamp=.1 * index), target, .1))
    assert subject.speed_loop.integral_speed != 0 and subject.lateral.core.integral_lateral != 0
    subject.observe_command(ControlCommand())
    before = subject.speed_loop.integral_speed
    subject.compute(VesselState(stamp=.5), target, .1)
    # 清零后只含本拍新增的一步积分。
    assert abs(subject.speed_loop.integral_speed) < abs(before)
    assert state.stamp == 0.
