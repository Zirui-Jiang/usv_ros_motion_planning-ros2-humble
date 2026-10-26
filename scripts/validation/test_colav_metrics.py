import importlib.util
from pathlib import Path


SCRIPT = Path(__file__).resolve().parent / "colav_metrics.py"


def _module():
    spec = importlib.util.spec_from_file_location("colav_metrics", SCRIPT)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


METRICS = _module()
LIMITS = dict(safety_distance=20.0, hard_distance=5.0, stand_on_action_time=30.0)


def _target(situation, clearance, *, episodes=None, first_risky=0.0, covered_by=None, passed_on="port"):
    return dict(min_distance=clearance + 5.0, min_clearance=clearance, time_of_cpa=60.0, passed_on=passed_on,
                crossed_ahead=None, situation=situation, situations=episodes or [[0.0, situation]],
                first_seen_tcpa=90.0, first_risky=first_risky, covered_by=covered_by)


def _maneuver(t, offset, risky, at):
    return dict(t=t, offset=offset, factor=1.0, label=f"offset {offset}", at=at, risky=risky)


def _geometry(range_, tcpa, bearing=0.0):
    return dict(range=range_, tcpa=tcpa, dcpa=0.0, bearing=bearing, overtaking=False)


# 让路船的净距、碰撞与左转都要判出来。
def test_give_way_failures_are_reported():
    metrics = dict(reached=True, targets={"a": _target("HEAD_ON", 3.0)},
                   maneuver_list=[_maneuver(0.0, -30.0, ["a"], {"a": _geometry(200.0, 60.0)})])
    passed, reasons = METRICS.verdict("x", metrics, **LIMITS)
    assert not passed
    assert any("collision" in r for r in reasons)
    assert any("rule 8(d)" in r for r in reasons)
    assert any("turned to port" in r for r in reasons)


# 风险出现时已在为另一条船机动、并继续执行：规则 16 不算迟缓；没有这个机动时同样的时序要判迟缓。
def test_rule_16_accepts_an_action_already_under_way():
    late = _maneuver(60.0, 30.0, ["b"], {"b": _geometry(80.0, 14.0)})
    covered = dict(reached=True, targets={"b": _target("HEAD_ON", 30.0, first_risky=20.0, covered_by=0.0)},
                   maneuver_list=[late])
    assert METRICS.verdict("x", covered, **LIMITS) == (True, [])
    uncovered = dict(reached=True, targets={"b": _target("HEAD_ON", 30.0, first_risky=20.0)}, maneuver_list=[late])
    passed, reasons = METRICS.verdict("x", uncovered, **LIMITS)
    assert not passed and "rule 16" in reasons[0]
    # 机动中途按此刻速度算的 TCPA 很小（两船暂时平行、距离很远），但实际最近会遇还在 50 秒后：不算迟缓。
    midway = _maneuver(10.0, 30.0, ["b"], {"b": _geometry(120.0, 0.5)})
    early = dict(reached=True, targets={"b": _target("HEAD_ON", 30.0, first_risky=-20.0)}, maneuver_list=[midway])
    assert METRICS.verdict("x", early, **LIMITS) == (True, [])


# 直航船：TCPA 很大且离得还远时机动算过早；让路船已逼近到 安全距离 + 余量 以内时允许行动（规则 17(a)(ii)）。
def test_rule_17_allows_action_in_close_quarters():
    def metrics(range_):
        return dict(reached=True, targets={"c": _target("CROSSING_STAND_ON", 15.0)},
                    maneuver_list=[_maneuver(10.0, 45.0, ["c"], {"c": _geometry(range_, 60.0, 30.0)})])
    passed, reasons = METRICS.verdict("x", metrics(80.0), **LIMITS)
    assert not passed and "rule 17" in reasons[0]
    assert METRICS.verdict("x", metrics(32.0), **LIMITS) == (True, [])


# 同一目标先是追越（本船让路）、解除后又以交叉直航相遇：净距按最近会遇时刻的局面判，机动按机动开始时的局面判。
def test_situation_follows_the_encounter_episode():
    episodes = [[0.0, "OVERTAKING"], [160.0, "CROSSING_STAND_ON"]]
    target = _target(METRICS.situation_at(episodes, 200.0), 16.0, episodes=episodes)
    target["time_of_cpa"] = 200.0
    early = _maneuver(0.0, 30.0, ["d"], {"d": _geometry(150.0, 120.0)})
    metrics = dict(reached=True, targets={"d": target}, maneuver_list=[early])
    assert METRICS.verdict("x", metrics, **LIMITS) == (True, [])
    target["situation"] = "OVERTAKING"
    target["situations"] = [[0.0, "OVERTAKING"]]
    passed, reasons = METRICS.verdict("x", metrics, **LIMITS)
    assert not passed and "rule 8(d)" in reasons[0]


# 记录器：继续执行的机动期间新出现风险的目标记为已覆盖；局面按进入时刻分段。
def test_recorder_tracks_coverage_and_episodes():
    recorder = METRICS.Recorder(1.25)
    truth = {"a": (100.0, 0.0, -2.0, 0.0, 3.0), "b": (0.0, 100.0, 0.0, -2.0, 3.0)}
    recorder.sample(0.0, (0.0, 0.0, 0.0, 2.0), truth)
    recorder.encounters([dict(id="a", situation="HEAD_ON", since=0.0)])
    recorder.risk(0.0, ["a"], kept=False)
    recorder.maneuver(0.0, (0.0, 0.0, 0.0, 2.0), 30.0, 1.0, "starboard 30", truth, ["a", "b"], ["a"])
    recorder.risk(5.0, ["a", "b"], kept=True)
    recorder.encounters([dict(id="a", situation="HEAD_ON", since=0.0), dict(id="b", situation="CROSSING_STAND_ON",
                                                                            since=5.0)])
    recorder.encounters([dict(id="b", situation="CROSSING_GIVE_WAY", since=30.0)])
    recorder.sample(1.0, (2.0, 0.0, 0.0, 2.0), truth)
    result = recorder.metrics(True)
    assert result["targets"]["a"]["covered_by"] is None
    assert result["targets"]["b"]["covered_by"] == 0.0
    assert result["targets"]["b"]["situations"] == [[5.0, "CROSSING_STAND_ON", None, None],
                                                [30.0, "CROSSING_GIVE_WAY", None, None]]
    assert METRICS.situation_at(result["targets"]["b"]["situations"], 10.0) == "CROSSING_STAND_ON"
    assert METRICS.situation_at(result["targets"]["b"]["situations"], 40.0) == "CROSSING_GIVE_WAY"


# 规则 18：左舷的特殊船可以向左从它船尾通过；右舷的特殊船不许左转。
def test_privileged_vessel_port_turn_depends_on_its_side():
    port_side = dict(reached=True, targets={"p": _target("PRIVILEGED_VESSEL", 30.0)},
                     maneuver_list=[_maneuver(0.0, -30.0, ["p"], {"p": _geometry(150.0, 60.0, bearing=30.0)})])
    assert METRICS.verdict("x", port_side, **LIMITS) == (True, [])
    starboard_side = dict(reached=True, targets={"p": _target("PRIVILEGED_VESSEL", 30.0)},
                          maneuver_list=[_maneuver(0.0, -30.0, ["p"], {"p": _geometry(150.0, 60.0, bearing=-30.0)})])
    passed, reasons = METRICS.verdict("x", starboard_side, **LIMITS)
    assert not passed and "turned to port" in reasons[0]


# 多船会遇：没有声明背离的左转、直航船提前机动、右舷对右舷通过都判错；声明了规则背离（2(b)）的不判错但会列出。
def test_multi_target_rules_need_a_declared_departure():
    geometry = {"a": _geometry(200.0, 60.0, bearing=5.0), "b": _geometry(150.0, 60.0, bearing=-60.0)}
    targets = {"a": _target("HEAD_ON", 30.0), "b": _target("CROSSING_GIVE_WAY", 30.0)}
    undeclared = dict(reached=True, targets=targets, maneuver_list=[_maneuver(0.0, -45.0, ["a", "b"], geometry)])
    passed, reasons = METRICS.verdict("x", undeclared, **LIMITS)
    assert not passed and any("undeclared alteration to port" in r for r in reasons)
    declared_maneuver = dict(_maneuver(0.0, -45.0, ["a", "b"], geometry), departure=["rule 14/15/18 alteration to port"])
    declared = dict(reached=True, targets=targets, maneuver_list=[declared_maneuver])
    assert METRICS.verdict("x", declared, **LIMITS) == (True, [])
    assert declared["declared_departures"][0]["departure"]
    stand_on = {"a": _target("CROSSING_STAND_ON", 30.0), "b": _target("OVERTAKEN", 30.0)}
    early = dict(reached=True, targets=stand_on, maneuver_list=[_maneuver(0.0, 30.0, ["a", "b"], {
        "a": _geometry(300.0, 90.0, bearing=40.0), "b": _geometry(300.0, 120.0, bearing=170.0)})])
    passed, reasons = METRICS.verdict("x", early, **LIMITS)
    assert not passed and any("stand-on vessel maneuvered early" in r for r in reasons)
    starboard_pass = dict(reached=True, targets={"a": _target("HEAD_ON", 25.0, passed_on="starboard"),
                                                 "b": _target("CROSSING_GIVE_WAY", 30.0)},
                          maneuver_list=[_maneuver(0.0, 30.0, ["a", "b"], geometry)])
    passed, reasons = METRICS.verdict("x", starboard_pass, **LIMITS)
    assert not passed and any("multi-target rule 14" in r for r in reasons)


# 目标的风险出现时已由进行中的机动覆盖：后来的平行航线调整不再查 8(b)。起步时（实际航速 0）按计划航速判断是否在追越。
def test_covered_targets_and_intended_speed():
    covered = dict(reached=True, targets={"a": _target("HEAD_ON", 30.0, first_risky=18.0, covered_by=0.0)},
                   maneuver_list=[_maneuver(66.0, 0.0, ["a"], {"a": _geometry(100.0, 25.0)})])
    assert METRICS.verdict("x", covered, **LIMITS) == (True, [])
    ahead = METRICS.geometry((0.0, 0.0), 0.0, 0.0, (100.0, 0.0), (0.7, 0.0))
    assert not ahead["overtaking"]
    assert METRICS.geometry((0.0, 0.0), 0.0, 0.0, (100.0, 0.0), (0.7, 0.0), intended_speed=2.0)["overtaking"]
