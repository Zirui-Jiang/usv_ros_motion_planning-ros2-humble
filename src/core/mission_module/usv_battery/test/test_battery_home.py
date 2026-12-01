# 起航点记录、固定坐标与文件保存/过期的测试。
"""HomeStore persistence."""
import math

from usv_battery.home import HomeStore


# 只认第一个任务；force 可改；固定坐标不可改。
def test_first_record_wins_unless_forced_and_fixed_is_final(tmp_path):
    store = HomeStore(str(tmp_path / "home.json"))
    assert store.home is None
    assert store.record(1.0, 2.0, "first_task")
    assert not store.record(9.0, 9.0, "first_task")
    assert store.record(3.0, 4.0, "manual", force=True) and store.home == (3.0, 4.0)
    fixed = HomeStore("", fixed=(5.0, 6.0))
    assert fixed.fixed and not fixed.record(0.0, 0.0, "manual", force=True) and fixed.home == (5.0, 6.0)
    assert HomeStore("", fixed=(math.nan, math.nan)).home is None


# 重启后读回保存的点；超过保留时长不用；时钟回退（早于保存时刻）仍用。
def test_saved_home_survives_restart_until_it_expires(tmp_path):
    path = str(tmp_path / "state" / "home.json")
    now = 1000.0
    HomeStore(path, 6.0, wall_clock=lambda: now).record(7.0, 8.0, "first_task")
    assert HomeStore(path, 6.0, wall_clock=lambda: now + 3600.0).home == (7.0, 8.0)
    assert HomeStore(path, 6.0, wall_clock=lambda: now + 7 * 3600.0).home is None
    assert HomeStore(path, 6.0, wall_clock=lambda: 0.0).home == (7.0, 8.0)
