# 电压→电量换算与滑动平均窗口的纯算法测试。
"""State of charge lookup and averaging window."""
import pytest

from usv_battery.soc import VoltageWindow, cell_percent, pack_percent


# 查表端点、表内插值和 3 串整包换算。
def test_percent_table_and_pack_conversion():
    assert cell_percent(4.3) == 100.0
    assert cell_percent(3.0) == 0.0
    assert cell_percent(3.73) == pytest.approx(20.0)
    assert cell_percent(3.74) == pytest.approx(22.5)
    assert pack_percent(12.6, 3) == 100.0
    assert pack_percent(11.19, 3) == pytest.approx(20.0)
    # 12-01 实测空闲 11.74 V，约六成多电。
    assert 60.0 < pack_percent(11.74, 3) < 70.0
    with pytest.raises(ValueError):
        pack_percent(12.0, 0)


# 窗口攒满前不给平均值；断读后清空重新攒；短暂跌落被平均掉。
def test_window_needs_full_span_and_resets_after_gap():
    window = VoltageWindow(10.0, 1.0)
    for second in range(9):
        window.add(float(second), 11.5)
        assert window.average(float(second)) is None
    window.add(9.0, 11.5)
    window.add(10.0, 10.4)   # one dip under load
    assert window.average(10.0) == pytest.approx((11.5 * 10 + 10.4) / 11)
    assert window.average(14.0) is None       # stale
    window.add(20.0, 11.0)
    assert window.average(20.0) is None       # gap cleared the window
