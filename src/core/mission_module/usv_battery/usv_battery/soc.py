# 电池电压 → 剩余电量：三元锂单节电压查表线性插值，加滑动平均，滤掉推进加速或读数抖动造成的瞬时跌落。
"""Voltage based state of charge for a series lithium pack."""
from bisect import bisect_left
from collections import deque

# 三元锂（NMC）单节轻载电压与剩余电量（%）对照，电压升序。
# The Jetson draws about 0.5-1 A from the pack, close enough to rest voltage for this table.
NMC_CELL_TABLE = (
    (3.27, 0.0), (3.61, 5.0), (3.69, 10.0), (3.71, 15.0), (3.73, 20.0), (3.75, 25.0),
    (3.77, 30.0), (3.79, 35.0), (3.80, 40.0), (3.82, 45.0), (3.84, 50.0), (3.85, 55.0),
    (3.87, 60.0), (3.91, 65.0), (3.95, 70.0), (3.98, 75.0), (4.02, 80.0), (4.08, 85.0),
    (4.11, 90.0), (4.15, 95.0), (4.20, 100.0),
)


# 按单节电压查表插值出剩余电量，超出表两端时取端点值。
def cell_percent(cell_voltage, table=NMC_CELL_TABLE):
    voltages = [row[0] for row in table]
    if cell_voltage <= voltages[0]:
        return table[0][1]
    if cell_voltage >= voltages[-1]:
        return table[-1][1]
    index = bisect_left(voltages, cell_voltage)
    (v0, p0), (v1, p1) = table[index - 1], table[index]
    return p0 + (p1 - p0) * (cell_voltage - v0) / (v1 - v0)


# 整包电压按串数折成单节后查表。
def pack_percent(pack_voltage, cells, table=NMC_CELL_TABLE):
    if cells < 1:
        raise ValueError("cells must be at least 1")
    return cell_percent(pack_voltage / cells, table)


# 固定时长的滑动平均窗口：窗口没攒满（刚启动或读数中断后）不给平均值，避免拿一两个点就下结论。
class VoltageWindow:
    """Average of the readings in the last ``seconds``; None until the window is full."""

    def __init__(self, seconds, period):
        if seconds <= 0.0 or period <= 0.0:
            raise ValueError("window seconds and sample period must be positive")
        self.seconds, self.period = float(seconds), float(period)
        self.samples = deque()

    # 加一个读数（单调时钟秒）；两次读数间隔超过三个周期说明传感器断过，清空重新攒。
    def add(self, now, volts):
        if self.samples and now - self.samples[-1][0] > 3.0 * self.period:
            self.samples.clear()
        self.samples.append((now, float(volts)))
        while self.samples and now - self.samples[0][0] > self.seconds:
            self.samples.popleft()

    # 窗口覆盖不到设定时长（容许一个周期的余量）或读数已过期时返回 None。
    def average(self, now):
        if not self.samples or now - self.samples[-1][0] > 3.0 * self.period:
            return None
        if self.samples[-1][0] - self.samples[0][0] < self.seconds - 1.5 * self.period:
            return None
        return sum(volts for _, volts in self.samples) / len(self.samples)
