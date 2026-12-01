# PCA9685 寄存器序列测试：用记录写入的假设备代替 /dev/i2c-N。
"""PCA9685 initialisation and channel writes."""
import pytest

from usv_thruster_pwm.pca9685 import PCA9685


# 只记录写入字节的假 I2C 设备。
class FakeDevice:
    def __init__(self):
        self.writes = []
        self.closed = False

    def write(self, data):
        self.writes.append(list(data))

    def close(self):
        self.closed = True


# 50 Hz 时预分频为 121，初始化按 睡眠+自增 → 写分频 → 唤醒 → 重启 的顺序。
def test_initialisation_sets_prescale_and_auto_increment():
    device = FakeDevice()
    chip = PCA9685(device, 50.0, sleep=lambda seconds: None)
    assert chip.prescale == 121
    assert chip.frequency_hz == pytest.approx(25e6 / (4096 * 122))
    assert device.writes == [[0x00, 0x30], [0xFE, 121], [0x00, 0x20], [0x00, 0xA0]]


# 1500 us 与 9.py 的换算一致（307 计数），四个寄存器在一次写入中更新。
def test_pulse_is_written_to_the_channel_registers_in_one_transaction():
    device = FakeDevice()
    chip = PCA9685(device, 50.0, sleep=lambda seconds: None)
    device.writes.clear()
    assert chip.set_pulse_us(1, 1500.0) == 307 == int(1500 * 4096 / 20000)
    assert chip.set_pulse_us(0, 2000.0) == 410
    assert device.writes == [[0x0A, 0, 0, 307 & 0xFF, 307 >> 8], [0x06, 0, 0, 410 & 0xFF, 410 >> 8]]
    chip.close()
    assert device.closed


@pytest.mark.parametrize("channel, pulse", [(16, 1500.0), (-1, 1500.0), (0, -1.0), (0, 25000.0)])
def test_invalid_channel_or_pulse_is_rejected(channel, pulse):
    chip = PCA9685(FakeDevice(), 50.0, sleep=lambda seconds: None)
    with pytest.raises(ValueError):
        chip.set_pulse_us(channel, pulse)


@pytest.mark.parametrize("frequency", [10.0, 2000.0, float("nan")])
def test_invalid_frequency_is_rejected(frequency):
    with pytest.raises(ValueError):
        PCA9685(FakeDevice(), frequency, sleep=lambda seconds: None)
