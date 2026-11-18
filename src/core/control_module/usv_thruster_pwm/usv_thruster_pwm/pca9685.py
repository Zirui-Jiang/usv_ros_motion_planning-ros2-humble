# PCA9685 16 路 PWM 驱动：Linux i2c-dev 直接读写寄存器，不依赖 smbus2，便于在 ROS 容器里使用。
"""Minimal PCA9685 driver over Linux i2c-dev.

Register layout follows the NXP PCA9685 datasheet. Auto-increment is enabled so
the four LEDn registers of a channel are written in one I2C transaction and the
ESC never sees a half-updated pulse.
"""
import fcntl
import math
import os
import time

I2C_SLAVE = 0x0703
MODE1 = 0x00
PRESCALE = 0xFE
LED0_ON_L = 0x06
MODE1_RESTART = 0x80
MODE1_AI = 0x20
MODE1_SLEEP = 0x10
CHANNELS = 16
TICKS = 4096


# 打开 /dev/i2c-N 并绑定从机地址；write 发原始字节，read_register 先写寄存器号再读一字节。
class LinuxI2CDevice:
    """Raw i2c-dev transport bound to one slave address."""

    # 打开总线设备文件并设置从机地址，失败时关闭文件描述符再抛出。
    def __init__(self, bus, address):
        if not 0x03 <= int(address) <= 0x77:
            raise ValueError("I2C address must be a 7-bit device address")
        self.fd = os.open(f"/dev/i2c-{int(bus)}", os.O_RDWR)
        try:
            fcntl.ioctl(self.fd, I2C_SLAVE, int(address))
        except OSError:
            os.close(self.fd)
            raise

    # 一次 I2C 写事务；写入字节数不足视为失败。
    def write(self, data):
        payload = bytes(data)
        if os.write(self.fd, payload) != len(payload):
            raise OSError("short I2C write")

    # 先写寄存器号再读一个字节（PCA9685 保留寄存器指针，可分两次事务）。
    def read_register(self, register):
        self.write([register])
        data = os.read(self.fd, 1)
        if len(data) != 1:
            raise OSError("short I2C read")
        return data[0]

    # 关闭设备文件，可重复调用。
    def close(self):
        if self.fd is not None:
            os.close(self.fd)
            self.fd = None


# PCA9685 芯片：设定 PWM 频率并按微秒写各通道脉宽；实际周期按预分频取整后的频率计算。
class PCA9685:
    """Set ESC pulse widths on PCA9685 channels."""

    # 按目标频率和振荡器频率算预分频并完成初始化（睡眠改分频 → 唤醒 → 重启输出）。
    def __init__(self, device, frequency_hz=50.0, oscillator_hz=25_000_000.0, sleep=time.sleep):
        if not (math.isfinite(frequency_hz) and 24.0 <= frequency_hz <= 1526.0):
            raise ValueError("PCA9685 frequency must be within 24..1526 Hz")
        if not (math.isfinite(oscillator_hz) and 20e6 <= oscillator_hz <= 30e6):
            raise ValueError("oscillator_hz must be close to the 25 MHz internal clock")
        self.device = device
        self.prescale = max(3, min(255, int(round(oscillator_hz / (TICKS * frequency_hz))) - 1))
        self.frequency_hz = oscillator_hz / (TICKS * (self.prescale + 1))
        self.period_us = 1e6 / self.frequency_hz
        # The prescaler can only be written while the oscillator sleeps.
        device.write([MODE1, MODE1_SLEEP | MODE1_AI])
        device.write([PRESCALE, self.prescale])
        device.write([MODE1, MODE1_AI])
        sleep(0.001)  # datasheet: 500 us for the oscillator to stabilise
        device.write([MODE1, MODE1_AI | MODE1_RESTART])

    # 把微秒脉宽换成 0..4095 计数并一次写入该通道的四个寄存器。
    def set_pulse_us(self, channel, pulse_us):
        if not 0 <= int(channel) < CHANNELS:
            raise ValueError("PCA9685 channel must be 0..15")
        if not (math.isfinite(pulse_us) and 0.0 <= pulse_us < self.period_us):
            raise ValueError("pulse width must fit inside one PWM period")
        ticks = min(TICKS - 1, int(round(pulse_us / self.period_us * TICKS)))
        self.device.write([LED0_ON_L + 4 * int(channel), 0, 0, ticks & 0xFF, ticks >> 8])
        return ticks

    # 关闭底层设备。
    def close(self):
        close = getattr(self.device, "close", None)
        if close is not None:
            close()
