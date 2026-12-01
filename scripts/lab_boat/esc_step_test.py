"""电调正反转与中位试验：解锁 → 正转 → 中位 → 反转 → 中位 → 再反转 → 中位 → 无脉冲。

两路同时输出同一脉宽；第二次反转用来判断电调是否“先刹车、回中位后才倒车”。
任何退出路径都把 PCA9685 全部通道设为无脉冲。
"""
import signal
import sys
import time

from smbus2 import SMBus

BUS, ADDR, CHANNELS = 7, 0x41, (0, 1)
# (脉宽 us 或 None=无脉冲, 秒, 说明)
PROFILE = [
    (None, 10.0, "无脉冲（准备）"),
    (1500, 6.0, "中位 1500，等解锁提示音"),
    (1575, 3.0, "正转 1575"),
    (1500, 3.0, "中位 1500"),
    (1425, 3.0, "反转 1425（第一次）"),
    (1500, 3.0, "中位 1500"),
    (1425, 3.0, "反转 1425（第二次）"),
    (1500, 3.0, "中位 1500"),
    (None, 1.0, "无脉冲，结束"),
]


def set_off(bus):
    for ch in range(16):
        bus.write_byte_data(ADDR, 0x06 + 4 * ch + 2, 0x00)
        bus.write_byte_data(ADDR, 0x06 + 4 * ch + 3, 0x10)


def set_pulse(bus, pulse_us):
    prescale = bus.read_byte_data(ADDR, 0xFE)
    period_us = (prescale + 1) * 4096 / 25e6 * 1e6
    ticks = int(round(pulse_us / period_us * 4096))
    for ch in CHANNELS:
        base = 0x06 + 4 * ch
        for i, value in enumerate((0, 0, ticks & 0xFF, ticks >> 8)):
            bus.write_byte_data(ADDR, base + i, value)


def main():
    bus = SMBus(BUS)

    def _stop(signum, frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, _stop)
    set_off(bus)
    bus.write_byte_data(ADDR, 0x00, 0x10)
    bus.write_byte_data(ADDR, 0xFE, int(round(25e6 / (4096 * 50.0))) - 1)
    bus.write_byte_data(ADDR, 0x00, 0x00)
    time.sleep(0.005)
    bus.write_byte_data(ADDR, 0x00, 0x80)
    print(f"PCA9685 已初始化：PRESCALE={bus.read_byte_data(ADDR, 0xFE)}", flush=True)
    start = time.monotonic()
    try:
        for pulse, seconds, label in PROFILE:
            if pulse is None:
                set_off(bus)
            else:
                set_pulse(bus, pulse)
            print(f"{time.strftime('%H:%M:%S')}  +{time.monotonic() - start:4.1f}s  {label}", flush=True)
            time.sleep(seconds)
    except KeyboardInterrupt:
        print("中断", flush=True)
    finally:
        set_off(bus)
        print(f"{time.strftime('%H:%M:%S')}  结束：全部通道无脉冲", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
