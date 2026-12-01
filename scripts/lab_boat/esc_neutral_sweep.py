"""找电调停转点：从无脉冲开始，先给 1500 us，再逐档往下降到 1000 us，最后关掉输出。

两路同时输出同一脉宽；每档保持 HOLD 秒并打印板上时刻，供现场对照桨的表现。
任何退出路径（正常结束、Ctrl-C、SIGTERM、异常）都把 PCA9685 全部通道设为无脉冲。
"""
import signal
import sys
import time

from smbus2 import SMBus

BUS, ADDR, CHANNELS = 7, 0x41, (0, 1)
HOLD = 3.0
STEPS = [None, 1500, 1475, 1450, 1425, 1400, 1350, 1300, 1200, 1100, 1000, None]


def set_off(bus):
    # 全部通道 FULL OFF（LEDn_OFF_H bit4），电调收不到脉冲。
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
    # 上电复位后芯片休眠、预分频为默认 30（200 Hz）：先关输出，再设 50 Hz 并唤醒。
    set_off(bus)
    bus.write_byte_data(ADDR, 0x00, 0x10)            # sleep, required to change prescale
    bus.write_byte_data(ADDR, 0xFE, int(round(25e6 / (4096 * 50.0))) - 1)
    bus.write_byte_data(ADDR, 0x00, 0x00)            # wake
    time.sleep(0.005)
    bus.write_byte_data(ADDR, 0x00, 0x80)            # restart
    print(f"PCA9685 已初始化：MODE1=0x{bus.read_byte_data(ADDR, 0x00):02X} "
          f"PRESCALE={bus.read_byte_data(ADDR, 0xFE)}", flush=True)
    try:
        for pulse in STEPS:
            if pulse is None:
                set_off(bus)
                label = "无脉冲"
            else:
                set_pulse(bus, pulse)
                label = f"{pulse} us"
            print(f"{time.strftime('%H:%M:%S')}  两路 {label}", flush=True)
            time.sleep(HOLD)
    except KeyboardInterrupt:
        print("中断", flush=True)
    finally:
        set_off(bus)
        print(f"{time.strftime('%H:%M:%S')}  结束：全部通道无脉冲", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
