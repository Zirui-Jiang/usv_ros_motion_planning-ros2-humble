#!/usr/bin/env python3
# 实船双桨键盘遥控 8.py（油门 + 舵），放在 Jetson 桌面，与原来的 9.py 并存、9.py 不动。
# 2026-11-23 按用户要求改操控逻辑（9.py 的控制逻辑不好用），2026-11-24 部署为 8.py：
#   W/↑ S/↓ 调油门（每档 10%，过 0 进倒车），A/← D/→ 调舵（左右两路差速），C 舵回正，空格全停，q / Ctrl-C 退出。
#   左 = 油门 + 舵，右 = 油门 - 舵；非零命令直接越过电调不转区 1550–1675：
#   正 → 1680…1800 us（前进上限 1800，12-01 由 1750 改），0 → 中位 1610 us，负 → 1545…1475 us（倒车与前进对称）。
# 2026-11-20：中位 1500 → 1610；启动不再先给 2000（电调已解锁时那 2 秒就是满油门），只输出中位 3 秒，旧序列要加 --arm_high。
import sys
import time
import tty
import termios
import math
import select
import argparse
from smbus2 import SMBus

# ================= 参数 =================
def parse_args():
    p = argparse.ArgumentParser(description="实船双桨键盘遥控：油门 + 舵（差速），自动越过电调不转区")
    p.add_argument("--neutral_us", type=int, default=1610, help="停转中位（us），默认1610；电调 1550–1675 不转")
    p.add_argument("--fwd_start_us", type=int, default=1680, help="前进起转脉宽（us），默认1680（刚出不转区）")
    p.add_argument("--fwd_max_us", type=int, default=1800, help="前进上限（us），默认1800")
    p.add_argument("--rev_start_us", type=int, default=1545, help="倒车起转脉宽（us），默认1545（刚出不转区）")
    p.add_argument("--rev_max_us", type=int, default=1500, help="倒车上限（us，越小倒车越猛），默认1500（11-26 用户定的最低值）")
    p.add_argument("--throttle_step", type=float, default=0.1, help="每按一次油门键的变化（满油门 = 1），默认0.1")
    p.add_argument("--steer_step", type=float, default=0.1, help="每按一次舵键的变化（满舵 = 1），默认0.1")
    p.add_argument("--steer_invert", action="store_true", help="A/D 转向反了时加这个")
    p.add_argument("--timeout", type=float, default=300.0, help="超过这么多秒没按键就自动全停，默认300；0 关闭")
    p.add_argument("--arm_high", action="store_true", help="启动时先给 2000 us 2 秒再回中位（旧序列）；电调已解锁时等于满油门 2 秒，只在桨离水时用")
    p.add_argument("--freq", type=int, default=50, help="PCA9685 频率Hz，默认50")
    p.add_argument("--i2c_addr", type=lambda x:int(x,0), default=0x41, help="PCA9685 I2C地址，默认0x41")
    p.add_argument("--i2c_bus", type=int, default=7, help="I2C总线号，默认7")
    p.add_argument("--left_ch", type=int, default=0, help="左桨通道，默认0（11-26 实测）")
    p.add_argument("--right_ch", type=int, default=2, help="右桨通道，默认2（11-26 实测）")
    a = p.parse_args()
    if not (a.rev_max_us <= a.rev_start_us < a.neutral_us < a.fwd_start_us <= a.fwd_max_us <= 2000):
        p.error("脉宽须满足 rev_max_us <= rev_start_us < neutral_us < fwd_start_us <= fwd_max_us <= 2000")
    return a

# ============== PCA9685（保持你原实现） ==============
class PCA9685:
    __MODE1       = 0x00
    __PRESCALE    = 0xFE
    __LED0_ON_L   = 0x06

    def __init__(self, address=0x41, bus_num=7):
        self.bus = SMBus(bus_num)
        self.address = address
        self.reset()

    def reset(self):
        self.write(self.__MODE1, 0x00)
        time.sleep(0.01)

    def write(self, reg, value):
        self.bus.write_byte_data(self.address, reg, value)

    def read(self, reg):
        return self.bus.read_byte_data(self.address, reg)

    def set_pwm_freq(self, freq_hz):
        prescaleval = 25000000.0 / (4096 * freq_hz) - 1
        prescale = int(math.floor(prescaleval + 0.5))
        oldmode = self.read(self.__MODE1)
        self.write(self.__MODE1, (oldmode & 0x7F) | 0x10)  # sleep
        self.write(self.__PRESCALE, prescale)
        self.write(self.__MODE1, oldmode)
        time.sleep(0.005)
        self.write(self.__MODE1, oldmode | 0x80)  # restart

    def set_pwm(self, channel, on, off):
        base = self.__LED0_ON_L + 4 * channel
        self.write(base,     on & 0xFF)
        self.write(base + 1, on >> 8)
        self.write(base + 2, off & 0xFF)
        self.write(base + 3, off >> 8)

    def set_servo_pulse(self, channel, pulse_us):
        # 20ms 周期（50Hz）映射到 0..4095
        pulse_val = int(pulse_us * 4096 / 20000)
        self.set_pwm(channel, 0, pulse_val)

# ============== 终端模式切换（一次性进入/退出） ==============
class RawTTY:
    def __init__(self):
        self.fd = sys.stdin.fileno()
        self._old = None
    def __enter__(self):
        if not sys.stdin.isatty():
            print("[警告] stdin 不是 TTY，键盘输入可能无效。")
            return self
        self._old = termios.tcgetattr(self.fd)
        tty.setraw(self.fd)
        return self
    def __exit__(self, exc_type, exc, tb):
        if self._old is not None:
            termios.tcsetattr(self.fd, termios.TCSADRAIN, self._old)

# ============== 键盘读取（非阻塞 + 缓冲解析） ==============
def read_key(timeout=0.1):
    """返回 'UP'/'DOWN'/'LEFT'/'RIGHT'/'CENTER'/'STOP'/'QUIT' 或 None"""
    if not sys.stdin.isatty():
        time.sleep(timeout)
        return None

    rlist, _, _ = select.select([sys.stdin], [], [], timeout)
    if not rlist:
        return None

    buf = []
    # 尽量把当前可读的字节一次性读完，避免方向键被拆成多段
    while True:
        rlist2, _, _ = select.select([sys.stdin], [], [], 0)
        if not rlist2:
            break
        ch = sys.stdin.read(1)
        if not ch:
            break
        buf.append(ch)

    # 如果只触发一次可读，也要读至少一个字节
    if not buf:
        buf.append(sys.stdin.read(1))

    s = "".join(buf)
    # 停车、退出优先于其他键
    if "\x03" in s or "q" in s or "Q" in s:
        return "QUIT"
    if " " in s:
        return "STOP"
    # 方向键序列（可能在缓冲中间）；先于单字母判断，因为 "\x1b[C" 里有 "C"、"\x1b[D" 里有 "D"
    for seq, key in (("\x1b[A", "UP"), ("\x1b[B", "DOWN"), ("\x1b[C", "RIGHT"), ("\x1b[D", "LEFT")):
        if seq in s:
            return key
    s = s.lower()
    for ch, key in (("w", "UP"), ("s", "DOWN"), ("d", "RIGHT"), ("a", "LEFT"), ("c", "CENTER")):
        if ch in s:
            return key
    return None

# ============== 命令 → 脉宽 ==============
# [-1, 1] 的单路命令换成脉宽：0 为中位，非零直接从起转点开始，越过电调不转区。
def command_to_us(value, args):
    if abs(value) < 1e-6:
        return args.neutral_us
    if value > 0:
        return args.fwd_start_us + value * (args.fwd_max_us - args.fwd_start_us)
    return args.rev_start_us + value * (args.rev_start_us - args.rev_max_us)

def clamp1(v):
    return max(-1.0, min(1.0, v))

# 档位取整到步长的整数倍，避免浮点累加出 0.30000000004 这种值导致回不到 0。
def snap(v, step):
    return clamp1(round(v / step) * step)

# 原始模式下换行要带回车；状态行用 \r 原地刷新。
def say(text):
    sys.stdout.write("\r\x1b[K" + text + "\r\n")
    sys.stdout.flush()

def status(text):
    sys.stdout.write("\r\x1b[K" + text)
    sys.stdout.flush()

# ============== 主程序 ==============
if __name__ == '__main__':
    args = parse_args()

    pwm = PCA9685(address=args.i2c_addr, bus_num=args.i2c_bus)
    pwm.set_pwm_freq(args.freq)

    def output(left_us, right_us):
        pwm.set_servo_pulse(args.left_ch,  left_us)
        pwm.set_servo_pulse(args.right_ch, right_us)

    # 启动序列：默认只输出中位 3 秒让电调解锁；--arm_high 才走旧的 2000 → 中位（电调已解锁时 2000 就是满油门）。
    print("初始化...")
    sequence = ((2000, 2), (args.neutral_us, 2)) if args.arm_high else ((args.neutral_us, 3),)
    for d, hold in sequence:
        print(f"  输出 {d} us，{hold} 秒")
        output(d, d)
        time.sleep(hold)

    print("W/↑ 油门+  S/↓ 油门-（过 0 进倒车）  A/← 左舵  D/→ 右舵  C 舵回正  空格 全停  q 退出")
    print(f"[配置] 中位 {args.neutral_us}，前进 {args.fwd_start_us}–{args.fwd_max_us}，倒车 {args.rev_start_us}–{args.rev_max_us} us；"
          f"油门每档 {args.throttle_step:.0%}，舵每档 {args.steer_step:.0%}；{args.timeout:.0f} 秒无按键自动全停")

    throttle = steer = 0.0
    last_input_time = time.time()
    steer_sign = -1.0 if args.steer_invert else 1.0

    try:
        with RawTTY():
            status(f"油门 {throttle:+.0%}  舵 {steer:+.0%}  左 {args.neutral_us} us  右 {args.neutral_us} us")
            while True:
                key = read_key(timeout=0.1)  # 非阻塞轮询

                if key is None:
                    # 长时间没按键且还在出力：自动全停
                    if args.timeout > 0 and time.time() - last_input_time > args.timeout and (throttle or steer):
                        throttle = steer = 0.0
                        output(args.neutral_us, args.neutral_us)
                        say(f"\a[自动停] 超过 {args.timeout:.0f} 秒无按键 → 全停（中位 {args.neutral_us}）")
                        status(f"油门 {throttle:+.0%}  舵 {steer:+.0%}  左 {args.neutral_us} us  右 {args.neutral_us} us")
                    continue

                last_input_time = time.time()
                if key == "QUIT":
                    break
                elif key == "UP":
                    throttle = snap(throttle + args.throttle_step, args.throttle_step)
                elif key == "DOWN":
                    throttle = snap(throttle - args.throttle_step, args.throttle_step)
                elif key == "RIGHT":
                    steer = snap(steer + args.steer_step, args.steer_step)
                elif key == "LEFT":
                    steer = snap(steer - args.steer_step, args.steer_step)
                elif key == "CENTER":
                    steer = 0.0
                elif key == "STOP":
                    throttle = steer = 0.0

                # 右舵：左桨加、右桨减（--steer_invert 反过来）
                left = clamp1(throttle + steer_sign * steer)
                right = clamp1(throttle - steer_sign * steer)
                left_us, right_us = command_to_us(left, args), command_to_us(right, args)
                output(left_us, right_us)
                status(f"油门 {throttle:+.0%}  舵 {steer:+.0%}  左 {left_us:.0f} us  右 {right_us:.0f} us   ")

    except KeyboardInterrupt:
        pass
    finally:
        # 退出时两路回中位并保持，不再写 0：写 0 即 ON=OFF=0，两路电调都会失控（11-26 实船）；芯片在脚本退出后会一直发中位。
        for _ in range(3):
            output(args.neutral_us, args.neutral_us)
            time.sleep(0.1)
        print(f"\r\n已退出：两路保持中位 {args.neutral_us} us。")
