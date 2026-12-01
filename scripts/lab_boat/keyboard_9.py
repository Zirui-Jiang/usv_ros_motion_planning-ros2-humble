#!/usr/bin/env python3
# 键盘遥控实船双桨（桌面 9.py 的修正版，2026-11-19）：推力方向、左右通道、中位与导航电调节点共用部署层 thruster_pwm.yaml。
"""Keyboard teleop for the lab boat's two ESCs on the PCA9685 (I2C bus 7, 0x41).

Fixes over the original 9.py:
* no 2000 us burst at start-up: it outputs neutral for a few seconds so the ESCs arm;
* forward/backward, channels and neutral come from the deployment's thruster_pwm.yaml,
  the same file the navigation's ESC node reads (on this boat pulses above 1500 us push
  backwards, so both channels are inverted there);
* the throttle is a signed command around neutral: S slows down, stops and reverses;
* no automatic throttle change after idle time;
* key auto-repeat is rate limited and the command is capped by --limit;
* every exit path (q, Ctrl-C, closed terminal, SIGTERM, error) cuts both channels to no pulse.

Keys: W/Up forward  S/Down back  A/Left turn left  D/Right turn right  space stop (neutral)
      [ / ] neutral -5 / +5 us, to find the ESC stop point   q quit
"""
import argparse
import select
import signal
import subprocess
import sys
import termios
import time
import tty

from smbus2 import SMBus

CONFIG = "/home/usv/usv-deployment/thruster_pwm.yaml"
# 与 usv_thruster_pwm 节点同名同义的参数；文件里没有的取这里的值。
DEFAULTS = {
    "dry_run": True, "i2c_bus": 7, "i2c_address": 65, "pwm_frequency": 50.0, "oscillator_hz": 25_000_000.0,
    "left_channel": 1, "right_channel": 0, "left_inverted": False, "right_inverted": False,
    "neutral_us": 1500.0, "forward_max_us": 2000.0, "reverse_min_us": 1000.0, "allow_reverse": False,
    "deadband_us": 0.0, "arm_time": 3.0,
}
MOVES = {"FORWARD", "BACK", "LEFT", "RIGHT"}


# 逐行读 ROS 参数 YAML 里的 "键: 值"（只认 DEFAULTS 里的键）；读不到文件返回 None。
def load_config(path):
    values = dict(DEFAULTS)
    try:
        with open(path, encoding="utf-8") as stream:
            lines = stream.readlines()
    except OSError:
        return None
    for line in lines:
        key, separator, raw = line.split("#", 1)[0].partition(":")
        key, raw = key.strip(), raw.strip()
        if not separator or key not in DEFAULTS or not raw:
            continue
        default = DEFAULTS[key]
        if isinstance(default, bool):
            values[key] = raw.lower() == "true"
        elif isinstance(default, int):
            values[key] = int(float(raw))
        else:
            values[key] = float(raw)
    return values


# 与 usv_thruster_pwm.pulse.command_to_pulse 相同的映射：[-1, 1] 命令 → 脉宽，取反后再按中位、死区和行程换算。
def command_to_pulse(command, cfg, neutral, inverted):
    value = max(-1.0, min(1.0, -command if inverted else command))
    if abs(value) < 1e-6:
        return neutral
    if value > 0.0:
        start = neutral + cfg["deadband_us"]
        return start + value * (cfg["forward_max_us"] - start)
    if not cfg["allow_reverse"]:
        return neutral
    start = neutral - cfg["deadband_us"]
    return start + value * (start - cfg["reverse_min_us"])


# PCA9685：初始化频率（与导航电调节点相同的写法），按微秒写脉宽。
class Pca9685:
    def __init__(self, bus, address, frequency_hz, oscillator_hz):
        self.bus, self.address = bus, address
        self.prescale = max(3, min(255, int(round(oscillator_hz / (4096 * frequency_hz))) - 1))
        self.period_us = 1e6 * 4096 * (self.prescale + 1) / oscillator_hz
        bus.write_byte_data(address, 0x00, 0x10 | 0x20)   # sleep + auto-increment: prescale is writable
        bus.write_byte_data(address, 0xFE, self.prescale)
        bus.write_byte_data(address, 0x00, 0x20)
        time.sleep(0.001)
        bus.write_byte_data(address, 0x00, 0x20 | 0x80)   # restart outputs

    def pulse(self, channel, pulse_us):
        ticks = min(4095, max(0, int(round(pulse_us / self.period_us * 4096))))
        self.bus.write_i2c_block_data(self.address, 0x06 + 4 * channel, [0, 0, ticks & 0xFF, ticks >> 8])



# 终端进入/退出原始模式（按键不用回车）。
class RawTTY:
    def __init__(self):
        self.fd, self.old = sys.stdin.fileno(), None

    def __enter__(self):
        self.old = termios.tcgetattr(self.fd)
        tty.setraw(self.fd)
        return self

    def __exit__(self, *_):
        if self.old is not None:
            termios.tcsetattr(self.fd, termios.TCSADRAIN, self.old)


# 原始模式下换行要带回车。
def say(text):
    sys.stdout.write(text + "\r\n")
    sys.stdout.flush()


# 把一段按键字节解析成第一个有意义的动作；方向键序列先于单字符判断（"\x1b[D" 里含有 "[" 和 "D"）。
def parse_keys(text):
    arrows = {"A": "FORWARD", "B": "BACK", "C": "RIGHT", "D": "LEFT"}
    singles = {"w": "FORWARD", "s": "BACK", "a": "LEFT", "d": "RIGHT", " ": "STOP",
               "[": "TRIM_DOWN", "]": "TRIM_UP", "q": "QUIT", "\x03": "QUIT"}
    i = 0
    while i < len(text):
        if text.startswith("\x1b[", i) and i + 2 < len(text):
            action = arrows.get(text[i + 2])
            i += 3
        else:
            action = singles.get(text[i].lower())
            i += 1
        if action is not None:
            return action
    return None


# 读当前可读的全部按键字节（排掉自动连发积压），返回第一个动作；timeout 内没有按键返回 None。
def read_key(timeout):
    ready, _, _ = select.select([sys.stdin], [], [], timeout)
    if not ready:
        return None
    chunks = []
    while select.select([sys.stdin], [], [], 0)[0]:
        chunk = sys.stdin.read(1)
        if not chunk:
            break
        chunks.append(chunk)
    return parse_keys("".join(chunks))


# 导航的电调节点正在真实驱动（进程在跑且 dry_run 为 false）时，两边会抢着写同一块芯片。
def navigation_driver_active(cfg):
    running = subprocess.run(["pgrep", "-f", "thruster_pwm"], stdout=subprocess.DEVNULL).returncode == 0
    return running and not cfg["dry_run"]


def parse_args():
    parser = argparse.ArgumentParser(description="实船双桨键盘遥控（9.py 修正版）")
    parser.add_argument("--config", default=CONFIG, help=f"电调参数文件，默认 {CONFIG}")
    parser.add_argument("--neutral", type=float, help="覆盖文件里的 neutral_us（停转脉宽，us）")
    parser.add_argument("--step", type=float, default=0.05, help="每次按键的油门步长（满油门 = 1），默认 0.05")
    parser.add_argument("--limit", type=float, default=0.5, help="单路油门上限（满油门 = 1），默认 0.5")
    parser.add_argument("--repeat", type=float, default=0.15, help="同类按键最小间隔（秒），限制按住连发，默认 0.15")
    parser.add_argument("--force", action="store_true", help="导航电调节点在真实驱动时也照样运行（不建议）")
    return parser.parse_args()


def main():
    args = parse_args()
    cfg = load_config(args.config)
    if cfg is None:
        print(f"读不到 {args.config}：不知道这条船的推力方向和停转点，不启动。")
        return 1
    if navigation_driver_active(cfg) and not args.force:
        print("导航的电调节点正在驱动电调（dry_run: false），两边会同时写芯片。请先让 Claude 改回 dry_run 或停掉导航容器。")
        return 1
    if not sys.stdin.isatty():
        print("需要在终端里交互运行。")
        return 1

    def stop_signal(signum, _frame):
        raise SystemExit(f"收到信号 {signum}")

    for signum in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(signum, stop_signal)
    try:
        with SMBus(cfg["i2c_bus"]) as bus:
            try:
                drive(bus, cfg, args)
            finally:
                # Cut both channels while the bus is still open, whatever ended the session.
                for channel in (cfg["left_channel"], cfg["right_channel"]):
                    try:
                        bus.write_byte_data(cfg["i2c_address"], 0x06 + 4 * channel + 3, 0x10)
                    except OSError:
                        pass
                print("\n已断开两路信号（无脉冲），电调停转。")
    except (SystemExit, KeyboardInterrupt) as reason:
        if isinstance(reason, SystemExit) and reason.code not in (None, 0):
            print(reason.code)
    return 0


# 初始化芯片、输出中位等电调解锁，然后按键调两路油门；返回即结束（断信号由 main 做）。
def drive(bus, cfg, args):
    neutral = cfg["neutral_us"] if args.neutral is None else args.neutral
    limit = max(0.0, min(1.0, args.limit))
    chip = Pca9685(bus, cfg["i2c_address"], cfg["pwm_frequency"], cfg["oscillator_hz"])

    def apply(left, right):
        pl = command_to_pulse(left, cfg, neutral, cfg["left_inverted"])
        pr = command_to_pulse(right, cfg, neutral, cfg["right_inverted"])
        chip.pulse(cfg["left_channel"], pl)
        chip.pulse(cfg["right_channel"], pr)
        return pl, pr

    print(f"配置 {args.config}：左 = 通道 {cfg['left_channel']}，右 = 通道 {cfg['right_channel']}，"
          f"取反 左 {cfg['left_inverted']} 右 {cfg['right_inverted']}，中位 {neutral:.0f} us，油门上限 {limit:.2f}")
    left = right = 0.0
    apply(left, right)
    print(f"输出中位 {neutral:.0f} us，等 {cfg['arm_time']:g} 秒让电调解锁……")
    time.sleep(cfg["arm_time"])
    steps = {"FORWARD": (1, 1), "BACK": (-1, -1), "LEFT": (-1, 1), "RIGHT": (1, -1)}
    with RawTTY():
        say("W/↑ 前进  S/↓ 后退  A/← 左转  D/→ 右转  空格 停（中位）  [ ] 中位 -5/+5 us  q 退出（断信号）")
        last_move = 0.0
        while True:
            action = read_key(0.1)
            if action is None:
                continue
            if action == "QUIT":
                return
            if action in MOVES:
                now = time.monotonic()
                if now - last_move < args.repeat:
                    continue   # held key: drop auto-repeat faster than --repeat
                last_move = now
                dl, dr = steps[action]
                left = max(-limit, min(limit, round((left + dl * args.step) / args.step) * args.step))
                right = max(-limit, min(limit, round((right + dr * args.step) / args.step) * args.step))
            elif action == "STOP":
                left = right = 0.0
            else:
                neutral = max(1300.0, min(1700.0, neutral + (-5.0 if action == "TRIM_DOWN" else 5.0)))
            pl, pr = apply(left, right)
            note = f"   中位 {neutral:.0f} us（仅本次有效）" if action.startswith("TRIM") else ""
            say(f"左 {left:+.2f} ({pl:.0f} us)   右 {right:+.2f} ({pr:.0f} us){note}")


if __name__ == "__main__":
    sys.exit(main())
