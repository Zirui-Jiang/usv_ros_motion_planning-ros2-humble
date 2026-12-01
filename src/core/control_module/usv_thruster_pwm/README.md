# usv_thruster_pwm：实船 PCA9685 电调输出

把航控 `usv_control` 发出的归一化左右桨命令，经 PCA9685 换成电调 PWM 脉宽。适用于 Jetson 上的 30 kg 双桨实船。

本节点不做控制计算。艏向、航速控制仍由 `usv_control` 的 ADRC 完成，实船参数在 `usv_navigation/config/robots/otter/controller_params_otter_real.yaml`。

## 数据流

```
usv_control ──thrusters/left_thrust_cmd  (Float32, -1..1)──┐
            ──thrusters/right_thrust_cmd (Float32, -1..1)──┴─> thruster_pwm ──I2C──> PCA9685 ──PWM──> 左/右电调
                                                                    └──> thrusters/pwm_status (String, JSON)
```

## 换算

- 命令为 0（含绝对值不超过 0.001）时输出 `neutral_us`（默认 1500 us，停转）。
- 正命令 u：`neutral + deadband + u × (forward_max − neutral − deadband)`，满命令对应 2000 us。
- 负命令：`allow_reverse: false`（默认）时一律输出中位，只有电调确认支持倒车才打开。
- 非有限值、超时、从未收到命令时，两路都输出中位。
- 变化量限制 `max_step_us`（参数文件里为 50 us，包内默认 0 即不限）：每拍脉宽最多加减这么多，20 Hz 时从 1500 到 2000 约 0.5 秒。目标为中位（取消导航、0332 刹停、命令超时，以及不允许倒车时的负命令）时**直接回中位**、不受限；正转切反转时先回中位再从中位爬升。

默认值取自 Jetson 桌面的键盘遥控脚本 `9.py`：I2C 总线 7、地址 0x41、50 Hz、左电机通道 1、右电机通道 0、脉宽 1500–2000 us。全部参数及说明见 `config/thruster_pwm.yaml`。

## 安全行为

- 上电后先保持中位 `arm_time` 秒（默认 3 秒），供电调解锁；不照搬 `9.py` 先给 2000 us 两秒的做法。
- 任一路超过 `command_timeout`（默认 0.5 秒）没有新命令，两路都回中位。
- 正常退出（Ctrl+C、`docker stop`、SIGTERM）时先写中位再关闭设备。
- **进程被强杀或断电时 PCA9685 会保持最后一拍的脉宽**，软件无法兜底。台架测试必须拆桨，或者手边有硬件急停。
- 本节点与 `9.py` 不能同时运行，两者会互相覆盖同一块芯片的寄存器。
- `dry_run: true`（默认参数文件里的值）时不打开 I2C，只计算并发布脉宽，可用来核对接线前的整条链路。

## 启动

```bash
ros2 launch usv_thruster_pwm thruster_pwm.launch.py robot_namespace:=otter \
  thruster_pwm_params:=/path/to/thruster_pwm.yaml
ros2 topic echo /otter/thrusters/pwm_status
```

在 Docker 中运行时，容器要加 `--device /dev/i2c-7`。I2C 直接通过 Linux `i2c-dev` 读写，不依赖 `smbus2`。

## 待实船确认

- 包内默认 `allow_reverse: false`。2026-11-17 确认电调可反转、但不建议长时间倒航；11-19 用户要求先不用反转，Jetson 部署的参数文件也改回 `allow_reverse: false`（刹车即停桨）。
- 起转死区多大（`9.py` 用 1575 us 起步）。
- 若是带“刹车后再倒车”逻辑的车模电调，正转切反转时第一次反向脉宽只会刹车，要回中位再给一次才倒转；船用电调一般没有这个逻辑，台架上要确认。
- 电机转向是否与左右命令一致，反了就设置 `left_inverted` / `right_inverted`。
- 满油门的实际推力。航控按 Otter 的 `max_force` 180 N 把力换成归一化命令，与实船推力不符时，速度环和艏向环的实际增益会随之变化。
