# ccs_controller：交付的救援艇控制器（原样保留）

本目录是 2026-10-24 收到的 `CCS-controller`，六个文件逐字节原样复制，**不要在这里修改**；
救援艇适配（推力系数标定、速度表前馈、按航速调度的艏向增益、1 Hz 参数，以及对照用的喷口偏转分配）都在上一级的 `jet_control.py` 里。
以后收到新版本，直接覆盖本目录再看 `jet_control.py` 是否要跟着改。2026-10-28 核对过 `E:\CCS-controller` 里的同名文件，
六个与本目录相同（`thrust_allocator.py` 的 SHA-256 同为 `bf44c2e4f8f7b709…`）。

| 文件 | SHA-256 前 16 位 | 与仓库根 `0924controller/` 相比 |
|---|---|---|
| `__init__.py` | `c8ff671051fc5a61` | 相同 |
| `pi_controller.py` | `91ab3f51b176a9d3` | 相同（纵向 PI，输出纵向力 N） |
| `adrc_controller.py` | `896db001ef99261d` | 相同（改进 ADRC，输出转艏力矩 N·m） |
| `heading_linear_regression_filter.py` | `ba4ae6e8994c8a0a` | 相同 |
| `lateral_controller.py` | `e58846243d258b96` | 相同（横向力，需要全回转推进器，救援艇不用） |
| `thrust_allocator.py` | `bf44c2e4f8f7b709` | 改了：喷口直径 1 m、间距 1.6 m、转速 ±2300、角度 ±45° 对应 ±100%、输出百分比 |

`jet_control.py` 用其中的 `PIController`、`ADRCController` 和 `ThrustAllocator`（模式 0），不用 `LateralController`。
`ThrustAllocator` 模式 0 把纵向力两台平分、转艏力矩全部分给左右推进器的推力差（力臂 0.8 m），舵角恒为 0；
`jet_allocation: differential`（默认）就是原样调用它，只通过配置项 `thrust_coefficient` 把推力模型改成满转速 = 10 kN/台
（交付值 100% 转速约 735 kN/台，与两台 331 kW 主机不符）。模式 1 舵角只产生横向力，某台需要反推时会输出 45° 舵角加正车，不用。
`jet_allocation: nozzle` 是 2026-10-24 起的另一种做法：不用 `ThrustAllocator`，两台同令、靠喷口偏转转向（力臂取喷口到重心约 5.5 m）。
`__init__.py` 的 `__all__` 列了没有导入的 `LateralController`，用 `from ... import *` 会报错，按名字导入不受影响。
