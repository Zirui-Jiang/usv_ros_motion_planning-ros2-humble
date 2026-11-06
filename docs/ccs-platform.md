# CCS 平台对接说明

本系统接北京 CCS 测试平台（《测试平台用户程序通信协议》109 版）。平台负责本船（Transas 救助艇数学模型，双喷泵）和目标船
的运动；本系统用自己的感知、决策（含动态避碰）算出航线跟踪与避让参考，由适配节点 `usv_ccs_bridge` 换成 waterjet 控制
`$OSJET` 发给平台，并上报会遇态势与避让行为。安装、启动和自测步骤见包根目录的 `README.md`；本文说明各部分怎么工作、
有哪些参数和已知限制。

## 1. 组成

`scripts/start_ccs.bash` 启动以下节点（默认命名空间 `/wamv`，ROS 域 45，只走本机回环）：

| 节点 | 包 | 作用 |
|---|---|---|
| `usv_ladds_rx`、`usv_ladds_tx` | `usv_ladds_bridge` | 经 Windows 上的 LaDDS 中继收发 LaDDS 报文：0411 本船 → `/wamv/odom`，0141 目标 → 障碍栅格和目标 JSON；发 0051 模块状态、0052 完成、0053 进度、0255 航段 |
| `usv_ladds_route` | `usv_ladds_bridge` | 0211 航线 → 决策的航路服务；0331 → 主动刹停；0254 完整航路 → 按当前船位回 0255 |
| `usv_ladds_targets` | `usv_ladds_bridge` | 0141 目标 → 动态避碰的目标列表 `/wamv/perception/targets` |
| `usv_ladds_radar` | `usv_ladds_bridge` | 激光聚类转 0141；平台场景没有激光，空转 |
| `mapping`、`costmap`、`usv_perception` | `usv_perception` | 建图（空转）、Nav2 滚动代价地图（0141 障碍层 + 膨胀层）、感知心跳 |
| `usv_simulation` | `usv_decision` | 决策：全局规划、LOS 参考轨迹、动态避碰 |
| `ccs_bridge` | `usv_ccs_bridge` | 适配节点：直连平台 TCP 13145，按决策参考发 `$OSJET`，上报 `$COLTYP`、`$OSCA`、`$OSBHV`，记回执；顶替航控 `usv_control` 发 control 心跳和 `navigation/control_report` |

导航参数以 WAM-V 的配置为底稿，`start_ccs.bash` 按 `usv_ccs_bridge/config/navigation_overrides.yaml` 逐键覆盖成救助艇参数
后写成运行时副本（覆盖了底稿里没有的键会报错）；LaDDS 桥参数取 `usv_ladds_bridge` 的 `route.yaml`（话题换成 `/wamv`），
再叠 `usv_ccs_bridge/config/ladds_overrides.yaml`。

## 2. 协议分工

| 方向 | 报文 | 本系统 |
|---|---|---|
| 输入（LaDDS，由后端转换） | 0411 本船、0141 目标船、0211 航线任务、0331 停船、0254 完整航路 | 经 `usv_ladds_bridge` 进导航栈 |
| 输出（LaDDS） | 0052 完成、0053 进度、0255 当前航段、0051 模块状态 | `usv_ladds_bridge` 发 |
| 输出（TCP 13145，直连平台） | `$OSJET` waterjet 控制、`$COLTYP` 会遇态势、`$OSCA` 避让信息、`$OSBHV` 本船行为 | 适配节点发；平台对每条回的 `@` 回执都记进回执日志 |
| 不归本系统 | `$READY`、`@SCINFO`、`@SCOS`、`@OSCHAR`、`@SPDTB`、`@ROUTE`、`@SCTS`、`@WTREQ`、`@BGNSC`/`@ENDSC`、`@DATA*` | 由其他系统收发；适配节点收到也只提示一次、不处理 |

这是适配节点参数 `handshake: false`（默认）的分工。`handshake: true` 时适配节点自己走 109 版完整握手（见第 8 节）。

## 3. 数据流

```text
CCS 平台 ──(后端转换)──▶ LaDDS 0411 本船 ─▶ usv_ladds_rx ─▶ /wamv/odom ─┬▶ 感知、决策
                         LaDDS 0141 目标 ─▶ usv_ladds_rx ─┬▶ 障碍栅格 /wamv/ladds/obstacle_grid ─▶ 代价地图
                                                          └▶ /ladds/targets ─▶ usv_ladds_targets ─▶ /wamv/perception/targets ─▶ 决策的动态避碰
                         LaDDS 0211 航线 ─▶ usv_ladds_route ─▶ navigation/navigate_route
                                                                         └▶ usv_ccs_bridge：发 TF，读本船状态
CCS 平台 ◀──(TCP 13145)── usv_ccs_bridge
  连着平台、0411 新鲜、有航线任务时每秒：navigation/reference → 纯追踪求期望艏向、航速 → 控制器 → $OSJET
  决策状态里出现新的会遇目标或局面变化 → $COLTYP
  决策状态里出现新的避让机动 → $OSCA + $OSBHV,CA；开始复航 → $OSBHV,RV
  平台的每条 @ 回执 → 回执日志
```

0411、0141、0211 都按同一个原点换成地图坐标（`start_ccs.bash --origin LAT,LON`）。原点要在场景附近；离原点太远时平面近似会把
距离和方位算偏。

## 4. 适配节点

**何时发 `$OSJET`**：连着平台、0411 不过期（`odom_timeout` 3 秒）、并且已有航线任务（`wait_for_task: true`，决策发出了有效参考）
时，每秒一条。断线或 0411 中断时停发，恢复后控制器从头接着算。

**顶替航控**：CCS 包不起 `usv_control`，决策取消任务要等航控回报“实际输出为零”，到达和 0331 刹停完成也只认航控的回报，
所以适配节点自己发 control 心跳（0.2 秒一次，0051 的航控模块状态也看它）和 `navigation/control_report`：带当前参考的任务号、
序号和最近一条发成功的 `$OSJET` 油门（归一到 ±1）。任务的几种结束（代码见 `navigation_link.py`）：

- 到达：最后一段进入执行端终点判定半径（`controller.goal_distance_tolerance`，20 米）即回报完成，不等停稳；决策判 GOAL_REACHED、
  航路节点发 0052。之后停船：纵向推力 0、保持艏向。
- 取消（换航线前、模块重启等）：决策撤销任务的参考一到，马上发一条油门、方位角全为 0 的 `$OSJET` 并回报，决策确认零输出后
  新航线一两秒内接上。之后每秒照发零油门，直到新任务。
- 0331 刹停：油门、方位角归零（不保持艏向：喷泵倒车推力远小于正车，差速保艏向的一正一负合起来仍向前推，船停不下来），
  船速降到 `brake_stop_knots`（0.5 节）以下回报停住，决策判 STOPPED，不发 0052。

**跟踪参考**：取决策参考轨迹上前视距离 `max(lookahead_min, lookahead_time × 航速)`（默认 30 米、6 秒）处的点，纯追踪求期望艏向；
期望航速取参考轨迹的速度。参考超过 `reference_timeout`（5 秒）没更新就不用。

**`$OSJET` 格式**（8 个字段）：`$OSJET,<左主机转速>,<左动力>,<左方位角>,<左翻斗>,<右主机转速>,<右动力>,<右方位角>,<右翻斗>`。
各栏含义（2026-10-30 与平台方确认）：

| 字段 | 含义 | 本系统发什么 |
|---|---|---|
| 1、5 主机转速 | 油门，[0, 100] 整数百分比（平台不收负值，倒车靠动力栏的翻斗） | 推力分配给出的值的绝对值（差速分配为交付 `thrust_allocator.py` 的转速百分比，取整；为负即倒车） |
| 2、6 动力 | 真正的翻斗：100 全速前进、0 挡板盖住无推力、-100 全速倒车 | 推力分配给出的油门为负（倒车）时发 -100，否则发 100 |
| 3、7 方位角 | 舵角，[-45, 45] 度、1 位小数，**左正右负** | 推力分配给出什么就发什么（模式 0 恒为 0） |
| 4、8 翻斗 | 已弃用，没有意义 | 恒发 0 |

方位角的左正右负是平台实际约定（CCS 测试方反馈，与 109 版文档写的左负右正相反），与交付推力分配的角度同号。
喷口偏转分配（`nozzle`）和 `simple` 的舵令按普通舵右正计算，发出前乘 `protocol.AZIMUTH_SIGN`（−1）换成这个约定。
终端状态行、`/wamv/ccs/status` 的方位角与报文同号。平台的左右方位角是同一个喷口角，后面的右方位角会覆盖左方位角，
所以两侧总发同一个值。例如差速转向：`$OSJET,66,100,0.0,0,45,100,0.0,0`。

**`$COLTYP`**：决策判出新的会遇目标或局面变化时发，内容为当前全部会遇目标及其态势（交叉、对遇、追越等）。目标编号取 0141 的
批号（决策目标 id 为 `b<批号>`，没有批号时 `m<MMSI>`、`i<序号>`，上报取其中的数字），所以后端要把平台的目标编号放进 0141 的
`batch`。静止目标、特殊船（规则 18）、能见度不良没有对应态势，不报。

**`$OSCA`、`$OSBHV`**：决策状态里出现开始时刻不同的新机动时，发 `$OSCA,0,<改向角>,<复航时机>` 和 `$OSBHV,CA`。改向角即机动的
偏出角（度，右正左负；只降速不改向时报 0），复航时机按到回归起点的距离 ÷ 当前航速估计（秒）。机动转入回航线、船到回归起点
（`avoidance_arrive_distance` 以内或已越过）或机动提前结束时发一次 `$OSBHV,RV`。直航船保向保速时不报。`report_avoidance: false`
关掉上报。

**回执日志**：适配节点启动时在 ROS 日志目录（`ROS_LOG_DIR`，缺省 `~/.ros/log`；参数 `reply_log_dir` 可另指）建
`ccs_replies_<启动时刻>.log` 并在终端打印路径。每条 `@` 回执一行、制表符分隔：收到时刻（本地时间，毫秒）、回执原文、成功/失败、
错误码、对应的 `$` 报文及其发送时刻、往返毫秒。同类报文按发送顺序配对；断线重连后之前的发送不再配对，没有对应发送的回执
记“没有对应的发送记录”。文件随写随落盘。

**观察**：终端每 `console_status_period` 秒（默认 5，0 为不打印）一行中文状态摘要（平台、本船、任务、指令、避碰、回执），
会遇局面进入、变化、解除和紧急处置各播报一次；完整状态是话题 `/wamv/ccs/status`（每秒一条 JSON：连接、本船状态新鲜度、
最近一次指令、避碰阶段与上报、各类回执的成功/失败次数、回执日志路径、平台拒收的报文）。

## 5. 控制器

参数 `controller` 选择（`ccs_bridge.yaml`）：

### 5.1 `ccs`（默认）：交付的救援艇控制器

交付的 `CCS-controller` 原样放在 `usv_ccs_bridge/ccs_controller/`（来源与校验和见该目录的 README）。用其中的**纵向 PI**
（航速误差 → 纵向力）、**改进 ADRC**（艏向误差 → 转艏力矩）和**推力分配器** `ThrustAllocator`（模式 0），救助艇的适配在
`jet_control.py`：

| 适配 | 做法 |
|---|---|
| 推力标定 | 两台满车总推力 `jet_total_thrust_max` 20 kN（按 2 × 331 kW、38 节、推进效率约 0.6 估），稳态推力 = 阻力 c·U²；PI 的输出叠在稳态推力前馈上 |
| 推力分配（`jet_allocation: differential`，默认） | 原样调用 `ThrustAllocator.compute(纵向力, 转艏力矩, mode=0)`：纵向力两台平分，转艏力矩 ÷ 1.6 m（喷泵间距）加给右舷、从左舷减，方位角恒 0。只通过它的配置项把推力系数标定为满转速 = 10 kN/台（交付默认值在 100% 转速时约 735 kN/台，原样用时 16 节只发约 5% 油门），稳态油门正好落在速度表上。转速百分比取整成 `$OSJET` 油门，两台各限在 ±100%（再受 `telegraph_limit`）；急转时一台可能为负（倒车），报文里该侧主机转速发绝对值、翻斗发 -100 |
| 推力分配（`jet_allocation: nozzle`，备选） | 两台同油门（0–100%，不倒车），转艏力矩由两个喷口同角度偏转产生：力矩 = `jet_nozzle_lever`（5.5 m）× 推力 × sin(方位角)，方位角限在 ±`rudder_limit`（35°）。推力取指令推力与当前航速阻力的大者（`jet_steering_basis: thrust`），平台不给速度表、船又加不起速时改成 `speed`（按实际航速估） |
| 增益调度 | 两个环的增益按当前航速相对 `jet_reference_speed_knots`（16 节）缩放（0.25–2.5 倍） |
| 限幅 | 每拍把 PI 的输出和积分限在“推力不低于零、不高于满推力”的范围；ADRC 力矩限幅：差速为 1.6 m × 10 kN = 16 kN·m，nozzle 为当前推力下喷口能给的最大值；参考航速变化时 PI 积分按航速平方比例换算 |
| 1 Hz | 采样时间 1 s，艏向回归滤波 3 个点（`adrc_filter_window_length`） |
| 交付版本（`ccs_controller_version`） | `"1024"`（默认）用上面的 `ccs_controller/`；`"1104"` 用 11-04 新版 `ccs_controller_1104/`（也可启动时加 `--ccs-controller 1104`）：差速分配改为先用喷口偏转（±`rudder_limit` 内）出转艏力矩、不够再补油门差，输出 rpm 按 ±2300 换成油门百分比；ADRC 对艏向误差回归求变化率，多一个 `adrc_k_i_heading_add`。按控制器老师 11-05 的意见两个喷口同步偏转（两侧都发它算出的左侧偏角，原样的右侧偏角方向相反、闭环会发散），航行中艏向三个增益乘 `adrc_gain_scale_1104`（0.3，它的分配器低估了喷口偏转的力矩；停船保持艏向时喷口不偏、只靠油门差，不乘）。替身船模上的验证见 `ccs_controller_1104/README.md`，没上真平台 |

增益（16 节下的值）：PI `pi_k_p_speed` 2000 N/(m/s)、`pi_k_i_speed` 150；ADRC `adrc_k_p_heading` 15000 N·m/rad、
`adrc_k_d_heading` 30000、`adrc_k_i_heading` 300。这组增益是在仿冒平台的一阶船模上、舵效 0.4–2 倍、转艏时间常数 0.5–5 s、
6–35 节的大范围偏差下按喷口偏转分配挑的，差速分配下没有重调。不用交付的 `LateralController`（横向力要全回转推进器，
喷水船给不出独立横向力，航线偏差由纯追踪的期望艏向消掉）。

### 5.2 `ladrc`：艏向环换成线性 ADRC

纵向 PI、推力标定和推力分配与 `ccs` 相同，只把艏向环换成 `ladrc.py` 里带扩张状态观测器（ESO）的线性 ADRC：

- 船模取 ψ̈ = −a·ψ̇ + b0·u + f：u 是转艏力矩，b0 = 1/转动惯量（`ladrc_inertia`），a 是转艏阻尼率（与航速成正比，16 节时为
  `ladrc_damping_ref`），f 是偏流、偏风以及船模误差合在一起的“总扰动”。
- 三阶 ESO 按零阶保持的精确离散模型预测、再用最新艏向校正，估出艏向、转艏角速度和 f，三个极点放在观测器带宽
  `ladrc_observer_bandwidth` 上。控制量 b0·u = ωc·(a+ωc)·(期望艏向 − 估计艏向) − 2ωc·估计角速度 − 估计扰动。
- 低于 16 节时控制器带宽 ωc（`ladrc_controller_bandwidth`）按航速比例减小，最低到 `ladrc_bandwidth_min_scale` 倍。
- 力矩打满时冻结朝饱和方向增长的扰动估计（抗饱和）。

长处是抗恒定扰动（偏流、偏风、零位偏差），恒定转艏扰动下直线段几乎不偏；短处是更依赖转艏阻尼和转动惯量的估计，平台船模
转艏比估计慢很多时容易超调。转向时 `/wamv/ccs/status` 里的 `disturbance`（ESO 估计的总扰动，rad/s²）乘以 `ladrc_inertia`
若与 `moment` 同一量级，说明这两个值与平台船模差得多。

### 5.3 `simple`：简化舵令车钟

方位角 = 艏向误差 ÷ (K(U)·τ)，油门 = 速度表前馈 + 航速 PI，两台同令。只作对照。

## 6. 动态避碰

决策里的动态避碰默认打开，局部规划为 `dwa`（算法见 `dynamic-collision-avoidance.md`）。CCS 里的接法：

- **目标**：0141 经 `usv_ladds_targets` 转成目标列表（原点、缺省半径与 `usv_ladds_rx` 相同，由 `start_ccs.bash` 传入）。
  0141 同时画进代价地图；决策规划前把运动目标的圆（半径 + `mask_margin`）抹掉，交给避碰层按预测处理，静止目标仍按障碍绕行。
- **尺度**：通用默认值按小艇、百米量级，CCS 场景按海里、分钟量级整体放大，写在 `navigation_overrides.yaml` 的
  `planner.collision_avoidance` 段：

  | 量 | CCS | 通用默认 | 说明 |
  |---|---|---|---|
  | `safety_distance` | 926 米（0.5 海里） | 20 米 | 两船外接圆之间的要求净距；`--sda-nm` 给出时在线替换 |
  | `hard_distance`、`tracking_margin` | 100、50 米 | 5、5 米 | 碰撞净距；规划另加的跟踪余量（救助艇 1 Hz 控制跟线误差约 10–30 米） |
  | `consider_range`、`target_timeout` | 20 千米、5 秒 | 2.5 千米、2 秒 | 0141 约每秒一包 |
  | `dwa_eval_horizon`、`dwa_step`、`dwa_point_spacing` | 900 秒、5 秒、10 米 | 180 秒、1 秒、2 米 | 评价时域 15 分钟 |
  | `encounter_tcpa`、`dwa_uncertainty_time` | 900、120 秒 | 120、30 秒 | 会遇进入门槛；不确定度传播时长 |
  | `dwa_return_offset`、`dwa_done_distance`、`dwa_settle_hysteresis` | 30、30、100 米 | 3、5、10 米 | 偏离多少才回航线、机动结束判定、换回航线的迟滞 |
  | `dwa_weight_turn`、`dwa_weight_time` | 200 米/弧度、2 | 20、1 | 经济代价里转艏量、耽误时间的折算；时间按 2 倍计是为了优先改向 |
  | `dwa_action_lead` | 60 秒 | -1（不用） | 到国标碰撞危险临界时刻 T(DCRC) 前这么久才出手，之前保向保速走航线 |
  | `dwa_hook_gap`、`dwa_hook_turn_deg` | 90 秒、30° | 0（不查）、30° | 两次反向转弯都不小于该角度、间隔不到该时间的候选排在后面（急转折返） |
  | `sda_length_factors` | 不按船长放大 | 1.0–1.8 | 平台给的安全会遇距离就是要求；附录 B 的局面系数保留 |
  | `dwa_speed_factors` | 只用原航速 | 1.0、0.7、0.5 | `$OSCA` 报不了降速；沿航线降速仍是候选，报改向角 0 |
  | `reachability_enabled` | 关 | 开 | 三自由度校核用的是 WAM-V 船模，与救助艇不符 |
  | `position_sigma`、`speed_sigma`、`prediction_turn_rate_deg` | 10 米、0.2 米/秒、1°/s | 2 米、0.1 米/秒、3°/s | 目标是船，数据为后端转来的真值 |

- **安全会遇距离**：平台每个场景的最小安全会遇距离是**验收线**（实测最近距离要大于它），规划要留余量。握手由其他系统负责时
  适配节点收不到 `@SCINFO`，规划用的值由 `start_ccs.bash --sda-nm` 给（建议验收线 × 1.5，例如验收线 0.5 海里给 0.75），不给时
  沿用 0.5 海里。适配节点把它经锁存话题 `collision_avoidance/safety_distance`（米）下发给决策，决策替换安全会遇距离并按比例
  放大时间、长度尺度。决策状态的避碰摘要带 `safety_distance`，适配节点见到它与下发值一致时提示“决策已按 … 米的安全会遇距离
  规划避碰”。适配节点自己握手（`handshake: true`）时，不给 `--sda-nm` 则每个场景按 `@SCINFO` 预设值 × `safe_distance_factor`
  （1.5）自动下发。
- **本船尺寸**取 `navigation_overrides.yaml` 的 12.2 × 3.5 米（`footprint_length/width`）。换船时要改。

## 7. 参数文件

| 文件 | 内容 |
|---|---|
| `usv_ccs_bridge/config/ccs_bridge.yaml` | 适配节点：平台地址端口、握手与状态来源、等任务、航速、到达半径、前视、避碰上报、控制器与推力分配、增益、终端摘要间隔。每个键的含义与单位见 `bridge_node.py` 的 `PARAMETERS` |
| `usv_ccs_bridge/config/navigation_overrides.yaml` | 救助艇导航参数：最大航速 19.6 米/秒、加减速包络、船体 12.2 × 3.5 米、执行端终点判定半径 20 米、LOS（转艏角速度上限 0.08 rad/s、前视 60 米、参考 20 秒 1 秒一点、回航线最大切入角 25 度）、状态超时 2.5 秒、动态避碰尺度、代价地图（1000 米窗口、1 米一格） |
| `usv_ccs_bridge/config/ladds_overrides.yaml` | 0141 缺威胁半径时的圆半径 30 米、0211 航点到达半径 60 米 |
| `usv_navigation/config/...`、`usv_perception/config/...` | 底稿：WAM-V 船模与执行端参数、共享 LOS 与全局规划参数、WAM-V 代价地图 |

常改的适配节点参数：

- `waypoint_radius`（60 米）：船进入半径就算到达，决策随即改沿"刚到达的航点 → 下一个航点"的连线走，转角限速为
  0.45 × 半径 / 转向时间。半径越小越贴原航线、转角前减速越多。LaDDS 的 0211 航点到达半径在 `ladds_overrides.yaml` 里取同一个值。

航线跟踪：决策始终以两航点之间的原连线为航线（第一段从收到 0211 时的船位起）。转弯甩出、避让复航后船不在连线上时，参考按
视线导引以不超过 `navigation_overrides.yaml` 里 `route_intercept_angle_deg`（25 度）的角度切回连线再沿它走；偏离不到约 28 米
（前视 60 米 × tan 25°）时按前视 60 米收敛。避碰的偏出、回航也以这条连线为准。`route_intercept_angle_deg: 0.0` 恢复 v11 及以前的做法：
每拍从船位直连下一个航点，偏出去后与原航线平行，到下一个航点才汇合。船和连线之间有障碍挡住切回去的路时，这一拍仍从船位直连。
- `wait_for_task`（true）：收到航线任务前不发 `$OSJET`。
- `default_speed_knots`、`max_route_speed_mps`：没有航速时的默认航速与航速上限。
- `console_status_period`：终端状态摘要间隔。

改了包里的 YAML 要重新构建（启动时读安装区里的副本）；只改适配节点参数时也可以复制一份改好后用 `--bridge-params` 指定。

## 8. 握手与状态来源选项

- `handshake: true`：适配节点作为平台的完整用户程序，发 `$READY`、回 `@WTREQ,COLTYP`，等 `@BGNSC` 才开始（对端没有“开始场景”
  这一步时把 `require_scenario_start` 改成 false，收到 `@SCOS` 即开始），按 `@SCOS`、`@SCTS` 在场景开始前回 `$COLTYP`。
  `declare_safe_distance: true` 时还在每个场景开始前用 `$SCCNF` 报安全会遇距离。
- `--state-source platform`（`state_source: platform`）：本船、目标、航线直接取平台的 `@SCOS/@DATA100`、`@SCTS/@DATA200`、
  `@ROUTE`，不起 LaDDS 桥，适配节点自己发 odom、TF、目标栅格和航路请求，并总是自己握手。这种接法**没有**动态避碰的目标列表
  （目标只进代价地图），只用于配仿冒平台的自测。

## 9. 仿冒平台 `fake_ccs_server`

按协议顶替 CCS 平台，用来在没有平台时自测；`--relay-port` 时同时顶替后端和 LaDDS 中继，把本船、目标、航线按 0411、0141、0211
发给导航栈。默认按“握手归其他系统”的分工：连上后航线 0211 立即下发，本船和目标停在初始状态，收到第一条 `$OSJET` 才开始计时；
`--handshake` 走 109 版完整流程（配适配节点 `handshake: true` 或 `--state-source platform`）。

| 选项 | 含义 |
|---|---|
| `--host`、`--port` | 监听地址与端口（默认 127.0.0.1:13145） |
| `--relay-port` | 同时顶替后端和中继的端口 |
| `--minutes`、`--speedup` | 场景时长（仿真分钟）；仿真秒 / 墙钟秒。有运动目标时不要加速：导航栈按墙钟预测目标 |
| `--speed` | 本船初始航速（节，默认 16） |
| `--route` | 航线，地图米 `"x,y;x,y;..."`，首点为起点 |
| `--targets`、`--no-targets` | 目标船 `"编号,东向米,北向米,航向度,航速节[,船长,船宽];..."`；不放目标 |
| `--sda` | 预设安全会遇距离（海里），场景结束时据此判各目标最近距离是否合格 |
| `--origin` | 场景地图原点 `LAT,LON`（默认 30.5,114.4） |
| `--steering`、`--yaw-bias` | 本船转向模型（`jet`：舵效随喷泵推力；`rudder`：舵效只随航速）；恒定转艏扰动（等效舵角，度，右正） |
| `--log` | 本船航迹 CSV（含左右油门） |

它打印收到的 `$OSCA`、`$OSBHV`（场景秒）和场景结束时与各目标的最近距离。本船是一阶 Nomoto 模型，参数按操纵手册粗估，不是平台
的船模：转艏时间常数与航速成反比；两台喷泵各按自己的油门出力（倒车按速度表的倒车段），推力差 × 0.8 m 折成转艏力矩，再按
“当前航速所需推力在 5.5 m 力臂上”换算成等效舵角，与两侧方位角的平均值叠加。

## 10. 已知限制与待核对

- 没有接过真实 CCS 平台和后端；控制器和避碰只在仿冒平台的简化船模上验证过。总推力 20 kN、喷口力臂 5.5 m 是估算（手册没有
  推力和船体系数）。到平台上先看 `/wamv/ccs/status` 的 `moment`、`correction` 和平台回传的实际油门、方位角再调。
- 默认的差速分配假定平台按每台油门分别出力、推力差能转艏、翻斗倒车推力与正车对称（交付推力模型如此）。仿冒平台和简化船模
  的倒车都比正车弱，急转时一台接近满车倒车，合推力反而向前，改向中船会加速。平台若对推力差几乎不响应（方位角恒 0 时船不转），
  改用 `jet_allocation: nozzle`。
- 握手归其他系统后：`$COLTYP` 什么时候发、报哪些目标（现在是决策判出新会遇时报当前会遇目标）、目标编号是否就是 0141 的
  `batch`，`$OSJET` 的回执格式（按 `@OSJET,<成功>,<错误码>` 假定），都要和平台方核对。平台不给速度表时，油门与航速的换算按
  `fallback_max_knots`（100% = 38 节）线性兜底，稳态航速靠航速 PI 补。
- `$OSBHV`/`$OSCA` 的顺序和时机（先 `$OSCA` 再 `$OSBHV,CA`，机动开始当拍发；复航时机按直线距离 ÷ 航速估计，实际回归往往更晚）
  是按协议字段含义定的，协议原文没写顺序。降速避让报不了航速，只报改向角 0。
- 动态避碰在航线转向点附近：避让机动必须在下一个航点之前回到航线，离转向点太近时改向放不下，只能沿航线降速。测会遇场景时
  把航线画成一条够长的直线、中间不放航点。
- 后端实际发的 0411、0141、0211 的频率（0411 间隔要小于 `state_timeout` 2.5 秒）、0141 有没有威胁半径或船长船宽、航速字段
  单位，都要联调时核对。
- 安全会遇距离以外的避碰参数在决策启动时读入，运行中改不了。
