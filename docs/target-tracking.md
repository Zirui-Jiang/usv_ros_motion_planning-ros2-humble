# 目标跟踪（0221，taskType 32）

本船跟着目标列表里的一个目标走，保持在它周围指定的距离和方位上（下文叫“阵位”），直到跟踪时长用完、被 0235 终止、
0332 停船或换成新任务。对应算法协议里的“目标类任务 0221”和“目标跟踪路径反馈 0238”。

方位有两种参照（2026-11-24 加了绝对跟踪）：

- **相对跟踪**（默认）：方位相对目标船头，目标正前方为 0°、顺时针。目标转向时阵位绕着目标转过去。
- **绝对跟踪**（0221 的 `directType` 为 1，服务的 `offset_frame` 为 `FRAME_NORTH`）：方位是真方位，正北为 0°、顺时针。
  阵位总在目标的同一个真方位上，目标怎么转向都不绕着它转，例如 50 米、180° 一直在目标正南 50 米。

- 仿真里目标来自 `sim_env/target_vessels`（真值），联调时来自 0141。
- 入口有两个：决策服务 `navigation/track_target`（`TrackTarget.srv`），和 LaDDS 主题 `0221`（航路适配节点转成服务调用）。
- 被跟踪的目标不交给动态避碰；别的目标照常避让。

## 1. 行为

相对跟踪的阵位是目标船体系里的一个固定点：`maintainDistance` 米、`relativeDirect` 度（目标正前方为 0°，顺时针）。
例如 50 米、180° 是正后方 50 米，90° 是右舷正横。绝对跟踪的阵位是“目标位置 + 真方位偏移”：50 米、90° 一直在目标正东 50 米。

| 目标的状态 | 本船怎么走 |
|---|---|
| 在走（航速 ≥ 0.3 米/秒） | 阵位随目标移动。本船沿“过阵位、平行于目标航向”的直线走，航速 = 目标航速 + 阵位在前方的距离 ÷ 8 秒：落后就加速，超前就减速（最低 0.5 米/秒，不掉头）。离得远时先按航速上限直奔拦截点。两种跟踪都一样 |
| 静止 | 阵位是定点，按普通终点开过去停下，然后零推力等着（状态里阶段为 `HOLDING`）。漂出 5 米或目标起步，再跟上去；连续在位满 30 秒（`track_finish_hold_time`）任务正常结束 |
| 转向 | 相对跟踪：阵位绕目标转过去，目标航向按 3 秒时间常数平滑，阵位不会因航向抖动而跳。绝对跟踪：阵位不动方位，只有本船沿的那条直线跟着目标航向转 |
| 超过 10 秒没出现在目标列表里 | 任务以 `TARGET_LOST` 结束，航控零推力 |

“目标船头方向”的取法：目标在走时用它的对地航向；静止时用它报的艏向（0141 的 `heading`，-1 为未知）；
没报就沿用它最后一次在走时的航向；一直不知道按正北。绝对跟踪的阵位用不到船头方向（静止目标没报艏向也不影响阵位）。

绝对跟踪的阵位可能落在目标船头前面（例如阵位在目标正北、目标向北开），这时本船在目标前方开路、航速跟着目标调；
目标比本船的航速上限还快时会追上本船，这一点与相对跟踪把阵位放在正前方时相同。

其他约定：

- **跟踪时长**（`trackTime`）从决策受理任务时算起，用完任务正常结束（决策状态 `GOAL_REACHED`，航控零推力，不刹车）。0 为不限时。
- **最小跟踪距离**：两船外接圆半径之和再加 `navigation.track_clearance`（5 米）。更近的请求拒绝，原因里写明算出的下限。
  目标没报船长船宽时，它的半径按不超过 10 米算（报文里的半径可能是威胁半径）。
- **航速上限**：0221 不带航速，用 `navigation.track_max_speed`；它为 0（默认）时用船模的最高航速 `velocity_max`。
  目标比本船的上限还快时本船追不上，按上限跟在后面。
- **地图**：目标在走时，规划用的代价地图里抹掉它此刻占的格子（阵位航线可能穿过它现在的位置）；静止的目标留在地图里当障碍。
  别的静态障碍照常绕；阵位落在障碍里时规划报无路，船停下等，阵位出来后继续。
- **离目标太近**（小于两船半径之和加 2.5 米）时航速降到最低，让目标先走开。

## 2. 仿真里试

```bash
# 终端 1：仿真（ocean 世界，本船在 (23, -10)、艏向 0）
ros2 launch sim_env main.launch.py world:=ocean robot_type:=otter robot_x:=23.0 robot_y:=-10.0 robot_yaw:=0.0
# 终端 2：目标船 b7：先停 30 秒，再以 1.5 米/秒向东走 200 米，左转 45 度走 141 米后停下。
# autostart_speed:=0.0 让目标一开始就发布（本船不动时也要能找到目标），detection_range:=0.0 不按距离过滤
ros2 launch sim_env target_vessels.launch.py robot_namespace:=otter autostart_speed:=0.0 detection_range:=0.0 \
  scenario:=$(ros2 pkg prefix --share sim_env)/config/targets/track_follow.yaml
# 终端 3：跟在目标正后方 30 米，不限时
ros2 service call /otter/navigation/track_target usv_navigation_interfaces/srv/TrackTarget \
  '{request_id: track-1, target_id: b7, offset_forward: -30.0, offset_left: 0.0, duration_s: 0.0, max_speed_mps: 0.0}'
# 或者绝对跟踪：一直在目标正南 30 米（offset_frame 1 = FRAME_NORTH，offset_forward 为向北、offset_left 为向西）
ros2 service call /otter/navigation/track_target usv_navigation_interfaces/srv/TrackTarget \
  '{request_id: track-2, target_id: b7, offset_frame: 1, offset_forward: -30.0, offset_left: 0.0, duration_s: 0.0, max_speed_mps: 0.0}'
# 看状态里的跟踪摘要；结束跟踪
ros2 topic echo /otter/navigation_status --field data | grep -o '"track".*"costmap_profile"'
ros2 service call /otter/cancel_navigation std_srvs/srv/Trigger '{}'
```

- `offset_forward`、`offset_left` 是阵位偏移（米）：相对跟踪（`offset_frame` 0，默认）在目标船体系里量，前、左为正；
  绝对跟踪（`offset_frame` 1）在以正北为船头的坐标系里量，北、西为正。两种都是距离 D、方位 θ 换算为
  `forward = D·cos θ`、`left = -D·sin θ`，只是 θ 的 0° 一个是目标船头、一个是正北。
- `request_id` 每次任务换一个；同一个 `request_id` 重发是幂等的。
- WAM-V 把命令里的 `otter` 换成 `wamv`、`robot_type:=wamv`。
- RViz 里目标是 `target_vessels` 标记；阵位发在 `/<命名空间>/track_station`（`PoseStamped`，箭头指目标船头方向），
  随包的 RViz 配置里没有这一项，要看就在 RViz 里按话题添加。`global_path` 是“船位 → 引导点 → 远端点”。

状态 JSON（`navigation_status`）里跟踪任务对外一直报 `state: TRACKING`，`track` 字段给出：
`phase`（`FOLLOW` / `HOLDING`）、`offset_frame`（`target` 相对跟踪 / `north` 绝对跟踪）、`station`（阵位）、`target`、`target_speed`、`speed`（给本船的航速）、
`error`（阵位沿目标航向在船前方多少米，负为船超前）、`cross`（船离阵位航线的横向距离，左正）、
`distance`（船到阵位）、`separation`（船到目标）。

## 3. LaDDS 联调：0221

```json
{"head": {"sendPlatform": 1000, "recvPlatform": 1001},
 "content": {"taskType": 32, "batch": 7, "targetFrom": 1, "maintainDistance": 50, "relativeDirect": 180,
             "trackTime": 600, "areasCount": 0, "areas": []}}
```

样例文件：[`examples/ladds-0221-track.json`](examples/ladds-0221-track.json)（相对跟踪，目标正后方 50 米）、
[`examples/ladds-0221-track-absolute.json`](examples/ladds-0221-track-absolute.json)（绝对跟踪，目标正北 50 米）。

| 字段 | 处理 |
|---|---|
| `taskType` | 必须 32 |
| `batch` | 必填，0141 里的目标批号。决策目标列表里的编号是 `b<批号>` |
| `targetFrom` | 0 集群态势、1 本艇态势，没带按 1。本系统只有本艇的 0141，两种都到 0141 里找；0 时告警 |
| `maintainDistance` | 必填，米，大于 0 |
| `relativeDirect` | 必填，度，0～360，顺时针；相对跟踪以目标正前方为 0，绝对跟踪以正北为 0 |
| `directType` | 协议之外加的字段（2026-11-24 用户定）：0 或不带为相对跟踪，1 为绝对跟踪，别的值整包拒收。带了就在 0236 里原样带回 |
| `trackTime` | 秒，0 或没带为不限时 |
| `protectTargetId`、`protectTargetFrom`、`berthDirection` | 不执行；带了非零值告警 |
| `areas` | `funcId` 4 的禁航区照 0211、0212 的做法画进障碍栅格；其余区域告警 |
| `taskId` | 带了就在这次任务的 0001、0234、0236、0238 里原样带回 |

本系统发出的报文：

| 报文 | 什么时候发 | 内容 |
|---|---|---|
| 0001 | 每条 0221 一次 | 决策受理回 1；报文无效、决策拒绝（目标不在 0141 里、距离太近）、被顶替回 0 |
| 0236 | 受理时一次；收到 0235 时再一次；任务结束时一次（`taskState` 2） | 目标跟踪形式：`batch`、`maintainDistance`、`relativeDirect`（0221 带了 `directType` 时连它）原样回，`taskType` 32（与 0234 同一套编码，协议 0236 表里写的是 5） |
| 0234 | 受理时、每秒、结束时 | `taskType` 32，`taskPointIndex` 0；目标丢失时结束的那包 `taskState` 3，`errorInfo` 为“跟踪目标丢失：”加决策的说明 |
| 0238 | 执行中每秒；结束时发一包 `count` 0 清显示 | `points` 为决策当前的局部路径（最多 5 个点），`elapsedTime` 为近期规划耗时的中位数（毫秒） |
| 0052、0053、0237 | 不发 | 协议没给目标跟踪定义完成码和航点 |

与别的任务的关系和 0211 一样：0221、0211、0212、0331 进同一条执行队列，后到的替换正在执行的；0235 终止、0332 刹停都管用。

接线（都已写进配置，**Windows 中继要重开**才会登记新主题）：

- `start_ladds_route_relay.ps1`：接收加 `0221`（`-TrackReceiveTopic`），发送加 `0238`。
- `route.yaml`：`usv_ladds_rx.track_receive_topic: "0221"`，`extra_send_topics` 加 `0238`；
  `usv_ladds_route.track_target_prefix: "b"`；新增一节 `usv_ladds_targets`。
- `route.launch.py` 现在多起一个节点 `usv_ladds_targets`，把 `/ladds/targets`（0141）换成决策用的目标列表，
  发到 **`perception/track_targets`**。这一路只供跟踪按批号找目标，上面的目标不参与动态避碰，0141 仍旧只是代价地图里的障碍。
  想让 0141 目标也参与动态避碰，把 `route.yaml` 里 `usv_ladds_targets.output_topic` 改成 `/otter/perception/targets`
  （见[动态避碰](dynamic-collision-avoidance.md)第 7 节）。

**仿真目标上行成 0141**（联调时让前端看到目标）：`route.launch.py` 还起一个 `usv_ladds_target_report`，每秒把
`perception/targets`（仿真目标船真值）编成一包 0141 交给发布节点发出，批号取目标编号里的数字（`b7` → 7），`source` 填 8（虚拟目标）。
没有目标列表时不发。联调步骤：

```bash
bash scripts/start_ladds_wamv.bash                 # 终端 1：WAM-V 仿真 + 桥（Windows 中继先重开）
bash scripts/start_ladds_track_target.bash         # 终端 2：放一条 Otter 外形的目标船 b7，前端应在 0141 里看到批号 7
# 前端下发 0221：batch 7、maintainDistance、relativeDirect、trackTime
```

0141 的字段用法与动态避碰相同：`absSpeed` 按节、`absCourse` 按正北顺时针度；报文航速为 0 时按同一批号前后两帧的位置差估速度。
**目标的航速航向报得不准，阵位就跟着不准**——联调时先看 `navigation_status` 里 `track.target_speed`、`track.direction` 对不对。

## 4. 参数

写在共享算法 YAML 的 `navigation` 段（默认值在 `configuration.py` 的 `DEFAULTS`），改后要重建 `usv_navigation` 并重启决策、航控。

| 参数 | 默认 | 含义 |
|---|---|---|
| `navigation.track_time_constant` | 8.0 | 航速调节的时间常数，秒。小了跟得紧、航速变化急，大了跟得松 |
| `navigation.track_min_speed` | 0.5 | 跟踪时的最低航速，米/秒 |
| `navigation.track_max_speed` | 0.0 | 航速上限，米/秒；0 为船模的 `velocity_max` |
| `navigation.track_lead_time`、`track_lead_min` | 6.0、15.0 | 引导点在船前方的距离：不小于 `lead_min` 米，也不小于 `lead_time` 秒的航程 |
| `navigation.track_hold_radius` | 5.0 | 目标静止时，船离阵位这么多米以内算在位；须大于航控的到点距离容差 |
| `navigation.track_lost_timeout` | 10.0 | 目标这么多秒没出现，任务以 `TARGET_LOST` 结束 |
| `navigation.track_clearance` | 5.0 | 最小跟踪距离里除两船半径外的余量，米 |
| `navigation.track_direction_time` | 3.0 | 目标航向的平滑时间常数，秒 |
| `navigation.track_finish_hold_time` | 30.0 | 结束条件：目标停着、本船在阵位上连续满这么多秒，任务正常结束（发结束的 0234、0236）；0 为不因此结束 |

## 5. 代码位置

| 文件 | 内容 |
|---|---|
| `usv_navigation_interfaces/srv/TrackTarget.srv` | 服务定义（`offset_frame`：`FRAME_TARGET` 相对跟踪、`FRAME_NORTH` 绝对跟踪） |
| `usv_navigation_interfaces/msg/TrackedTarget.msg` | 加了 `heading`、`heading_known` |
| `usv_decision/usv_decision/tracking.py` | 阵位、航点、航速的计算（与 ROS 无关） |
| `usv_decision/usv_decision/decision.py` | `_track_target`、`_update_track`、`_track_arrived`、`_track_masked` |
| `usv_ladds_bridge/usv_ladds_bridge/track_task.py` | 0221 解析 |
| `usv_ladds_bridge/usv_ladds_bridge/route_node.py` | `_receive_track`、`_track_request`、0236/0238 |
| `usv_ladds_bridge/usv_ladds_bridge/task_feedback.py` | `make_track_feedback`、`make_track_path` |
| `sim_env/config/targets/track_follow.yaml` | 仿真场景 |

实现方式：跟踪任务在决策里复用航路规划。目标在走时每拍给规划两个航点（引导点、远端点），不进终段，航控不会到点结束；
航点每拍随目标更新，不提升规划版本（否则在途的规划结果永远过期）。目标静止时只给阵位一个点，航控到点后决策换一个内部任务号、
发非活动参考（零推力）；要再跟时再换一个内部任务号。对外的请求号、任务号全程不变。航控没有改动。

## 6. 验证（2026-11-13，无界面 Gazebo，ocean 世界）

单元测试：`test_tracking.py`（几何与调速）、`test_track_decision_ros.py`（决策节点）、`test_track_task.py`（0221 解析、报文、配置）、
`test_single_leg_retry.py` 里的 0221 用例（航路适配节点）。

| 场景 | 结果 |
|---|---|
| Otter，`track_follow.yaml`，阵位在目标正后方 30 米。目标停 30 秒 → 1.5 米/秒直行 200 米 → 左转 45° 走 141 米 → 停 | 目标静止时 30 秒内开到阵位附近；直行段船到阵位的误差小于 0.3 米；目标 45° 急转时阵位瞬间甩出约 22 米，约 40 秒后误差回到 0.3 米以内；目标停下后船停在阵位前 3.3 米处转入 `HOLDING`。全程离目标最近 25.0 米 |
| WAM-V，0221 整条链路（航路适配节点 + `usv_ladds_targets`，目标只来自 0141，不经 LaDDS 传输层）：距离 40 米、方位 135°、`trackTime` 200。目标停 20 秒 → 2.5 米/秒直行 → 左转 40° | 受理后发 0001（1）、0236、0234，之后每秒 0234、0238；直行段误差约 0.01 米；200 秒到点后发结束的 0234、0236 和空的 0238，没有 0052；全程离目标最近 40.0 米 |

没有验证的：经真实 LaDDS（Windows 中继、前端）收发 0221/0238；前端 0141 的航速航向是否可用；目标比本船快、阵位落在障碍里、
跟踪中同时避让别的船；WAM-V 高速（5 节以上）目标。驱动脚本和原始记录在 `E:\usv_colav_proto\target_tracking\`。

### 绝对跟踪（2026-11-24，无界面 Gazebo，ocean 世界）

单元测试：`test_tracking.py` 的绝对阵位用例、`test_track_decision_ros.py` 的 `FRAME_NORTH` 用例、`test_track_task.py` 的 `directType` 用例、
`test_single_leg_retry.py` 的 0221 绝对跟踪用例。

| 场景 | 结果 |
|---|---|
| WAM-V，服务直接下发，阵位真方位 180°、40 米（目标正南）。目标停 30 秒 → 1.5 米/秒向东 200 米 → 左转 90° 向北 150 米 → 停 | 向东段船始终在目标正南 40.0 米（右舷正横，不在船尾），误差均值 0.04 米、最大 0.18 米；目标 90° 转向时阵位不动，误差只来自本船转弯，约 23 秒超过 1 米、最大 9.7 米；转北后（此时阵位在目标正后方）误差均值 0.08 米、最大 0.37 米；目标停下后转入 `HOLDING`，在位 30 秒任务正常结束。全程离目标最近 36.8 米 |
| WAM-V，0221 整条链路（航路适配节点 + `usv_ladds_targets`，目标只来自 0141，不经 LaDDS 传输层）：`directType` 1、距离 40 米、方位 180°、`trackTime` 200。目标停 20 秒 → 2.5 米/秒向东 → 左转 40° | 受理后发 0001（1）、0236（带 `directType` 1）、0234，之后每秒 0234、0238；向东段船在目标正南 40.0 米，误差均值 0.01 米、最大 0.06 米；目标转向时误差最大 7.0 米；200 秒到点后发结束的 0234、0236 和空的 0238，没有 0052；全程离目标最近 40.0 米 |

驱动脚本和原始记录在 `E:\usv_colav_proto\protocol_1123\`（`run_abs_sim.sh`、`runs/`）。
