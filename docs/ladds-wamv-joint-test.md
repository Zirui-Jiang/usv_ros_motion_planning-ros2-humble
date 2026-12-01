# WAM-V LaDDS 联调：多航点航路 + 矢量平移靠离泊

本文是用 WAM-V 和上位机联调的操作手册：怎么启动、要交给上位机哪些参数、按什么顺序下发任务、每一步现场看什么。靠离泊本身的逻辑见 [WAM-V 矢量平移靠离泊](wamv-berthing.md)，Otter 的航路联调见 [LaDDS 0211 多航点快速联调](ladds-multi-waypoint-quickstart.md)。

## 链路

```text
上位机 ──LaDDS（DDS 域 1）── Windows 中继 start_ladds_route_relay.ps1
                                   │ TCP 17880
WSL：LaDDS 桥 usv_ladds_rx/tx + 航路适配器 usv_ladds_route ──ROS 域 42── 感知 / 决策 / 航控 + Gazebo WAM-V
```

- 上位机发 `0211`（航路）、`0212`（靠离泊）、`0331`（刹停），收 `0052`（完成）、`0051`（模块心跳）、`0053`（航点进度）、`0411`（本船船位）、`0054`（推力）。
- 仿真里的船位经 0411 发给上位机，导航用的船位也是从 0411 解回来的，和实船联调的数据流一致。

## 1. 构建（只在代码有改动或换电脑时）

本机仓库的安装区已经是最新的。换电脑或拉了新代码后，在 WSL 仓库根目录执行：

```bash
bash scripts/build_ladds_route.bash
bash scripts/build_ladds_route.bash --packages sim_env usv_perception
```

第一条是航路联调默认的 10 个包；WAM-V 还要第二条（船模推力、泊位世界、靠泊用的细代价地图都在这两个包里）。全新的电脑按 [编译手册](build-guide.md) 全量构建。

## 2. 启动

**Windows PowerShell**（仓库根目录），和 Otter 联调相同：

```powershell
.\scripts\start_ladds_route_relay.ps1
```

记下它显示的 WSL 虚拟网卡地址（下面的 `<中继地址>`）。多网卡、上位机在另一台电脑时的 `-BindIp` 等参数见 [LaDDS 0211 多航点快速联调](ladds-multi-waypoint-quickstart.md) 第 2 节。

**WSL**，新开一个终端（不要先 `source` 任何安装区）：

```bash
cd /mnt/e/usv_ros_motion_planning-ros2-humble
bash scripts/start_ladds_wamv.bash --relay-host <中继地址> --headless false
```

- 同一终端启动仿真和桥，`Ctrl+C` 一起停；再按一次强制停止。
- `--headless false` 打开 Gazebo 和 RViz；不要界面时省略。
- 也可以两个终端分别启动，效果相同：

  ```bash
  bash scripts/start_ladds_route_sim.bash --robot wamv --headless false
  bash scripts/start_ladds_route.bash --robot wamv --relay-host <中继地址>
  ```

- **风浪**（2026-11-23 起，为测随漂值守）：`start_ladds_wamv.bash` 默认带 12 米/秒北风（阵风约 ±2.4 米/秒）和波浪增益 0.3（`ocean` 世界本身无风、增益 0.1）。只改启动时生成的世界副本，`ocean.world` 本身和其他入口不变；两终端分别启动时风浪要在 `start_ladds_route_sim.bash` 上自己加。
  - 选项：`--wind 风速[,来向[,阵风]]`（米/秒；来向是风从哪吹来，真北顺时针度，0 为北风；阵风缺省为风速的 20%），`--waves 增益[,周期秒]`。恢复平静海面：`--wind 0 --waves 0.1`。
  - 仿真里船随漂只靠风：波浪插件只算浮力，让船升沉、纵摇（增益 0.3 时纵摇约 −3°～+2°），不给水平力。
  - 无推力时 WAM-V 横风漂约 0.46 米/秒（2026-11-23 无界面仿真实测），顶风或顺风估计约 0.3 米/秒；随漂值守半径 20 米时约 45～70 秒漂出一次。风大小按需改 `--wind`，漂速大致与风速平方成正比。
  - 原来世界文件里风作用的 link 名写成 `wamv/base_link`，实际是 `base_link`，风从来没作用到船上；世界副本里已改正，并给 Otter 也加了风。
- 两个脚本的 `--robot` 必须一致。默认是 `otter`，不加参数就是原来的 Otter 联调。
- **出生船位**取 `src/user_config/user_config.yaml` 的 `robot1_x_pos`、`robot1_y_pos`（地图坐标，米）和 `robot1_yaw`（弧度，正东为 0）。现在填的是联调初始泊位：船就在泊位中心，纬度 30.522828、经度 114.425263（2026-11-23 起；11-10 至 11-23 为 38.830842 / 118.079308，更早为 39.941483710845375 / 116.33994070434356），地图 (487.998, -400.415)；船头朝北（`robot1_yaw` 1.5707963），左舷靠西侧码头。现场若船头朝南，改成 -1.5707963。这个文件启动时直接从源码读，改完不用重新构建，重启仿真即可。
- RViz 的视角中心跟着出生点走：出生点不是默认的 (23, -10) 时，启动时生成一份临时 RViz 配置，把视角中心挪到出生点，打开就能看到船。
- 离泊时船保持当前艏向横移到离泊点，再原地转到 `berthHeading`；报文不给 `berthCenter` 时以船的当前位置为泊位（见第 3 节）。临时换位置可以不改文件，加 `--start-pose 纬度,经度,艏向`（艏向真北顺时针度），脚本按桥的坐标原点换成地图坐标，启动时打印 `start pose: ... -> map (x, y)`。
- 出生点不在仿真的码头旁时，离泊、靠泊就在开阔水面上做（船体横移照常，只是旁边没有岸壁）。

**观察终端**（WSL，可开多个）：

```bash
source /opt/ros/humble/setup.bash
source /home/usv/.local/share/usv_ros_motion_planning/base/install/setup.bash   # 没有这个基线的电脑跳过
source /mnt/e/usv_ros_motion_planning-ros2-humble/install/setup.bash
export ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=1
ros2 topic echo /ladds/task_status        # 桥对每个任务的受理、执行、完成、拒收
ros2 topic echo /wamv/navigation_status   # 决策状态：NAVIGATING / WAITING_BERTH_MAP / TRANSLATING / GOAL_REACHED
ros2 topic echo /ladds/tx                 # 发给上位机的 0052 原文
```

`ROS_DOMAIN_ID`、`ROS_LOCALHOST_ONLY` 要和启动终端里的一样：启动终端事先设成 `ROS_LOCALHOST_ONLY=0` 时，脚本照用 0，观察终端也要设 0，否则什么都看不到。

启动正常的标志：

- 桥的日志有 `LaDDS bridge started (rx; TCP relay ...)` 和 `LaDDS bridge for wamv: ...route_wamv.yaml`。
- 上位机收到三条 `0051`（`decision`、`control`、`perception`），`state` 都是 1。
- 上位机收到 `0411`，船位在下面"船的出生点"处。

## 3. 交给上位机的参数

### 通用

| 项 | 值 |
| --- | --- |
| DDS 域 | 1 |
| 坐标原点（仿真地图 (0, 0)） | 纬度 30.5264399537，经度 114.4201784429（2026-11-23 起，由出生点反推；11-10 至 11-23 为 38.8344490782 / 118.0736879939，更早为 39.9450901 / 116.3342309） |
| 船的出生点（泊位中心） | 纬度 30.522828，经度 114.425263（地图 (487.998, -400.415)），船头朝北；见 `user_config.yaml` |
| 离泊点（前端界面的起点） | 纬度 30.52282801，经度 114.42545922（地图 (506.830, -400.413)），在泊位中心正东 18.8 米 |
| 航速单位 | 节；**最高 20 节**，超过 20 节的任务直接被拒收 |
| 艏向单位 | 度，真北顺时针（90 = 正东） |
| 报文格式 | JSON，外层 `head` + `content`，经纬度和速度都用工程量（度、节），不是协议表里的整数编码 |

上位机看到的船位来自 0411，与上面的原点一致，上位机在自己的海图上按这些经纬度规划即可。

### 0211 航路

| 字段 | 填法 |
| --- | --- |
| `travelId` | 必填，整数，0052 原样带回 |
| `taskType` | 16（航渡）；17（航渡-避碰关闭）在这个分支按 16 走；20（时间航渡）按各点的 `time` 走；80 走完后值守 |
| `count` / `points` | 航点数和航点；每点 `type` 1，`latitude`、`longitude`、`speed`（节）；80 的最后一个点是值守中心，`type` 可填 9 |
| `points[].time` | 只对 20：到达该点的耗时，相对受理任务时刻的秒数，沿航线递增；0 或 4294967295 表示这个点不限时，至少一个点要有效。20 不看 `speed`（填 0），其余任务不看 `time`（填 0） |
| `guardingType` | 只对 80：不填为定点值守（到点保持位置）；1 绕圆值守（以最后一个点为圆心绕圈）；2 随漂值守（到点后零推力随漂，漂出半径再开回来） |
| `guardingRadius` | 只对 80 的绕圆、随漂：半径，米；不填用 20 米，小于 10 米按 10 米 |
| `guardingHeading` | 只对定点值守：到点后的艏向，真北顺时针度，361 不限制；绕圆、随漂不看 |
| `areasCount` / `areas` | 0 / `[]`（区域不使用） |

完成回 0052：`{"travelId": …, "taskFinish": 1}`；80 在进入值守时回 `{"travelId": …, "taskType": 80, "taskFinish": 2}`，之后一直值守到下一个任务或 0332。中途每到一个航点回一条 0053。

### 0212 靠离泊

仿真里只有一个泊位，在 `ocean` 世界：靠船面朝南，WAM-V 左舷靠。

| 字段 | 靠泊 | 离泊 |
| --- | --- | --- |
| `travelId` | **必填**（协议原文的 0212 没有这个字段，不带会被拒收） | 同左 |
| `taskType` | 65（2026-11-12 前端定，与协议文档 1110、1111 写的相反；旧编码 2 仍照收） | 64（旧编码 1 仍照收） |
| `outBerthLat` / `outBerthLon` | 泊前点：30.5263948506 / 114.4208557168（地图 (65, -5)） | 离泊点，同左 |
| `berthCenterLat` / `berthCenterLon` | 靠好时的**船心**：30.5265143692 / 114.4208557176（地图 (65, 8.25)） | 船现在靠着的位置，同左 |
| `berthHeading` | **必填**，靠好时的艏向（协议原文"靠泊艏向"）：90 | 可不填；到离泊点后要转到的艏向，不填就不转 |
| `berthSpeed` | 开到泊前点的航速，节，≤ 20 | 不使用 |
| `berthDir` | 0（左侧靠） | 0 |
| `berthType` / `berthWidth` / `berthLength` | 2 / 6.5 / 8.0（目前不使用，桥会告警） | 同左 |
| `areasCount` / `areas` | 0 / `[]` | 同左 |

完成回 0052：靠泊 `{"travelId": …, "taskType": 65, "taskFinish": 4}`，离泊 `{"travelId": …, "taskType": 64, "taskFinish": 3}`；抵泊（`taskType` 63）只开到 `outBerth`，回 `taskFinish: 1`；任务报文带 `taskId` 时各条反馈都原样带回；`taskType` 原样带回收到的值（发旧编码就回旧编码）。完成码 3 离泊、4 靠泊已写进协议的 0052。

约束：

- `berthCenter` 是**船靠好后的船心**，不是泊位的几何中心。上位机若按泊位中心理解，要先对齐，否则可能填到岸壁上（那样任务会在泊前点以 `BERTH_FAILED` 结束，船不会撞岸，但上位机收不到任何回报）。
- 泊前点和泊位相距 0.5～60 米（`translation_controller.max_path_length`）；航控还要算上船停在泊前点外的那一小段，泊前点不要贴着上限给。
- 离泊给了 `berthCenter` 时，要求船在它 60 米以内（2026-11-12 由 1 米放宽），平移从船的当前位置出发；离得更远时发离泊会被拒收。
- 横移速度固定（巡航 0.5 米/秒，最后 1 米 0.1 米/秒），不受 `berthSpeed` 影响。

**现场的离泊报文**（船一开始就在泊位中心，从泊位中心直接到离泊点）：

```json
{"travelId": …, "taskType": 64, "berthCenterLat": 30.522828, "berthCenterLon": 114.425263,
 "berthHeading": 90, "outBerthLat": 30.52282801, "outBerthLon": 114.42545922, "berthSpeed": 16, ...}
```

- 船在泊位中心 60 米内即受理。离泊分两段：先**保持船收到报文时的当前艏向**，从泊位中心平移到离泊点（巡航 0.5 米/秒、最后 1 米 0.1 米/秒）；到点后**原地转到 `berthHeading`**，停稳后回 `{"travelId": …, "taskType": 64, "taskFinish": 3}`。按现在的出生点（船头朝北），先向右舷横移 18.8 米到正东的离泊点，再右转 90 度到船头朝东。船头朝南时是向左舷移、再左转，桥不用改。
- 转艏时 `/wamv/navigation_status` 的 `berth.phase` 是 `TURN`，`reason` 依次是 `ALIGN`（定住位置转艏）、`MOVE`、`SETTLE`。
- `berthHeading` 可以不填（null 或不带这个字段），这时到离泊点就结束，不转艏；`berthHeading` 与船的艏向相差在 2 度以内时也不转。
- 协议原文 `berthHeading` 是"靠泊艏向"，即船靠好时船头朝向；离泊时它现在当"离泊后的艏向"用，这是联调约定，要和上位机说清楚。**靠泊必须按协议填**，否则船会按错的艏向进泊位。
- 不填 `berthHeading` 时桥要用船位取当前艏向，2 秒内没收到船位就不平移，改成以 `berthSpeed` 开到离泊点的单点航路，`/ladds/task_status` 里带"离泊不平移"的告警。

`berthCenterLat`、`berthCenterLon` 为 null 的离泊（只给离泊点）也能执行：

- 桥以**船收到报文时的位置**为泊位，保持当前艏向平移到 `outBerth`，再按 `berthHeading` 转艏（不填不转）。
- 离泊点离船不在 0.5～30 米内（或桥 2 秒内没收到船位）时不平移，改成以 `berthSpeed` 开到离泊点的单点航路，同样回 `taskFinish: 3`；`/ladds/task_status` 里带"离泊不平移"的告警和原因。
- 靠泊（`taskType` 65，旧编码 2/4）不给 `berthCenter` 时按单点航路开到 `outBerth`。

## 4. 推荐的联调顺序

仓库里有四个现成报文，航速都是 20 节，可以直接给上位机照着发（`head.time` 等字段上位机按自己的填）：

| 顺序 | 文件 | 内容 | 期望的 0052 |
| --- | --- | --- | --- |
| 1 | [ladds-wamv-1-route-out.json](examples/ladds-wamv-1-route-out.json) | 0211，3 个航点，从出生点向西开到约 400 米外 | `travelId` 301，`taskFinish` 1 |
| 2 | [ladds-wamv-2-berth.json](examples/ladds-wamv-2-berth.json) | 0212 靠泊，从 400 米外 20 节开回泊前点，横移进泊位 | 302，`taskType` 65，`taskFinish` 4 |
| 3 | [ladds-wamv-3-unberth.json](examples/ladds-wamv-3-unberth.json) | 0212 离泊，横移回泊前点 | 303，`taskType` 64，`taskFinish` 3 |
| 4 | [ladds-wamv-4-route-away.json](examples/ladds-wamv-4-route-away.json) | 0211，3 个航点，离开泊位区 | 304，`taskFinish` 1 |

每一步等上一步的 0052 回来再发。航点坐标（地图坐标，米）：航路 1 是 (-100, -10) → (-250, -80) → (-400, -10)；航路 4 是 (0, -40) → (-200, -40) → (-350, 40)；泊前点 (65, -5)，靠好船心 (65, 8.25)。

## 5. 现场怎么判断

| 阶段 | `/wamv/navigation_status` 的 `state` / `reason` | 上位机收到 |
| --- | --- | --- |
| 航路执行 | `NAVIGATING` | 每过一个航点一条 0053 |
| 靠泊航渡 | `NAVIGATING`，`berth.phase` 为 `APPROACH`；离泊前点 40 米内代价地图切到 0.1 米 | — |
| 准备 | `WAITING_BERTH_MAP`（通常一闪而过） | — |
| 横移 | `TRANSLATING` / `ALIGN` → `MOVE` → `SETTLE` | — |
| 完成 | `GOAL_REACHED` | 0052 |

出问题时：

- **没有任何反应**：看 `/ladds/task_status`。`INVALID_TASK` 后面是拒收原因（缺 `travelId`、航速超 20 节、字段不全等），这类拒收**不会**回给上位机。
- **`BERTH_FAILED`**：`/wamv/navigation_status` 的 `reason` 写着原因，最常见的是平移路线压到障碍（泊位坐标填错）。桥在 `/ladds/task_status` 记 `ABORTED`，**不会**发 0052，上位机要人工判断后重发。
- **`TRANSLATE_BRAKING` / `TRANSLATE_BLOCKED` / `CURRENT_FOOTPRINT_BLOCKED`**：安全筛查拦下，船停着等，要上位机发 0331 或人工取消后重发。
- 靠泊中途失败、船停在泊位槽里：发一次离泊（`berthCenter` 填船当前位置或留 null）把船移出来。

## 6. 已知限制

- **0411 没有横向速度。** 桥从 0411 解出的船速全部当成纵向速度，横向速度恒为 0。横移时航控以为船在前后走，纵向环会去纠正。靠泊仍能完成，但终点误差比直接用仿真真值大（本机：0.07 米，对照不经 0411 时 0.01～0.03 米）。
- **离泊用时。** 2026-10-16 本机仿真按现场离泊报文（船头朝北，向东横移 18.8 米）：约 95 秒回 0052，终点误差 0.06 米，艏向偏 0.4 度；上位机若对离泊设了超时，留 3 分钟。
- **沿船艏方向的平移会冲过头。** 离泊点在船头正前或正后方时是纵向平移：纵向速度环靠积分项扛水阻，减速时退不掉，同一段 18.8 米会冲过约 0.4 米、再用约 75 秒退回，整段约 165 秒。横移不受影响。
- 失败和拒收只在 ROS 侧可见，0052 没有失败码。
- `berthDir`、`berthType`、`berthWidth`、`berthLength`、`areas` 不使用。`berthDir` 填 0 时连告警都没有（桥把 0 当成"没填"）。
- 只有 `ocean` 世界这一个泊位，只验证过左舷靠。
- `start_ladds_all.bash` 和分容器脚本（`start_ladds_split_*.bash`）仍只支持 Otter。
