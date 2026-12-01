# 交接：算法协议 1109 落地（2026-11-10）

- 日期：2026-11-10
- 对应源码（都已提交，**都没推送**）：
  - 仿真联调线：主目录 `E:\usv_ros_motion_planning-ros2-humble`，分支 `feature/wamv-berthing`，提交 `07dc516`
  - CCS 交付线：工作树 `E:\usv_ros_motion_planning-ros2-humble-ccs-delivery`，分支 `delivery/ccs`，提交 `184f52f`
- 协议原件：`D:\xwechat_files\wxid_22haff7bnns412_10fb\msg\file\2026-11\算法协议整理1109.docx`（之前一版是同目录的 `算法协议整理1103.docx`）。机器上没有 python-docx，要读的话用 `E:\usv_colav_proto\protocol_1109_e2e\extract_docx.py`（直接解 zip 抽 XML 文本）。

## 1. 这次做了什么

按新协议改了两条线：

| 线 | 对接对象 | 改动集中在 |
|---|---|---|
| 仿真联调（主目录） | LaDDS 前端 / 后端，Gazebo WAM-V 仿真 | `src/core/communication_module/usv_ladds_bridge/` |
| CCS 交付（-ccs-delivery） | 北京 CCS 测试平台 | `usv_ccs_bridge/` 和 `usv_ladds_bridge/` |

两棵树里的 `usv_ladds_bridge` 早就分叉了，同一项改动要在两边各改一遍；只有 `task_feedback.py` 两边完全相同。

### 1.1 用户已经拍板的取值

| 事项 | 定下来的做法 |
|---|---|
| CCS 四条报文的 DDS 主题名 | 就叫 `COLTYP`、`OSBHV`、`OSCA`、`OSJET` |
| TCP | DDS 完全取代 TCP，不留开关（TCP 13145、握手、回执日志都已拆掉） |
| `content.key` | 文档里 `$名称,` 后面的字段，**不带** `\r\n`（1109 相对 1103 的唯一改动） |
| CCS 报文的 head | 要带 |
| 0331 | 定点位控（不是刹车） |
| 0332 | 刹车，不看内容就刹停 |
| 禁航区 funcId | 0211 里是 0，0212/0221 里是 4，就是不一样，按各自的取值解析 |
| 0234 `taskPointIndex` | 从 0 起 |
| 0211/0212 带 areas | 要执行：航线不能穿过禁航区 |
| 0221、0238 目标跟踪 | 先不做 |
| 0421、0431、0441 | 传感器报文，不管 |
| CCS 四报文在主目录 | 也要发 |

### 1.2 各报文现状

| 报文 | 主目录 | 交付 | 说明 |
|---|---|---|---|
| 0211 航路 | ✅ | ✅ | 放宽：taskType 0/0x12、点类型 0/1/6、travelId 和 head 可缺；遇到圆弧点拒收，并回 0001=0 |
| 0212 靠泊 | ✅ | ✅ | travelId 可缺（填 0）、head 可缺 |
| 0211/0212 的 areas | ✅ | ✅ | 禁航区，见 2.2 |
| 0331 定点位控 | ✅ 走决策值守 | ✅ 由适配节点保持 | 见 2.3 |
| 0332 刹停 | ✅ | ✅ | 走 `stop_receive_topic`，入站节点不看内容，直接往 `/ladds/stop_rx` 发 `"{}"` |
| 0141 障碍 | ✅ | ✅ | 滤掉飞机（type 2）和已消失目标（state 5、8），水下目标仍算障碍；head 可缺 |
| 0254 | ✅ | ✅ | head 可缺 |
| 0001、0234、0236、0237、每秒 0053 | ✅ | ✅ | 新模块 `task_feedback.py`；航段穿过禁航区时不报 0234 偏航告警 |
| COLTYP / OSBHV / OSCA | ⚠ 代码已接，**不会发** | ✅ | 主目录的决策没有避碰模块，没有避碰摘要可读 |
| OSJET | ✅ | ✅ | 主目录由新节点 `usv_ladds_ccs` 从推进器命令换算 |
| 0221、0238、0421、0431、0441 | — | — | 按用户要求不做 |

## 2. 实现要点

### 2.1 收发链路

```mermaid
flowchart LR
  L[LaDDS SDK 1.0.5<br/>Windows] -->|start_ladds_route_relay.ps1<br/>relay.py, TCP| RX[usv_ladds_rx<br/>inbound_node.py]
  RX -->|/ladds/stop_rx  0332| R[usv_ladds_route<br/>route_node.py]
  RX -->|/ladds/position_hold_rx  0331| R
  R -->|NavigateTo / NavigateRoute / Berth| D[决策]
  R -->|/ladds/keepout| RX
  RX -->|0141 障碍栅格，含禁航区| C[代价地图 ladds_obstacle_layer]
  R -->|/ladds/topic_tx| TX[usv_ladds_tx<br/>outbound_node.py]
  CCS[usv_ladds_ccs 或 usv_ccs_bridge] -->|/ladds/topic_tx 按序<br/>/ladds/latest_tx 只留最新一条| TX
  TX --> L
```

- 通用发送通道：往 `/ladds/topic_tx` 发 JSON `{"topic": "...", "content": {...}}`，`usv_ladds_tx` 套上 head 后发出去。OSJET 走 `/ladds/latest_tx`（KEEP_LAST 1），桥卡住时不会积压旧指令。
- 新增的发送主题要在中继里登记：配置键 `extra_send_topics`，对应中继参数 `--extra-send-topics`、ps1 参数 `-ExtraSendTopics`。`start_ladds_route_relay.ps1` 已登记 `0001,0234,0236,0237,COLTYP,OSBHV,OSCA,OSJET`。**旧中继窗口要关掉用新脚本重开**，否则 `usv_ladds_tx` 一启动就报主题没登记。
- 0331 的接收主题由中继参数 `--position-hold-receive-topic`（ps1 `-PositionHoldReceiveTopic`）指定；`StopReceiveTopic` 现在是 `0332`。

### 2.2 禁航区

1. `keepout.py` 解析 areas：0211 里 funcId 0、0212 里 funcId 4 的才算禁航区，其他功能区不校验。
2. `route_node.py`：
   - 航点或泊位落在外扩范围内，或船本身在禁航区里，整条任务拒收；
   - 否则把禁航区多边形和外扩距离发到 `/ladds/keepout`（transient local，JSON `{"polygons", "margin"}`），等 `KEEPOUT_SETTLE = 2.0` 秒、让地图先生效，再提交航线；
   - 任务结束撤掉禁航区。
3. `inbound_node.py` 订阅 `/ladds/keepout`，`obstacle_grid.rasterize(..., keepouts, keepout_margin)` 把多边形按 Minkowski 外扩后画进 0141 障碍栅格。代价地图里只允许 `ladds_obstacle_layer` 这一层静态层。决策以 5 Hz 按最新地图重规划，自然就绕开了。
4. 外扩距离 `keepout_margin`：
   - 主目录 5 米，在 `usv_ladds_bridge/config/route.yaml`；
   - CCS 50 米，在 `usv_ccs_bridge/config/ladds_overrides.yaml`。

   CCS 定 50 米的原因：不外扩时船贴着边 1 米走，在拐角处停住约 100 秒。全局规划只离致命格 3 米多，而 CCS 1 Hz 的跟线误差大。

### 2.3 0331 定点位控

- **主目录**：0331 走决策的终点值守（`guard_on_arrival` → HOLD）。`leg_state.py` 的任务记录在 `GUARDING` 状态下仍算有效，新任务或 0332 才结束值守。`position_hold_speed` 为 4.0。
- **交付**：CCS 的决策没有值守，到点前 0331 当单点航线走；到点后 `usv_ladds_route` 把目标点和期望艏向发到 `/ladds/position_hold`，由 `usv_ccs_bridge` 的 `station_keeping.py` 保持：
  - 漂出 `position_hold_radius`（150 米）就开回去，航速 `position_hold_speed_knots`（5 节）；
  - 回到半径一半以内停下，转到期望艏向；
  - 喷泵原地转不了艏（倒车推力弱，一正一倒只会把船往前推），所以低速转向时绕过控制器：两台同为 `position_hold_turn_power`（15%）、喷口打 35°；航速超过 6 节先滑停；艏向误差 10° 以内不出力。
- 期望艏向（heading）目前按"真北起顺时针"处理。文档有一处写的是"相对船艏向方位"，**还没确认**。

### 2.4 主目录的 CCS 四报文

- 新文件 `usv_ladds_bridge/ccs_messages.py`（编码、桨角转速 → OSJET、会遇记录 → COLTYP、避碰机动 → OSBHV/OSCA，规则与交付分支相同）和 `ccs_report_node.py`（节点名 `usv_ladds_ccs`，由 `route.launch.py` 启动，入口脚本 `scripts/usv_ladds_ccs_node`）。
- OSJET 每 `osjet_period`（1 秒）一条：
  - 订阅 `<ns>/thrusters/vector_cmd`，把桨角、转速换算成油门 % 和方位角；
  - 转速上限 `rpm_max` 为 0 时，取决策参数快照里的 `thrust_allocator.left/right_rpm_max`；
  - 命令断流超过 `command_timeout`（1 秒）时发零油门。
- COLTYP/OSBHV/OSCA 读 `<ns>/navigation_status` 里的 `avoidance` 段。主目录的决策没有这一段，所以这三条不会发。要发就得把避碰（`-avoid` 或 CCS 树里的 `collision_avoidance`）移植过来。**要不要移植，用户还没定。**

## 3. 验证情况（只写实际跑过的）

| 项目 | 结果 |
|---|---|
| 主目录 `usv_ladds_bridge` 测试 | 530 个通过、1 个跳过（加完 CCS 节点之后跑的） |
| 主目录 Gazebo WAM-V + 假中继：禁航区 | 0211 正北 160 米，中间放 30×30 米禁航区：船绕过去，全程没进禁航区，离边最近 8.2 米，到达终点 |
| 主目录 Gazebo WAM-V：0331 | 到点后保持在 0.1 米以内；0332 能刹停 |
| 主目录 Gazebo WAM-V：OSJET | 0211 正北 80 米，73 秒到达，0052 发出；OSJET 间隔 1.0 秒，每条 8 个字段、不带换行；直航两侧 34–36%、方位角 0.0，快到点时降到 25、10，最后到 0；空闲时发 `0,100,0.0,0,0,100,0.0,0` |
| 交付：只含提交内容的快照跑交付全量测试 | 997 个通过（不带别人未提交的改动也能过） |
| 交付：CCS 替身船模 + 禁航区 | 外扩 50 米时离禁航区最近 52 米，到达终点 |
| 交付：CCS 替身船模 + 0331 | 艏向 28.6°（目标 30°），最大漂移 96 米 |
| 真 LaDDS SDK 1.0.5 本机回环 | 字母主题能收发（数据域 77） |

**没验证的**：
- 没接过真平台和真前端；
- 主目录的 COLTYP/OSBHV/OSCA（不会触发）；
- CCS 0331 只在替身船模上跑过，到平台上要按实际转弯半径重调；
- 新 CCS 交付包还没导出；
- `packaging/ccs/README.md` 里"本机实测"的场景数字是旧的，没重跑。

在 Gazebo 里按 Ctrl+C 停机时，各节点都会打 KeyboardInterrupt 的 Traceback，这是连发两次 SIGINT 引起的，以前就有，不是这次改出来的。

## 4. 怎么复现

所有 ROS 命令都在 WSL `Ubuntu-22.04` 里跑。做法是写成脚本文件，再用 `wsl.exe -d Ubuntu-22.04 -- bash /mnt/.../脚本.sh` 执行：内联的 `bash -lc "..."` 曾误启动 gazebo。从 Git Bash 调 `wsl.exe` 时要加 `MSYS_NO_PATHCONV=1`。

这次用的联调脚本都在 **`E:\usv_colav_proto\protocol_1109_e2e\`**（会话临时目录会被清空，已经复制到这里）：

| 脚本 | 作用 |
|---|---|
| `test_main_bridge.sh` | 主目录 `usv_ladds_bridge` 测试（域 196） |
| `test_bridges.sh` | 交付两个通信包的测试（消息接口借 `-ccs` 的安装区，域 195） |
| `full_delivery.sh` | 交付全量测试（域 193） |
| `build_delivery.sh` | 交付构建（`scripts/build_ccs.bash`） |
| `keepout_gazebo.sh` + `keepout_gazebo_fake.py` | 主目录 Gazebo 禁航区 |
| `smoke_gazebo.sh` + `smoke_gazebo_fake.py` + `check_gazebo.py` | 主目录 Gazebo 0331/0332 |
| `osjet_gazebo.sh` + `osjet_gazebo_fake.py` | 主目录 Gazebo OSJET |
| `keepout_ccs.sh` + `keepout_ccs_fake.py` | 交付 CCS 禁航区 |
| `e2e.sh` + `e2e_fake.py` + `check_hold.py`、`run_e2e_hold.sh` | 交付 CCS 端到端（`e2e.sh 标签 [--stop] [--minutes N]`）、0331 核对 |
| `tune_station.py` | CCS 定点保持的离线调参 |
| `sdk_loopback.py` | 用真 `LaDDS.dll` 做本机回环 |

- 主目录的 Gazebo 脚本：先增量构建 `usv_ladds_bridge`，再起假中继（端口 17994），然后用 `start_ladds_wamv.bash --relay-host 127.0.0.1 --relay-port 17994` 起整套仿真（域 148）。输出在 WSL 的 `~/ccs_dds_e2e/<标签>/`。
- 已有仿真在跑时，脚本拒绝启动。

主目录增量构建：

```bash
cd /mnt/e/usv_ros_motion_planning-ros2-humble
bash scripts/build_ladds_route.bash --packages usv_ladds_bridge
```

## 5. 待办和待定

### 5.1 等用户定

1. 要不要把避碰移植到 `feature/wamv-berthing`，让主目录也发 COLTYP/OSBHV/OSCA？工作量不小。
2. 禁航区外扩距离：主目录 5 米、CCS 50 米，行不行？
3. 要不要导出新 CCS 交付包？导出前必须在 `packaging/ccs/CHANGELOG.md` 加本包的条目（导出脚本会校验），并重跑 README 里的场景。
4. 同事的 `E:\rescue_vessel_sim`（不是 git 仓库）还在用 TCP 收 `$OSJET`、调旧 SDK，要改成订阅 DDS 才能和新版联调。由谁来改？
5. 0331 heading 的语义（见 2.3）。
6. 推送：两个分支都没推送。

### 5.2 协议文档里自相矛盾、要协议方确认的

- 0331 的说明文字是从 0332 抄过来的；
- 禁航区 funcId 在 0211 是 0、在 0212/0221 是 4（目前按各自的值实现）；
- 0141 的 type=1 同时表示 J 船和水下 QT；
- 0234 的 `taskPointIndex` 范围写的是从 1 起，示例却是 0（按用户定的从 0 起）；
- "平台标识"表缺失。

### 5.3 已知限制

- 障碍栅格窗口 1500 米，禁航区超出窗口的部分画不进去。
- CCS 树会把运动目标的格子从静态地图里抠掉（给避碰让路），抠到的地方可能连带把禁航区格子也抠掉。
- 0411 的 course、eastSpeed、northSpeed、deviceState 还没用上。

## 6. 注意事项

- **交付树里还有别人没提交的改动，不要提交**：
  - `collision_avoidance`（DWA 偏出角采样，含测试）
  - `usv_ccs_bridge/usv_ccs_bridge/helm.py` 的纯追踪插值（含 `test_helm.py`）
  - `usv_ccs_bridge/config/navigation_overrides.yaml`
  - `usv_ccs_bridge/config/ccs_bridge.yaml` 里 `lookahead_time` 6→15 那一处
  - `docs/ccs-platform.md` 里"跟踪参考"一段和 5 行 dwa 参数表
  - `docs/dynamic-collision-avoidance.md`、`docs/situation-assessment.md`、`docs/ccs-package-v6-changes.md`
  - `usv_mission/validation/` 下 10 个文件（只是换行符变了）

  这次 `ccs-platform.md` 和 `ccs_bridge.yaml` 两份文件里我们和别人的改动混在一起，是用 `git hash-object -w --path=…` 加 `git update-index --cacheinfo` 只把我们的版本写进暂存区分开的，工作区没动。
- **交付树增量构建**：带着上面别人的避碰改动时，要把 `collision_avoidance` 和 `usv_decision` 一起重建，否则 launch 报 `Unsupported navigation parameters`。
- **主目录没提交的**：`usv_ros_motion_planning-ros2-humble.code-workspace`（VS Code 改的空白），以及根目录和 `docs/` 下几份不是这次加的文件（`.kiro/`、docx、开发日志、避障流程 md/pdf、北京 CCS 联调记录）。这份交接文档本身也还没提交。
- **提交要在 Windows 侧做**：仓库的 `.git/hooks/commit-msg` 会在没有 `CLAUDECODE=1` 时删掉 `Co-Authored-By: Claude` 行，从 WSL 里提交会被误删。
- **换行符**：`.gitattributes` 规定 `*.py`、`*.sh`、`*.bash` 为 LF。交付树的 `.py` 工作区里就是 LF；主目录的 `.py` 工作区里是 CRLF（提交时转成 LF）；yaml、ps1 是 CRLF。用脚本改文件时要保留原有换行符。
- **ROS 参数里写报文号要加引号**：`stop_receive_topic:=0331` 会被当成八进制整数，要写 `'"0331"'`。
- **假中继里 0052 的主题是 None**：0052 走默认主题，假中继统计"到达"时要看 `topic is None`，不能找 `"0052"`。
- **不要用 `killall`/`pkill`**；联调脚本只结束自己用 `setsid` 起的进程组。

## 7. 主要文件

主目录 `src/core/communication_module/usv_ladds_bridge/`：

- 新增：`keepout.py`、`task_feedback.py`、`ccs_messages.py`、`ccs_report_node.py`、`scripts/usv_ladds_ccs_node`
- 修改：`route_node.py`、`route_task.py`、`inbound_node.py`、`outbound_node.py`、`obstacle_grid.py`、`leg_state.py`、`berth_task.py`、`stop_task.py`、`route_locate.py`、`config.py`、`ladds_client.py`、`relay.py`
- 配置与启动：`config/route.yaml`、`config/single_leg.yaml`、`launch/route.launch.py`
- 新测试：`test_keepout*.py`、`test_position_hold.py`、`test_task_feedback.py`、`test_protocol_channels_ros.py`、`test_ccs_messages.py`、`test_ccs_report_ros.py`
- 文档：`README.md`（"算法协议 1109 版"一节）、`README.stop-guard.md`、`README.single-leg.md`；仓库根 `docs/ladds-multi-waypoint-quickstart.md`
- 脚本：`scripts/start_ladds_route_relay.ps1`、`scripts/start_ladds_relay.ps1`

交付树：

- `usv_ccs_bridge/`：`bridge_node.py`（重写，去掉 TCP）、`protocol.py`、`station_keeping.py`（新）、`fake_server.py`（仿冒平台只顶替中继）、`console.py`、`encounter.py`、`avoidance_report.py`；删掉 `reply_log.py`
- 配置与启动：`config/ccs_bridge.yaml`、`config/ladds_overrides.yaml`、`launch/ccs.launch.py`、`scripts/start_ccs.bash`
- `usv_ladds_bridge/`：与主目录同类改动，另有 `target_tracks.py` 的过滤
- 文档：`docs/ccs-platform.md`、`packaging/ccs/README.md`、`CLAUDE.md`
