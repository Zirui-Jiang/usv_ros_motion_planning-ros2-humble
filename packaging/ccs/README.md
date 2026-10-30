# CCS 仿真测试交付包

本包是无人艇导航系统接北京 CCS 测试平台（《测试平台用户程序通信协议》109 版）用的代码：感知、决策（含动态避碰）和
CCS 适配节点 `usv_ccs_bridge`。平台负责本船（救助艇模型）和目标船的运动；本系统按后端转来的本船、目标和航线算出跟踪与避让
参考，由适配节点换成 waterjet 控制 `$OSJET`（左右两台的主机转速即油门、动力、方位角；默认按交付的推力分配，左右油门不同、
方位角 0，动力恒为 100%；各栏含义见 `docs/ccs-platform.md`），
经 TCP 13145 发给平台，并上报会遇态势 `$COLTYP`、避让 `$OSCA`、`$OSBHV`；平台对每条报文的 `@` 回执都记进回执日志。
协议里的握手（`$READY`、`@SCINFO`、`@SCOS` 等）和场景数据由其他系统负责，本系统不处理。

版本见 `VERSION`（导出自哪个提交）；这一包相对上一包改了什么见 `CHANGELOG.md`。

## 包里有什么

```text
README.md                 本说明（从这里开始）
CHANGELOG.md              各包相对上一包改了什么（最新的在最前面）
VERSION                   导出自哪个提交
scripts/
  build_ccs.bash          构建（WSL）
  start_ccs.bash          启动感知、决策和 CCS 适配节点（WSL）
  start_ladds_route_relay.ps1, start_ladds_relay.ps1
                          LaDDS 中继（Windows PowerShell，接真实后端时用）
docs/
  ccs-platform.md         对接说明：组成、协议分工、数据流、适配节点、控制器、避碰尺度、参数、仿冒平台、已知限制
  dynamic-collision-avoidance.md
                          动态避碰算法说明：目标预测、会遇局面、风险等级、候选机动与选择、参数
src/core/...              12 个 ROS 2 包的源码（含测试）
local/ladds/LaDDS.dll     LaDDS SDK 1.0.5 的动态库（Windows 中继加载它，不需要授权文件）
pytest.ini, conftest.py   源码测试入口
```

## 运行环境

- Windows 10/11 + WSL2 的 Ubuntu 22.04，装好 ROS 2 Humble（`/opt/ros/humble`）。下面的 WSL 命令都在 Ubuntu 终端里执行。
- 还要这些系统包（`build_ccs.bash` 会检查，缺了会打印安装命令）：

  ```bash
  sudo apt install python3-colcon-common-extensions python3-numpy python3-scipy python3-yaml python3-pytest \
      ros-humble-nav2-costmap-2d ros-humble-nav2-util ros-humble-nav2-msgs
  ```

- 只有接真实后端时才需要：Windows 上的 64 位 Python 3（`python` 在 PATH 里）。LaDDS SDK 1.0.5（x86-win64）的
  `LaDDS.dll` 已放在 `local\ladds\`，不需要授权文件；换 SDK 时用新版 SDK 里的 `lib\LaDDS.dll` 替换它。1.0.5 之前的
  SDK 调用方式不同，中继会报“旧版 LaDDS SDK”。

## 第一步：复制到 WSL 并构建

包的路径不能有中文（ROS 的接口生成器不认），所以先复制到 WSL 主目录再构建：

```bash
cp -r /mnt/e/CCS仿真交付/usv_ccs_sim_20261030_v10 ~/
cd ~/usv_ccs_sim_20261030_v10
bash scripts/build_ccs.bash
```

看到 `Summary: 12 packages finished` 就是成功了（全新构建约 30 秒）。构建结果在包里的 `build/`、`install/`、`log/`。
改了 `src/` 下任何 YAML 都要重新构建（启动时读的是安装区里的副本），或者见下文“改参数”用 `--bridge-params` 指定。

## 第二步：本机自测（不需要平台、后端和 LaDDS）

包里带一个仿冒平台 `fake_ccs_server`：它按协议顶替 CCS 平台，同时顶替后端和 LaDDS 中继，把本船、目标、航线按
0411、0141、0211 发给导航栈。下面是一条 12 千米直线航线、两条目标船（一条右舷交叉、一条对遇）的场景。

终端 1（仿冒平台）：

```bash
cd ~/usv_ccs_sim_20261030_v10
source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 run usv_ccs_bridge fake_ccs_server --relay-port 17880 --minutes 12 --sda 0.5 \
    --route "0,0;12000,0" --targets "1,2500,-1500,0,10;2,9000,0,270,12,100,18"
```

终端 2（导航栈，另开一个新终端）：

```bash
cd ~/usv_ccs_sim_20261030_v10
bash scripts/start_ccs.bash --relay-host 127.0.0.1 --origin 30.5,114.4 --sda-nm 0.5
```

`--sda-nm 0.5` 让避碰按 0.5 海里的安全会遇距离规划（接真实平台时给验收线 × 1.5，见第三步）。

仿冒平台先把航线 0211 发出去，收到第一条 `$OSJET` 才开始计时。终端 2 先打印中文启动摘要（连接关系、地图原点、避碰设置、
回执日志位置、接下来会看到什么），之后适配节点（日志前缀 `[wamv.ccs_bridge]`）依次提示回执日志路径、`已连上 CCS 平台`、
`收到航线任务，开始跟踪`、`已上报会遇态势 $COLTYP …`、`已上报 $OSCA,0,55.0,…：避让：0 秒后开始，改向右 55°……`、
`平台已确认 $OSCA,…`，并每 5 秒一行状态摘要（见“观察”）。终端 1 打印收到的避让上报（`t=` 是场景秒），场景结束时打印与
每条目标船的最近距离。本机实测：

```text
fake CCS: t=0 s $OSCA,0,55.0,668
fake CCS: t=0 s $OSBHV,CA
fake CCS: scene 1 target 1 closest 1435 m (0.77 nm) at t=297 s, SDA 0.5 nm: ok
fake CCS: scene 1 target 2 closest 1190 m (0.64 nm) at t=675 s, SDA 0.5 nm: ok
```

即开场向右改向 55°，一次机动让过两条船，两个最近距离都大于要求的 0.5 海里（926 米）。12 分钟后仿冒平台自行退出，
在终端 2 按 Ctrl+C 停导航栈；停的时候几个节点打印 `ExternalShutdownException` 是 ROS Humble 的正常退出信息。

有运动目标时不要给仿冒平台加 `--speedup`：导航栈按墙钟预测目标，加速后目标实际走得比预测快。仿冒平台的其他选项见
`docs/ccs-platform.md` 第 9 节。

换场景只改终端 1 的 `--targets` 和 `--minutes`（终端 2 不用动）。`--targets` 每条目标写成“编号,东向米,北向米,航向度,航速节”，
多条用分号隔开；本船从 (0, 0) 以 16 节向东（航向 090°）出发。下面四个典型场景本机实测过（航线都是 `--route "0,0;12000,0"`，
安全会遇距离 0.5 海里）：

| 场景 | `--minutes` | `--targets` | 实测：动作，与各目标最近距离 |
|---|---|---|---|
| 对遇 | 15 | `"1,7000,0,270,12"` | 右转 55°，1151 米 |
| 交叉相遇（右舷来船，本船让路） | 15 | `"1,4000,-3000,0,12"` | 右转 55°，1313 米 |
| 追越（前方同向慢船） | 20 | `"1,2500,0,90,6"` | 左转 40° 从慢船左侧越过，1151 米 |
| 多船（对遇 + 右舷交叉 + 左舷交叉） | 20 | `"1,9000,0,270,10;2,4500,-3500,0,12;3,6000,3000,180,8"` | 右转 55°，复航途中再为 3 号右转 40°；2085、2097、1160 米 |

四个场景都没有低于 0.5 海里（926 米），都上报了避让和复航，没有紧急处置。同一电脑上多开几组同时跑时，每组要用不同的
ROS 域、平台端口和中继端口（仿冒平台 `--port`、`--relay-port`，导航栈 `--port`、`--relay-port`，终端里 `export ROS_DOMAIN_ID=...`）。

## 第三步：接平台联调

数据怎么走：平台的本船、目标、航线由后端转成 LaDDS 报文（0411 本船、0141 目标、0211 航线），经 Windows 上的 LaDDS 中继
送进 WSL；适配节点作为平台的“用户程序”直接连平台的 TCP 13145，只收发控制类报文。

1. Windows（PowerShell），在本包的 Windows 副本里起 LaDDS 中继（窗口保持打开）：

   ```powershell
   cd E:\CCS仿真交付\usv_ccs_sim_20261030_v10
   powershell -ExecutionPolicy Bypass -File scripts\start_ladds_route_relay.ps1
   ```

   中继的 TCP 端自动绑在 WSL 虚拟网卡上；本机有多块网卡、LaDDS 要走指定网卡时加 `-BindIp <该网卡的 IPv4>`。
   中继窗口里：WSL 侧连上、断开各一行；收到 0211 等任务报文、发出 0052/0053 时各一行（带报文原文）；每 30 秒一行各主题
   收发包数。0411、0141、0051 包多，只在收到第一包时打印原文，之后每次汇总再各附一行这段时间收到的最近一包原文，
   用来核对后端发来的内容。同样的内容追加到 `%LOCALAPPDATA%\usv_ladds\relay_packets.log`。

2. WSL：

   ```bash
   cd ~/usv_ccs_sim_20261030_v10
   bash scripts/start_ccs.bash --host <平台 IP> --origin <场景附近的纬度,经度>
   ```

   - `--origin`：0411、0141、0211 都按这个原点换成平面坐标，取场景附近的一点（离得太远平面近似会偏）。
   - `--sda-nm <海里>`：避碰规划用的安全会遇距离。场景的最小安全会遇距离是验收线，按验收线 × 1.5 给，例如验收线 0.5 海里给
     `--sda-nm 0.75`（比 0.5 海里大时时间、长度尺度同比放大）。不给时按 0.5 海里。终端会打印“决策已按 … 米的安全会遇距离规划避碰”。
   - 平台那台机器要放开 TCP 13145 入站（防火墙）。

3. 流程：适配节点只连上平台，收到的握手、场景数据报文只提示一次、不处理。连上**不会开船**：要等后端下发航线任务
   （用户在前端画线、下发 0211），决策给出参考轨迹后适配节点才开始每秒发 `$OSJET`，决策判出新的会遇局面时发 `$COLTYP`，
   避让时上报 `$OSCA`、`$OSBHV`。任务的结束方式：
   - 到达：最后一个航点进入终点判定半径（20 米）即算完成，发 0052；之后停船（纵向推力 0）并保持艏向。
   - 换航线：执行中收到新的 0211，先取消旧航线：油门、方位角立即归零（不再保持艏向），新航线一两秒内接上。
   - 0331：油门、方位角立即归零，船靠阻力减速（不倒车，也不保持艏向：喷泵倒车推力比正车弱得多，差速保艏向会推着船
     一直往前走）；船速降到 0.5 节（`brake_stop_knots`）以下算停住，不发 0052。

   CCS 包不启动航控节点 `usv_control`，由适配节点代替它向决策报到（control 心跳）并回报实际发出的油门；
   决策靠这份回报确认取消、到达和停住。

推力分配默认是交付的分配器（`jet_allocation: "differential"`：左右油门差转艏、方位角恒 0），对端不用改参数。平台若对推力差
几乎不响应（船转不动），改用喷口偏转（`jet_allocation: "nozzle"`：两台同油门、喷口同角度偏转）。平台不给速度表、船又加不起速时，
nozzle 分配还要把 `jet_steering_basis` 改成 `"speed"`（舵效按实际航速估算）。生成一份改好的参数再启动：

```bash
cd ~/usv_ccs_sim_20261030_v10
sed -e 's/jet_allocation: "differential"/jet_allocation: "nozzle"/' \
    -e 's/jet_steering_basis: "thrust"/jet_steering_basis: "speed"/' \
    install/usv_ccs_bridge/share/usv_ccs_bridge/config/ccs_bridge.yaml > ~/ccs_bridge_nozzle.yaml
bash scripts/start_ccs.bash --host <平台 IP> --origin <纬度,经度> --bridge-params ~/ccs_bridge_nozzle.yaml
```

中继同一时间只接一个桥，不要同时跑别的 LaDDS 联调。停止：在 WSL 终端按 Ctrl+C。

## 观察

回执日志：适配节点启动时打印路径，默认在 ROS 日志目录（`~/.ros/log`）下，文件名 `ccs_replies_<启动时刻>.log`。
平台对 `$COLTYP`、`$OSBHV`、`$OSCA`、`$OSJET` 的每条 `@` 回执一行（成功、失败都记），制表符分隔，可直接用 Excel 打开：

```text
收到时刻	回执	结果	错误码	对应发送	发送时刻	往返毫秒
2026-10-27 17:12:10.061	@COLTYP,1,	成功		$COLTYP,2,1,cross,2,headon	2026-10-27 17:12:10.060	0
2026-10-27 17:12:10.100	@OSCA,1,	成功		$OSCA,0,55.0,697	2026-10-27 17:12:10.098	1
2026-10-27 17:12:10.132	@OSBHV,1,	成功		$OSBHV,CA	2026-10-27 17:12:10.131	1
```

时刻是本机时间、精确到毫秒；同类报文按发送顺序配对。边跑边看：`tail -f ~/.ros/log/ccs_replies_*.log`，
只看避让上报：`grep -v OSJET ~/.ros/log/ccs_replies_*.log`。换目录用适配节点参数 `reply_log_dir`。

报文问题日志：中继收到了、算法却没用上的报文（解不开、字段缺失、数值超范围等）记在 ROS 日志目录下的
`ladds_rx_problems_<日期>.log`，有问题时才创建。每条写明哪个节点、为什么丢、报文原文；经纬度不是度时会推测原因
（填反了，或填成了 Web 墨卡托米并给出换算出的度）。同一类问题第一次出现时终端也告警一次，之后每 30 秒汇总一行
（`近 30 秒收到 LaDDS 报文：0411×30（有问题 30 包）`）并附最近一包的原因和原文。例如后端把经纬度填成了墨卡托米：

```text
[2026-10-28 23:55:17.567] [usv_ladds_rx] 0411 本船数据无效，已丢弃：0411 coordinates are outside WGS84 ranges: latitude=3632749.14, longitude=13692297.37（像是 Web 墨卡托坐标 EPSG:3857，单位米，换算约为纬度 31.000000°、经度 123.000000°；协议要求填度）；原文：{"content": {"longitude": 13692297.37, "latitude": 3632749.14, ...}, "head": {...}}
[2026-10-28 23:55:36.997] [usv_ladds_route] 0211 航线报文无效，已丢弃：points[0].latitude must be in [-90, 90], got 3632749.14（像是 Web 墨卡托坐标 EPSG:3857，……）；原文：{"content": {..., "points": [{"latitude": 3632749.14, "longitude": 13692297.37, ...}], ...}}
```

边跑边看：`tail -f ~/.ros/log/ladds_rx_problems_*.log`。没有问题时，接收节点每 30 秒在终端打一行各主题收包数
（`近 30 秒收到 LaDDS 报文：0141×30、0411×30`），说明报文已进到 WSL。

启动终端里，适配节点在关键节点各打印一条中文提示（连上平台、等任务、开始跟踪、停船、上报 `$COLTYP` 和避让、
平台对它们的回执、平台拒收），会遇局面有变化时播报一次，例如：

```text
会遇局面：目标 b1：交叉相遇（规则 17），本船为直航船（保向保速，对方不让路时可独自行动）；进入会遇时目标在左舷 112°（左正横区）
会遇解除：b1 交叉（本船直航）（目标已驶过让清或不再跟踪）
避碰紧急处置：与目标净距 85 米，小于碰撞净距 100 米，请求人工接管
```

并每 5 秒一行状态摘要，例如：

```text
状态 | 平台：已连接 | 本船：艏向 99.9° 航速 15.9 节（0411 0.9 秒前） | 任务：跟踪航线，期望艏向 115.7° 航速 15.9 节 | 指令：油门 左舷 66%、右舷 45%，方位角 0° | 避碰：目标 2 条，存在碰撞危险，会遇：b1 交叉（本船让路）、b2 对遇（双方右转），避让中：向右偏出航线 1190 米（改向 55°） | 回执（成功/失败）：COLTYP 1/0、OSBHV 1/0、OSCA 1/0、OSJET 120/0
```

间隔由适配节点参数 `console_status_period` 定（0 为不打印）。终端里其他节点的英文日志很多，可以只看这些行。

完整状态另开一个终端（`start_ccs.bash` 默认用 ROS 域 45、只走本机回环；终端里已经设了 `ROS_DOMAIN_ID`、`ROS_LOCALHOST_ONLY`
时沿用已设的值，观察终端必须与它一致，否则什么都看不到）：

```bash
source /opt/ros/humble/setup.bash && source ~/usv_ccs_sim_20261030_v10/install/setup.bash
export ROS_DOMAIN_ID=45 ROS_LOCALHOST_ONLY=1
ros2 topic echo /wamv/ccs/status
```

`/wamv/ccs/status` 每秒一条 JSON：`connected` 是否连上平台，`odom_age` 本船状态多久没更新（秒），
`orders` 最近的油门（`power`）和方位角（与 `$OSJET` 报文相同，左正右负；还没收到任务时是 `waiting_for_task: true`），
`avoidance` 避让阶段和最近的上报，
`replies` 各类回执的成功/失败次数，`reply_log` 回执日志路径，`reply_errors`、`last_error` 平台拒收的报文。

## 常见问题

| 现象 | 原因与处理 |
|---|---|
| `build_ccs.bash` 报路径有非 ASCII 字符 | 包放在了中文路径下，按第一步复制到 `~/` 再构建 |
| 连不上平台（connection refused） | 平台没在 13145 监听，或平台机器防火墙没放行 |
| 连上平台了船不动、不发 `$OSJET` | 正常：还没收到航线任务（0211）。status 里 `orders.waiting_for_task` 为 true；状态行显示“本船：未收到 0411”时是后端还没发本船数据，或发来的 0411 无效（见下一行） |
| 中继在收 0411（或 0211），状态行仍是“本船：未收到 0411”、航线不执行 | 报文到了但内容不对，被丢弃了。看 `~/.ros/log/ladds_rx_problems_*.log` 里写的原因；常见的是经纬度填成了 Web 墨卡托米（日志会给出换算的度），让后端按协议填度 |
| 提示 `收到平台 @SCINFO：握手和场景数据由其他系统负责，本节点不处理` | 正常：平台把握手报文也发到了本连接，按分工不处理，每种只提示一次 |
| 回执日志里 `$OSJET` 一直失败（如 `ERR_FIELD`） | 平台不接受这条控制，记下错误码与平台方核对格式；终端每 5 秒提示一次 |
| 代价地图打印 `Timed out waiting for transform` | 收到第一包 0411 之前都会这样，正常 |
| 下发第二条航线后一直交替打印“正在取消上一条航线（等零推力确认）”“等待取消上一条航线（… acknowledgement timed out）”，旧航线到终点也不发 0052 | 20261028 的 v5 及更早的包的问题：适配节点没向决策回报油门，决策等不到“已零推力”。换用新包；旧包只能每条新航线前重启 `start_ccs.bash` 再让后端重发 0211 |
| `ros2 topic echo` 什么都没有 | 观察终端的 `ROS_DOMAIN_ID`、`ROS_LOCALHOST_ONLY` 与导航栈不一致 |
| 一开场就一直“紧急处置，请求人工接管”，船沿原航线直开 | 找不到能在安全会遇距离外通过的机动。最常见是航线太短：避让后要在**下一个航点之前**回到航线，0.2 海里时偏出加回归就要约 1 千米航线，0.5 海里时要两三千米；中间的航点即使在同一条直线上也算。测会遇场景时把航线画成一条够长的直线（越过预计会遇点两三千米以上）、中间不放航点，目标开在安全会遇距离几倍以外 |
| 目标已经很近时状态显示“紧迫局面”并请求人工接管 | 目标已进入安全会遇距离，任何机动都保不住这个距离，按设计请求人工接管；目标驶过让清后自动解除 |
| 本船航速、艏向突然跳变（例如航速一下变成几十节、艏向每秒变十几度） | 多半是平台或后端给的本船数据出了问题（本系统发的指令做不出这种变化）；先查平台那边，再重开场景 |
| 平台对 `$OSCA`、`$OSBHV` 回 `ERR_NA` | 对端不支持避让上报，不影响 `$OSJET` |
| 中继报“未找到 LaDDS.dll” | `local\ladds\LaDDS.dll` 不在了（解压不全或被杀毒软件隔离），从交付包里重新复制 |
| 中继报“没有 LaDDS_Init，是 1.0.5 之前的旧版 LaDDS SDK” | `local\ladds\` 里是旧版 `LaDDS.dll`，换成 1.0.5 的 |
| 中继报“无法加载 LaDDS 动态库” | 多半是 Python 是 32 位，或 Windows 缺 Microsoft Visual C++ 2015–2022 运行库（x64），装上再试 |

## 改参数

- 适配节点：`src/core/communication_module/usv_ccs_bridge/config/ccs_bridge.yaml`，每个键都有注释，含义见
  `usv_ccs_bridge/bridge_node.py` 的 `PARAMETERS`。常改的：`controller`（`ccs` 交付的救援艇控制器，默认；`ladrc` 艏向环
  换成带扩张状态观测器的线性 ADRC；`simple` 简化版）、`jet_allocation`（`differential` 交付的推力分配，默认；`nozzle`
  两台同令、喷口偏转）、`wait_for_task`、`waypoint_radius`（航点到达半径，决定转角）、`default_speed_knots`、
  `brake_stop_knots`（0331 刹停时船速降到多少节以下算停住）、`console_status_period`。
- 导航与避碰：`usv_ccs_bridge/config/navigation_overrides.yaml`（船体尺寸、最大航速、转艏率、代价地图，以及
  `planner.collision_avoidance` 段的避碰参数）。各参数的意义见 `docs/ccs-platform.md` 和 `docs/dynamic-collision-avoidance.md`。
- 改包里的 YAML 后重新 `bash scripts/build_ccs.bash`；只改适配节点参数时也可以复制一份改好后用 `--bridge-params` 指定，不用重建。

## 运行源码测试（可选）

```bash
cd ~/usv_ccs_sim_20261030_v10
source /opt/ros/humble/setup.bash && source install/setup.bash
export ROS_DOMAIN_ID=194 ROS_LOCALHOST_ONLY=1
python3 -m pytest -q
```

本机实测 880 项全部通过。不 `source install/setup.bash` 也能跑，但 ROS 相关的测试会跳过，跳过不算通过。

## 验证情况与限制

- 本包在本机按“新电脑”的条件验证过：WSL Ubuntu 22.04，干净环境，只加载 `/opt/ros/humble` 和包自己的安装区；全新构建、
  源码测试和上面五个场景的结果见前文。
- 没有接过真实 CCS 平台和后端。`$OSJET`、`$COLTYP` 的发法和回执格式还要和平台方核对；平台不给速度表时，油门与航速的换算
  按 100% = 38 节线性兜底。
- 救助艇的总推力、喷口力臂是估算值，控制器增益是在仿冒平台的简化船模上调的；到平台上先看 `/wamv/ccs/status` 和平台回传的
  实际油门、方位角再调。
- 默认的差速分配要求平台按两台油门分别出力、推力差能转艏；急转时一台会倒车：平台不收负的主机转速，倒车那台的主机转速发油门绝对值、动力栏（翻斗）发 -100。平台若基本不响应推力差，改用 nozzle。
- 动态避碰在航线转向点附近放不下改向时，只能沿航线降速。
- 其余见 `docs/ccs-platform.md` 第 10 节。
