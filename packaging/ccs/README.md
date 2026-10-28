# CCS 仿真测试交付包

本包是无人艇导航系统接北京 CCS 测试平台（《测试平台用户程序通信协议》109 版）用的那一部分代码：感知、决策（含动态避碰）
和 CCS 适配节点 `usv_ccs_bridge`。平台负责本船（救助艇模型）和目标船的运动；本系统按后端转来的本船、目标和航线算出跟踪与
避让参考，由适配节点换成 waterjet 控制 `$OSJET`（动力即车钟、方位角即舵令，左右两组一条报文；默认按交付的推力分配，
左右动力不同、方位角 0）经 TCP 13145 发给平台，
并上报会遇态势 `$COLTYP`、避让 `$OSCA`、`$OSBHV`；平台对每条报文的 `@` 回执（成功、失败）都记进回执日志。
协议里的握手（`$READY`、`@SCINFO`、`@SCOS` 等）和场景数据由其他系统负责，本系统不处理。
不需要 Gazebo，也不起航控。

版本见 `VERSION`（来源分支 `feature/ccs-beijing` 的提交号）。

## 包里有什么

```text
README.md                 本说明（从这里开始）
VERSION                   导出自哪个提交
scripts/
  build_ccs.bash          构建（WSL）
  start_ccs.bash          启动感知、决策和 CCS 适配节点（WSL）
  start_ladds_route_relay.ps1, start_ladds_relay.ps1
                          LaDDS 中继（Windows PowerShell，接真实后端时用）
docs/
  ccs-platform.md         CCS 对接的完整说明：数据流、控制器、参数、验证记录、未完成项
  dynamic-collision-avoidance.md
                          动态避碰算法说明（目标预测、候选机动、海事规则、风险等级）
src/core/...              13 个 ROS 2 包的源码（含测试）
local/ladds/              放 LaDDS SDK 的位置（本包不带 SDK）
pytest.ini, conftest.py   源码测试入口
```

## 运行环境

- Windows 10/11 + WSL2 的 Ubuntu 22.04，装好 ROS 2 Humble（`/opt/ros/humble`）。下面的 WSL 命令都在 Ubuntu 终端里执行。
- 还要这些系统包（`build_ccs.bash` 会检查，缺了会打印安装命令）：

  ```bash
  sudo apt install python3-colcon-common-extensions python3-numpy python3-scipy python3-yaml python3-pytest \
      ros-humble-nav2-costmap-2d ros-humble-nav2-util ros-humble-nav2-msgs
  ```

- 只有接真实后端时才需要：Windows 上的 Python 3（`python` 在 PATH 里），以及厂商的 LaDDS SDK（含 `LaDDS.dll` 和授权文件，
  授权与机器绑定，本包不带），把 SDK 整个目录放进 `local\ladds\`。

## 第一步：复制到 WSL 并构建

包的路径不能有中文（ROS 的接口生成器不认），所以先复制到 WSL 主目录再构建：

```bash
cp -r /mnt/e/CCS仿真交付/usv_ccs_sim_20261028 ~/
cd ~/usv_ccs_sim_20261028
bash scripts/build_ccs.bash
```

看到 `Summary: 13 packages finished` 就是成功了（本机全新构建约 50 秒）。构建结果在包里的 `build/`、`install/`、`log/`。
改了 `src/` 下任何 YAML 都要重新构建（启动时读的是安装区里的副本），或者见下文"改参数"用 `--bridge-params` 指定。

## 第二步：本机自测（不需要平台、后端和 LaDDS）

包里带一个仿冒平台 `fake_ccs_server`：它按协议顶替 CCS 平台，同时顶替后端和 LaDDS 中继，把本船、目标、航线按
0411、0141、0211 发给导航栈。下面是一条 12 千米直线航线、两条目标船（一条右舷交叉、一条对遇）的场景。

终端 1（仿冒平台）：

```bash
cd ~/usv_ccs_sim_20261028
source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 run usv_ccs_bridge fake_ccs_server --relay-port 17880 --minutes 12 --sda 0.5 \
    --route "0,0;12000,0" --targets "1,2500,-1500,0,10;2,9000,0,270,12,100,18"
```

终端 2（导航栈，另开一个新终端）：

```bash
cd ~/usv_ccs_sim_20261028
bash scripts/start_ccs.bash --relay-host 127.0.0.1 --origin 30.5,114.4 --sda-nm 0.5
```

这里的 `--sda-nm 0.5` 让避碰按 0.5 海里的安全会遇距离规划，与下表实测时一致（接真实平台时给验收线 × 1.5，见第三步）。

仿冒平台和适配节点默认都按"握手归其他系统"的分工跑：适配节点连上就行，不发 `$READY`；仿冒平台先把航线 0211 发出去，
收到第一条 `$OSJET` 才开始计时。终端 2 先打印中文启动摘要（连接关系、地图原点、避碰设置、回执日志位置、接下来会看到什么），
之后适配节点（日志前缀 `[wamv.ccs_bridge]`）依次提示回执日志路径、`已连上 CCS 平台`、`收到航线任务，开始跟踪`、
`已上报会遇态势 $COLTYP 1:cross, 2:headon（1 号交叉、2 号对遇……）`、`已上报 $OSCA,0,55.0,697：避让：0 秒后开始，改向右 55°……`、
`平台已确认 $OSCA,0,55.0,697：@OSCA,1,，1 毫秒`，并每 5 秒一行状态摘要（见"观察"）。
终端 1 打印收到的避让上报（`t=` 是场景秒），场景结束时打印与每条目标船的最近距离。本机实测：

```text
fake CCS: t=4 s $OSCA,0,55.0,668
fake CCS: t=4 s $OSBHV,CA
fake CCS: scene 1 target 1 closest 1397 m (0.75 nm) at t=290 s, SDA 0.5 nm: ok
fake CCS: scene 1 target 2 closest 1190 m (0.64 nm) at t=670 s, SDA 0.5 nm: ok
```

即开场向右改向 55°，一次机动让过两条船，两个最近距离都大于要求的 0.5 海里（926 米）。12 分钟后仿冒平台自行退出，
在终端 2 按 Ctrl+C 停导航栈；停的时候几个节点打印 `ExternalShutdownException` 是 ROS Humble 的正常退出信息。

有运动目标时不要给仿冒平台加 `--speedup`：导航栈按墙钟预测目标，加速后目标实际走得比预测快。仿冒平台的其他用法见
`docs/ccs-platform.md` 的"运行"一节。

换场景只改终端 1 的 `--targets` 和 `--minutes`（终端 2 不用动）。`--targets` 每条目标写成"编号,东向米,北向米,航向度,航速节"，
多条用分号隔开；本船从 (0, 0) 以 16 节向东（航向 090°）出发。下面是 2026-10-26 本机实测过的四个典型场景（航线都是
`--route "0,0;12000,0"`，安全会遇距离 0.5 海里）：

| 场景 | `--minutes` | `--targets` | 实测：动作，与各目标最近距离 |
|---|---|---|---|
| 对遇 | 15 | `"1,7000,0,270,12"` | 右转 55°，1150 米 |
| 交叉相遇（右舷来船，本船让路） | 15 | `"1,4000,-3000,0,12"` | 右转 55°，1273 米 |
| 追越（前方同向慢船） | 20 | `"1,2500,0,90,6"` | 左转 40° 从慢船左侧越过，1151 米 |
| 多船（对遇 + 右舷交叉 + 左舷交叉） | 20 | `"1,9000,0,270,10;2,4500,-3500,0,12;3,6000,3000,180,8"` | 右转 55°，复航途中再为 3 号右转 40°；2282、2251、1148 米 |

四个场景都没有低于 0.5 海里（926 米），都上报了避让和复航，没有紧急处置。同一电脑上多开几组同时跑时，每组要用不同的
ROS 域、平台端口和中继端口（仿冒平台 `--port`、`--relay-port`，导航栈 `--port`、`--relay-port`，终端里 `export ROS_DOMAIN_ID=...`）。

## 第三步：接平台联调

数据怎么走：平台的本船、目标、航线由后端转成 LaDDS 报文（0411 本船、0141 目标、0211 航线），经 Windows 上的 LaDDS 中继
送进 WSL；适配节点作为平台的"用户程序"直接连平台的 TCP 13145，只收发控制类报文。

1. Windows（PowerShell），在本包的 Windows 副本里起 LaDDS 中继（窗口保持打开）：

   ```powershell
   cd E:\CCS仿真交付\usv_ccs_sim_20261028
   powershell -ExecutionPolicy Bypass -File scripts\start_ladds_route_relay.ps1
   ```

   中继的 TCP 端自动绑在 WSL 虚拟网卡上；本机有多块网卡、LaDDS 要走指定网卡时加 `-BindIp <该网卡的 IPv4>`。

2. WSL：

   ```bash
   cd ~/usv_ccs_sim_20261028
   bash scripts/start_ccs.bash --host <平台 IP> --origin <场景附近的纬度,经度>
   ```

   - `--origin`：0411、0141、0211 都按这个原点换成平面坐标，取场景附近的一点（离得太远平面近似会偏）。
   - `--sda-nm <海里>`：避碰规划用的安全会遇距离。场景的最小安全会遇距离是验收线，按验收线 × 1.5 给，例如验收线 0.5 海里给
     `--sda-nm 0.75`（比 0.5 海里大时时间、长度尺度同比放大）。握手由其他系统负责，适配节点收不到 `@SCINFO`，不给时按 0.5 海里。
     终端会打印"避碰按最小安全会遇距离 … 规划"和"决策已按 … 米的安全会遇距离规划避碰"。
   - 平台那台机器要放开 TCP 13145 入站（防火墙）。

3. 流程：`$READY`、`@SCINFO`、`@SCOS` 等握手和场景数据由其他系统负责，适配节点只连上平台，收到的这类报文只提示一次、不处理。
   连上**不会开船**：要等后端下发航线任务（用户在前端画线、下发 0211），决策给出参考轨迹后适配节点才开始每秒发 `$OSJET`，
   决策判出新的会遇局面时发 `$COLTYP`，避让时上报 `$OSCA`、`$OSBHV`。任务结束或取消后发停船指令（动力 0）。
   平台对每条报文的 `@` 回执（成功、失败）都写进回执日志，见"观察"。

推力分配默认是交付的分配器（`jet_allocation: "differential"`：左右动力差转艏、方位角恒 0），对端不用改参数。
若改回喷口偏转（`jet_allocation: "nozzle"`：两台同动力、喷口同角度偏转），而对端是同事自写的简化测试工具
（2026-10-26 现场那种：船加不起速），用下面的命令生成一份改过两项的适配节点参数再启动：

```bash
cd ~/usv_ccs_sim_20261028
sed -e 's/jet_allocation: "differential"/jet_allocation: "nozzle"/' \
    -e 's/jet_steering_basis: "thrust"/jet_steering_basis: "speed"/' \
    install/usv_ccs_bridge/share/usv_ccs_bridge/config/ccs_bridge.yaml > ~/ccs_bridge_test_tool.yaml
bash scripts/start_ccs.bash --host <测试工具 IP> --origin <纬度,经度> --bridge-params ~/ccs_bridge_test_tool.yaml
```

- `jet_steering_basis: "speed"`（只对 nozzle 分配有效）：舵效按实际航速估算。平台不给速度表（握手归其他系统后本系统一律收不到）、
  船也加不起速时，默认的 `"thrust"`（按车钟推力估算）会以为 1° 舵就够，结果舵令只在 0、1 之间跳，船不转。
- 以前的 `require_scenario_start: false` 只在适配节点自己握手（`handshake: true`）时有用，现在不用改。
- 测试工具对 `$OSCA`、`$OSBHV` 回 `ERR_NA` 是对方不支持避让上报，不影响舵令车钟。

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

时刻是本机时间、精确到毫秒；同类报文按发送顺序配对。现场边跑边看：`tail -f ~/.ros/log/ccs_replies_*.log`，
只看避让上报：`grep -v OSJET ~/.ros/log/ccs_replies_*.log`。换目录用适配节点参数 `reply_log_dir`。

启动终端里，适配节点在关键节点各打印一条中文提示（连上平台、等任务、开始跟踪、停船、上报 `$COLTYP` 和避让、
平台对它们的回执、平台拒收），会遇局面有变化时播报一次，例如：

```text
会遇局面：目标 b1：交叉相遇（规则 17），本船为直航船（保向保速，对方不让路时可独自行动）；进入会遇时目标在左舷 112°（左正横区）
会遇解除：b1 交叉（本船直航）（目标已驶过让清或不再跟踪）
避碰紧急处置：与目标净距 85 米，小于碰撞净距 100 米，请求人工接管
```

并每 5 秒一行状态摘要，例如：

```text
状态 | 平台：已连接 | 本船：艏向 99.9° 航速 15.9 节（0411 0.9 秒前） | 任务：跟踪航线，期望艏向 115.7° 航速 15.9 节 | 指令：动力 左舷 66%、右舷 45%，方位角 0° | 避碰：目标 2 条，存在碰撞危险，会遇：b1 交叉（本船让路）、b2 对遇（双方右转），避让中：向右偏出航线 1190 米（改向 55°） | 回执（成功/失败）：COLTYP 1/0、OSBHV 1/0、OSCA 1/0、OSJET 120/0
```

间隔由适配节点参数 `console_status_period` 定（0 为不打印）。终端里其他节点的英文日志很多，可以只看这些行。

完整状态另开一个终端（`start_ccs.bash` 默认用 ROS 域 45、只走本机回环，终端里已经设了 `ROS_DOMAIN_ID`、`ROS_LOCALHOST_ONLY`
时沿用已设的值；观察终端必须与它一致，否则什么都看不到）：

```bash
source /opt/ros/humble/setup.bash && source ~/usv_ccs_sim_20261028/install/setup.bash
export ROS_DOMAIN_ID=45 ROS_LOCALHOST_ONLY=1
ros2 topic echo /wamv/ccs/status
```

`/wamv/ccs/status` 每秒一条 JSON：`connected` 是否连上平台，`odom_age` 本船状态多久没更新（秒），
`orders` 最近的舵令车钟（还没收到任务时是 `waiting_for_task: true`），`avoidance` 避让阶段和最近的上报，
`replies` 各类回执的成功/失败次数，`reply_log` 回执日志路径，`reply_errors`、`last_error` 平台拒收的报文。

## 常见问题

| 现象 | 原因与处理 |
|---|---|
| `build_ccs.bash` 报路径有非 ASCII 字符 | 包放在了中文路径下，按第一步复制到 `~/` 再构建 |
| 连不上平台（connection refused） | 平台没在 13145 监听，或平台机器防火墙没放行 |
| 连上平台了船不动、不发 `$OSJET` | 正常：还没收到航线任务（0211）。status 里 `orders.waiting_for_task` 为 true；状态行显示"本船：未收到 0411"时是后端还没发本船数据 |
| 提示 `收到平台 @SCINFO：握手和场景数据由其他系统负责，本节点不处理` | 正常：平台把握手报文也发到了本连接，按分工不处理，每种只提示一次 |
| 回执日志里 `$OSJET` 一直失败（如 `ERR_FIELD`） | 平台不接受这条控制，记下错误码与平台方核对格式；终端每 5 秒提示一次 |
| 代价地图打印 `Timed out waiting for transform` | 收到第一包 0411 之前都会这样，正常 |
| `ros2 topic echo` 什么都没有 | 观察终端的 `ROS_DOMAIN_ID`、`ROS_LOCALHOST_ONLY` 与导航栈不一致 |
| 一开场就一直"紧急处置，请求人工接管"，船沿原航线直开 | 找不到能在安全会遇距离外通过的机动。最常见是航线太短：避让后要在**下一个航点之前**回到航线，0.2 海里时偏出加回归就要约 1 千米航线，0.5 海里时要两三千米；中间的航点即使在同一条直线上也算。测会遇场景时把航线画成一条够长的直线（越过预计会遇点两三千米以上）、中间不放航点，目标开在安全会遇距离几倍以外 |
| 目标已经很近时状态显示"紧迫局面"并请求人工接管 | 目标已进入安全会遇距离，任何机动都保不住这个距离，按设计请求人工接管；目标驶过让清后自动解除 |
| 本船航速、艏向突然跳变（例如航速一下变成几十节、艏向每秒变十几度） | 多半是平台或后端给的本船数据出了问题（本系统发的舵令车钟做不出这种变化）；先查平台那边，再重开场景 |
| 平台对 `$OSCA`、`$OSBHV` 回 `ERR_NA` | 对端不支持避让上报（简化测试工具常见），不影响舵令车钟 |
| 中继报"未找到 LaDDS.dll" | SDK 没放进 `local\ladds\`，见"运行环境" |

## 改参数

- 适配节点：`src/core/communication_module/usv_ccs_bridge/config/ccs_bridge.yaml`，每个键都有注释，含义见
  `usv_ccs_bridge/bridge_node.py` 的 `PARAMETERS`。常改的：`controller`（`ccs` 交付的救援艇控制器，默认；`ladrc` 艏向环
  换成带扩张状态观测器的线性 ADRC；`simple` 简化版）、`jet_allocation`（`differential` 交付的推力分配：左右动力差、
  方位角 0，默认；`nozzle` 两台同令、喷口偏转）、`wait_for_task`、`require_scenario_start`、`waypoint_radius`
  （航点到达半径，决定转角）、`default_speed_knots`、`console_status_period`（终端中文状态摘要的间隔，秒；0 为不打印）。
- 导航与避碰：`usv_ccs_bridge/config/navigation_overrides.yaml`（船体尺寸、最大航速、转艏率、代价地图，以及
  `planner.collision_avoidance` 段的避碰参数）。
- 改包里的 YAML 后重新 `bash scripts/build_ccs.bash`；只改适配节点参数时也可以复制一份改好后用 `--bridge-params` 指定，不用重建。

## 动态避碰

决策里的动态避碰（`collision_avoidance` 包）默认打开：0141 目标转成目标列表，按多模式预测和 GB/T 46851 判会遇局面、
让路/直航责任和风险等级，用速度障碍预筛 + 预测型动态窗口选一条"转出 → 平行航线 → 驶过让清后转回"的机动，再经规则
硬约束和独立安全复核。CCS 里的接法和参数（按海里、分钟量级放大）见 `docs/ccs-platform.md` 的"动态避碰"一节；算法本身见
`docs/dynamic-collision-avoidance.md`。后者第 6、8 节里的 Gazebo 仿真、蒙特卡洛脚本属于完整仓库，本包里没有。

## 运行源码测试（可选）

```bash
cd ~/usv_ccs_sim_20261028
source /opt/ros/humble/setup.bash && source install/setup.bash
export ROS_DOMAIN_ID=194 ROS_LOCALHOST_ONLY=1
python3 -m pytest -q
```

本机实测 1611 项通过、14 项跳过（跳过的要用完整仓库里的仿真世界、海图、验证脚本，或只在 Windows 上运行）。
不 `source install/setup.bash` 也能跑，但 ROS 相关的测试会跳过，跳过不算通过。

## 验证情况与限制

- 2026-10-26 在本机按"新电脑"的条件验证过本包：WSL Ubuntu 22.04，干净环境，只加载 `/opt/ros/humble`。
  全新构建 13 个包约 50 秒；源码测试结果见上；仿冒平台 1 倍速跑第二步的场景，结果见上，运行的节点只加载了本包的安装区。
- 没有接过真实 CCS 平台和后端。与现场测试工具联调时握手通过，但对方对当时的舵令 `$OSRUD` 回过 `ERR_FIELD`；
  现在按平台新的 waterjet 控制发 `$OSJET,<左动力>,<左方位角>,0,<右动力>,<右方位角>,0`，还没在对方那边试过。
- 握手归其他系统之后，`$COLTYP` 改为决策判出新会遇时发、只报进了会遇判定的目标、编号取 0141 的批号；平台是否认这种发法、
  `$OSJET` 回执是不是 `@OSJET,<成功>,<错误码>`，都还要和平台方核对。平台不给速度表，车钟按 100% = 38 节线性兜底。
- 救助艇的总推力、喷口力臂是估算值，控制器增益是在仿冒平台的简化船模上调的；到平台上先看 `/wamv/ccs/status` 和平台回传的实际动力、舵角再调。
- 默认的差速分配要求平台按两台动力分别出力、推力差能转艏；平台若基本不响应推力差（船转不动），改回 `jet_allocation: "nozzle"`。
  急转时一台会倒车（动力为负）。
- 动态避碰在航线转向点附近放不下改向时，只能沿航线降速。
- 其余未完成项见 `docs/ccs-platform.md` 的"还没做"。该文档和避碰文档是开发记录，其中提到的工作树路径、
  `build_ladds_route.bash` 等属于完整仓库；在本包里构建、启动以本说明为准。
