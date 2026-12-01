# LaDDS 0211 多航点快速联调

## 结论

一条 `0211` 报文中的 `points` 是完整有序航路。系统先原子校验全部点，再按原顺序执行；每个中间点都必须由实际里程计轨迹进入半径 `1.5 m` 的圆，最终点还必须满足距目标不超过 `1.5 m`、平面速度不超过 `0.25 m/s`。整条航路完成后才发布一次 `0052`。

每个点的 `speed` 单位为节，表示“当前位置或前一点进入本点”的航段速度。规划器可为转弯和最终停车提前减速，因此该值不是航点处的瞬时保速保证。`4 kn = 2.0577777778 m/s`，多航点仿真 profile 的速度上限为 `2.1 m/s`。

## 1. 构建到仓库工作区

在 Ubuntu 的仓库根目录执行。新机器先做一次全量构建（见仓库 README），之后只重编航路相关的包：

```bash
bash scripts/build_ladds_route.bash
```

只改了桥接时不要重编整条导航链，只选这一个包：

```bash
bash scripts/build_ladds_route.bash --packages usv_ladds_bridge
```

默认构建以下 10 个包：`common`、`controller`、`path_planner`、`path_processor`、`trajectory_planner`、`usv_navigation_interfaces`、`usv_navigation`、`usv_decision`、`usv_control`、`usv_ladds_bridge`。本机有基线安装区 `~/.local/share/usv_ros_motion_planning/base/install` 时先加载它，没有就直接在仓库自己的 `install/` 上增量构建；产物在仓库的 `build/`、`log/`、`install/`。

输出目录已存在时执行标准的 colcon 增量构建，不删除旧结果。可通过 `--base-install` 选择其它基线；旧的 `--source`、`--output-root` 已移除，不再使用 `/tmp` 独立 overlay。

## 2. 放好 LaDDS SDK

本分支不再有 Windows 中继：桥在 Ubuntu 上直接加载 Linux 版 LaDDS SDK 2.0.2。把厂商给的 `LaDDS2.0.2-ubuntu22-x64` 里的 `include/`、`lib/` 放到仓库 `local/ladds/`，确认：

```bash
file -L local/ladds/lib/libLaDDS.so    # 应为 ELF 64-bit LSB shared object, x86-64
```

若显示 `ASCII text`，是符号链接在拷贝中变成了文本，进 `local/ladds/lib` 执行 `ln -sf libLaDDS.so.2.0.2 libLaDDS.so`。SDK 放在别处时，启动脚本加 `--library FILE`，或设环境变量 `LADDS_LIBRARY_PATH`。

话题都写在安装区的 `route.yaml` 里（DDS 域 `1`，接收 `0211`/`0331`/`0332`/`0235`/`0221`/`0212`/`0254`/`0411`/`0141`，发送 `0001`/`0052`/`0051`/`0053`/`0054`/`0234`/`0236`/`0237`/`0238`/`0255`/`0411`/`0141`/`0612`/`0012` 和 CCS 的 `COLTYP`/`OSBHV`/`OSCA`/`OSJET`；`0254`/`0255` 是回航时的完整航路查询与当前航段回执，见[桥 README](../src/core/communication_module/usv_ladds_bridge/README.md#0254-完整航路--0255-当前航段)），桥启动时一次登记。改话题就改 `route.yaml` 再重新构建。LaDDS 使用 DDS 域 `1`；ROS 仿真、适配器和观察终端使用 ROS 域 `42`。两者是不同中间件的独立域号，无需相等。

本机与上位机、前端不在同一网段，或本机有多块网卡时，在 `route.yaml` 的 `usv_ladds_rx` 下设 `bind_ip` 为与联调网络同网段的本机 IP。

## 3. 启动仿真和航路适配器

如果旧的仿真和适配器仍在运行，先分别回到原来的两个终端按 `Ctrl+C`，等待它们正常退出，再启动下面的新入口。这样可避免 ROS 域 `42` 中出现同名节点，也可避免新消息接口与旧 overlay 混用。不要用新的终端批量结束进程。

仿真终端：

```bash
cd ~/usv_ros_motion_planning-ros2-humble    # 仓库根目录，按实际位置
export ROS_DOMAIN_ID=42
export ROS_LOCALHOST_ONLY=1
export GAZEBO_MASTER_URI=http://127.0.0.1:11347
bash scripts/start_ladds_route_sim.bash --headless false
```

该 wrapper 复用现有普通导航主 launch 和单航段仿真 profile，本机有基线安装区 `~/.local/share/usv_ros_motion_planning/base/install` 时先加载它，再加载仓库自己的 `install/`，并以 `localization_odom_topic:=odom_gt` 启动：仿真真值发到 `/otter/odom_gt`，由 `usv_ladds_tx` 编成 0411、`usv_ladds_radar` 结合激光雷达编成 0141，`usv_ladds_rx` 再解出 `/otter/odom` 供决策和航控使用，因此导航需要适配器同时运行。它保留 `ocean` 的地图、障碍和艇初始位姿 `(23,-10)`，只在运行时副本中使用 WGS84/ENU 原点 `(30.5453,114.392931)`。

适配器终端使用同一个 ROS 域：

```bash
cd ~/usv_ros_motion_planning-ros2-humble
export ROS_DOMAIN_ID=42
export ROS_LOCALHOST_ONLY=1
bash scripts/start_ladds_route.bash    # SDK 不在 local/ladds 时加 --library FILE
```

启动后先打印 `LaDDS SDK: .../libLaDDS.so.2.0.2`，桥日志有 `LaDDS bridge started (rx; native SDK 2.0.2 ...)`。

安装区内 launch 文件为 `route.launch.py`。`ros2 node list` 里是 `usv_ladds_rx`、`usv_ladds_tx`、`usv_ladds_route`、`usv_ladds_radar`。`usv_ladds_route` 会把完整 `points` 数组提交到 `NavigateRoute`，并非只取首点。`usv_ladds_radar` 随桥启动，把激光雷达扫描编成 0141。旧入口 `start_ladds_single_leg.bash` / `single_leg.launch.py` 仍转发到本脚本。

观察终端也必须显式使用相同 ROS 环境：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash    # 仓库根目录下；有基线安装区时先 source 它
export ROS_DOMAIN_ID=42
export ROS_LOCALHOST_ONLY=1
ros2 topic echo /ladds/task_status
```

另开一个同环境终端可观察 `/otter/navigation_status`。如果任一终端继承了 `ROS_LOCALHOST_ONLY=0`，wrapper 会尊重这个显式值；联调时应像上面一样统一显式设为 `1`。

### 用 WAM-V 联调（含 0212 矢量平移靠离泊）

两个终端都加 `--robot wamv`，其余与上面相同：

```bash
bash scripts/start_ladds_route_sim.bash --headless false --robot wamv
bash scripts/start_ladds_route.bash --robot wamv
```

- 仿真端改用安装区 `robots/wamv/` 下的船模和控制器配置（Otter 用的是本 profile 的 `ladds_single_leg_dynamics.yaml`），话题和坐标系都在 `/wamv` 下。
- 桥端把安装区 `route.yaml` 复制到临时目录，只把 `/otter` 话题和 `otter/` 坐标系换成 `/wamv`、`wamv/`，其余参数相同；退出时删除。
- 两端的 `--robot` 必须一致，否则导航收不到 `/wamv/odom`，桥也收不到推力和心跳。
- 靠离泊的 0212 字段、泊前点和样例见 [WAM-V 矢量平移靠离泊](wamv-berthing.md)。0212 必须带 `travelId`，否则被拒收（协议原文的 0212 没有这个字段）。
- 0411 发出时带东向、北向速度（见 [0411 本船导航](ladds-0411-quickstart.md#0411-json)），但桥解 `/wamv/odom` 时只用 `speed`，横向速度恒为 0，横移时这个航速被当成纵向速度。靠泊仍能完成，但精度不如直接用仿真真值。
- 靠泊准备段检查不通过（`BERTH_FAILED`）时只在 `/ladds/task_status` 上报 `ABORTED`，不会经 LaDDS 回报上位机。

## 4. 0211 报文

支持带 `head`/`content` 的完整报文，也支持直接发送 `content` 对象。核心约束如下：

- `travelId`、`taskType`、`count` 和每个 `type` 必须是 JSON 整数，不能写成浮点数或布尔值；`taskType` 必须为 `16`。
- `count` 范围为 `1..255`，必须与 `points` 数组长度相等。
- 每一点必须包含 `type: 1`、WGS84 `latitude`、`longitude` 和正数 `speed`。
- 当前仅支持无区域和无守卫约束：`areasCount` 省略或为 `0`，`areas` 省略、`null` 或空数组；`guardingHeading`、`guardingRadius` 省略或为 `null`。
- 任一后续点非法会拒绝整包，不执行前面的合法点。

下面三点从默认艇初始位置 `(23,-10)` 出发，已在默认 Gazebo 场景中完成整条航路实测。本轮验证使用现有 ADRC 配置，最终导航状态中的 `controller` 为 `adrc`。

| 序号 | ENU `(x,y)` m | 纬度 | 经度 | 入点航段速度 |
|---:|---:|---:|---:|---:|
| 1 | `(35,-10)` | `30.545209796997472` | `114.39329575621676` | `2 kn` |
| 2 | `(35,2)` | `30.54531803998755` | `114.39329575662137` | `4 kn` |
| 3 | `(47,2)` | `30.545318039577303` | `114.39342081603291` | `2 kn` |

示例报文：

```json
{
  "head": {
    "packageSeq": 1,
    "packageType": 0,
    "sendPlatform": 1000,
    "recvPlatform": 1001,
    "time": "2026-09-15 00:00:00.000"
  },
  "content": {
    "travelId": 60,
    "taskType": 16,
    "count": 3,
    "points": [
      {"type": 1, "latitude": 30.545209796997472, "longitude": 114.39329575621676, "speed": 2},
      {"type": 1, "latitude": 30.54531803998755, "longitude": 114.39329575662137, "speed": 4},
      {"type": 1, "latitude": 30.545318039577303, "longitude": 114.39342081603291, "speed": 2}
    ],
    "guardingRadius": null,
    "guardingHeading": null,
    "areasCount": 0,
    "areas": []
  }
}
```

同一报文也保存在 [`docs/examples/ladds-0211-three-waypoint.json`](examples/ladds-0211-three-waypoint.json)，可直接复制到发送工具。这是以默认初始位置为起点的实测路线；如果艇已经移动，应从实际位置重新检查和规划航路，不能假设它仍在 `(23,-10)`。

## 5. 执行与反馈语义

在工具中关闭定时或循环发送，每次执行只发送一包 `0211`。每次收到合法 `0211` 都代表一次新执行：即使 `travelId` 和全部内容相同，也会取消当前执行并从头重新执行该航路。`travelId` 是航线编号，可以复用；内部执行使用新的随机请求 ID。

中间点进入 1.5 m 圆后继续下一点，不要求低速停车。最终点同时满足位置和速度条件后，工具订阅的 `0052` 才收到。业务字段在 `content` 里，外层另有 `head`：

```json
{
  "head": {
    "packageSeq": 1,
    "packageType": 0,
    "recvPlatform": 1001,
    "sendPlatform": 1000,
    "time": "2026-09-01 09:48:43.950"
  },
  "content": {"travelId": 60, "taskFinish": 1}
}
```

被新 `0211` 替换、取消、模块重启、时钟重置、无路或超时均不会发送成功 `0052`。协议当前没有定义失败 DDS 报文，应从 `/ladds/task_status` 和 `/otter/navigation_status` 查看原因及 `waypoint_index`、`passed_waypoints`。

执行中另发 `0053` 任务执行情况，`content` 为 `{"travelId": 60, "taskIndex": N}`：`travelId` 取自本次 `0211`，`taskIndex` 取决策确认的 `waypoint_index`。
决策受理后每秒发一次当前值（协议 1103 版的要求），开始是 `0`（尚未到达第一个点），每进入一个必经点圆后递增（递增时立即多发一次）；最终点到达（类型 80 为进入值守）时发 `count`，并先于 `0052` 发出。
导航状态约 1 Hz，故最多滞后约 1 s，过点过快时序号可能跳变。被替换、取消或 0332 刹停的执行不再发 0053；`0212` 靠离泊不发 0053。
ROS 侧可 `ros2 topic echo /ladds/progress_tx` 查看裸 JSON，LaDDS 工具订阅主题 `0053` 查看带 `head` 的报文。
