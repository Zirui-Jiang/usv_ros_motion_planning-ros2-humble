# WAM-V 矢量平移靠离泊

WAM-V 用两台艉部全回转桨合成横向力，保持艏向整体横移进出泊位。本文说明流程、怎么启动和下发、状态怎么看，以及目前的限制。只有能产生横向力的船模（`dynamics.type` 为 `Azimuth` 或 `Omni`）支持；Otter 会拒绝。

泊位在 `ocean` 世界里：靠船面 y = 10，两侧凸堤围出宽 8 米、进深 6.5 米、开口朝南的泊位槽，中心 x = 65。下文例子用的坐标：

| 点 | 地图坐标 | 说明 |
| --- | --- | --- |
| 靠好船位 | (65, 8.25)，艏向 0 | 左舷靠，船边离靠船面 0.5 米 |
| 泊前点 / 离泊点 | (65, -5) | 泊位正南 13.25 米，槽口外。为什么取这么远见“泊前点怎么选” |

## 流程

**靠泊**（`BERTH`）对外是同一个任务，内部分三段：

1. 航渡（`APPROACH`）：按普通导航（全局搜索 + LOS，`NAVIGATE`）开到泊前点。船进到泊前点周围 40 米以内时，代价地图自动切到细格。
2. 准备（`PREPARE`）：到点后零推力等细代价地图就位，然后检查“原地转艏 + 平移折线”的整段船体扫掠（每侧加 0.1 米）有没有碰到障碍。地图通常已经切好，这一段只有一瞬间。
3. 平移（`TRANSLATE`）：
   - `ALIGN`：原地转到泊位艏向，与岸壁平行。
   - `MOVE`：保持艏向，先移到泊前点，再横移进槽。巡航 0.3 米/秒，最后 2 米降到 0.1 米/秒。
   - `SETTLE`：位置误差 ≤ 0.10 米、艏向误差 ≤ 2°、航速 ≤ 0.03 米/秒，连续 2 秒后任务完成。

完成后推力归零，状态为 `GOAL_REACHED`，代价地图切回航路配置。**不锁船**，之后船只靠阻尼停着。

**离泊**（`UNBERTH`）没有航渡段：要求船就在泊位点 1 米以内。受理后立即切细代价地图，等它就位、扫掠检查通过，再保持艏向横移到离泊点。停稳后同样推力归零、`GOAL_REACHED`、切回航路配置，之后可以直接发普通导航目标出航。

准备阶段的检查不通过，或者 15 秒内等不到细代价地图，任务以 `BERTH_FAILED` 结束，不会开始平移。平移过程中航控每拍还会筛查当前船体和滑行尾迹。

## 启动

与普通仿真相同，不需要另外指定代价地图：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch sim_env main.launch.py robot_type:=wamv world:=ocean headless:=true
```

改了 YAML、世界或接口后要先重新构建。本功能新增了服务 `Berth.srv`，`usv_navigation_interfaces`、决策、航控、感知和桥都要重建。

## 下发

服务是 `/wamv/navigation/berth`（`usv_navigation_interfaces/srv/Berth`）。

靠泊：

```bash
ros2 service call /wamv/navigation/berth usv_navigation_interfaces/srv/Berth \
  "{request_id: berth-001, header: {frame_id: wamv/map}, operation: 1,
    berth: {x: 65.0, y: 8.25, theta: 0.0}, approach: {x: 65.0, y: -5.0}, desired_speed_mps: 1.0}"
```

离泊：

```bash
ros2 service call /wamv/navigation/berth usv_navigation_interfaces/srv/Berth \
  "{request_id: unberth-001, header: {frame_id: wamv/map}, operation: 2,
    berth: {x: 65.0, y: 8.25, theta: 0.0}, approach: {x: 65.0, y: -5.0}, desired_speed_mps: 0.0}"
```

字段：

| 字段 | 含义 |
| --- | --- |
| `operation` | 1 靠泊，2 离泊 |
| `berth` | 靠好时的船位；`theta` 是 ROS yaw（弧度，正东为 0，逆时针为正），平移全程保持这个艏向 |
| `approach` | 靠泊时的泊前点，离泊时的离泊点；只用 x、y |
| `desired_speed_mps` | 靠泊航渡段航速，须为正且不超过 `velocity_max`；离泊不用，填 0 |
| `request_id` | 同一个号重复调用是幂等的；同号不同参数会被拒绝 |

会被直接拒绝的情况：船模没有横向力；已有任务在执行（`BUSY`，先 `cancel_navigation`）；泊位与泊前点相距不到 0.5 米或超过 30 米；离泊时船不在泊位点 1 米以内。

取消用 `/wamv/cancel_navigation`，主动刹停（0331）也会打断靠离泊；之后任务不会自行恢复，代价地图切回航路配置。

## 看状态

```bash
ros2 topic echo /wamv/navigation_status
```

JSON 里与靠离泊有关的字段：

| 字段 | 取值 |
| --- | --- |
| `state` | 航渡段 `NAVIGATING`；准备段 `WAITING_BERTH_MAP`；平移段 `TRANSLATING`；完成 `GOAL_REACHED`；准备段检查不通过或等不到细地图 `BERTH_FAILED` |
| `reason` | 平移段是阶段名 `ALIGN` / `MOVE` / `SETTLE`；`BERTH_FAILED` 时是原因 |
| `motion_mode` | `NAVIGATE` 或 `TRANSLATE` |
| `berth` | `operation`、`phase`（`APPROACH` / `PREPARE` / `TRANSLATE`）、`berth`、`approach`；没有靠离泊任务时为 null |
| `costmap_profile` | 决策当前请求的代价地图档位：`route` 或 `berth` |
| `task_id` / `current_task_id` | 每换一段内部任务号加 1，对外的 `task_id` 不变 |

平移被安全筛查拦下时状态是 `TRANSLATE_BRAKING`（换成制动）或 `TRANSLATE_BLOCKED`（停推），当前船体压到障碍格时是 `CURRENT_FOOTPRINT_BLOCKED`。出现这些状态时船停在原地等，需要人工取消。

RViz 里平移折线显示在 `global_path` 上。

## 代价地图自动切换

WAM-V 平时用的航路档代价地图是 0.5 米一格、窗口 400 米（2026-10-15 之前是 5 米一格、窗口 8500 米，宽 8 米的泊位槽在里面整个是障碍；改动原因见[远距离规划](long-range-planning.md)）。0.5 米仍比平移要求的 `translation_max_resolution`（0.25 米）粗，靠离泊期间自动换成细格，任务结束换回来：

| 档位 | 用在 | 分辨率 | 窗口边长 | 取自 |
| --- | --- | --- | --- | --- |
| `route` | 航路、普通导航，以及没有任务时 | 0.5 米 | 400 米 | `global_costmap_params_wamv.yaml` |
| `berth` | 靠离泊 | 0.1 米 | 100 米 | `global_costmap_params_wamv_berth.yaml` |

切换规则（状态机在决策节点里）：

- 没有靠离泊任务：`route`。
- 靠泊任务：船进到泊前点周围 `berth_costmap_switch_distance`（40 米）以内时切到 `berth`，之后保持到任务结束。
- 离泊任务：受理后立即切到 `berth`。
- 任务结束（完成、失败、取消、刹停、模块重启）：切回 `route`。

分工：

- 决策只在 `navigation/costmap_profile` 话题上发布想要的档位。决策重启后先发 `route`。
- 感知的监控节点收到后，把那一档的 `resolution`、`width`、`height` 一次设到 Nav2 代价地图节点上。仿真里切换后 0.3～1 秒内新地图就发出来，感知会话不变，不会被当成感知重启。
- 两个档位的数值由感知 launch 从两份 YAML 里读出。运行中只改这三项，靠泊 YAML 里其他与航路 YAML 不同的键不会生效（启动日志会提示）。
- 决策不会在刚切过来的地图上做检查：要连续收到 3 张细格地图、分辨率不粗于 `translation_max_resolution`（0.25 米）才开始平移。

相关参数在 `dynamics_wamv.yaml` 的 `navigation` 段：`berth_costmap_switch_distance`、`translation_max_resolution`、`berth_map_timeout`、`translation_start_tolerance`。

几点说明：

- **分辨率取 0.1 米的原因。** 靠好时船边离靠船面 0.5 米。墙格最坏占到靠船面内侧一格；再扣掉航控筛查每侧 0.1 米余量、2° 艏向误差在艏艉带出的 0.1 米、0.1 米位置误差，0.25 米一格就通不过了（`src/sim_env/test/test_ocean_berth.py` 里有这项检查）。把靠好位置往外挪 10 厘米，就可以改用 0.25 米一格。
- **切换距离要小于细格窗口的一半。** 细格窗口以艇为中心、边长 100 米，泊前点落在窗口内，贴近泊位的那段航渡才能整段在细格上搜索和复核；40 米留了余量。
- **没有靠泊档的船型不切换。** Otter 没有 `_berth` 那份 YAML。感知 launch 的 `berth_costmap_config` 参数可以换成别的文件，给空串则关闭切换；通过 `main.launch.py` 启动时这个参数不转发，用的是默认文件。
- **仍然可以手动指定。** 启动时加 `costmap_config:=…/global_costmap_params_wamv_berth.yaml`，全程都是细格，状态机不再切换。这时下发靠泊前泊前点要在艇周围约 45 米以内（这是地图外目标会报越界时的限制；2026-10-15 起地图外目标改经规划窗口接续，这条限制按设计不再需要，但没有在仿真里复验）。
- **细格上的规划开销。** A* 直接在代价地图格子上搜。本机实测 43 米直线 0.4 秒；目标到不了时会展开到 50 万格的上限、耗 4～5 秒后报超时，而不是判定无路。细格只在泊位附近短时间使用，影响有限。

## 泊前点怎么选

泊前点（离泊点）要同时满足两张地图：

- 在细格上：到泊位的平移折线和原地转艏都不碰障碍。
- 在航路档上：船体以任意艏向都不压到障碍格。离泊完成后地图切回航路档，船要从这里用普通导航开走。

泊前点 (65, -5) 是航路档还是 5 米一格时选的。ocean 泊位的凸堤南端在 y = 3.5，5 米一格的格线在 5 米的整数倍上，粗格会把 y 0～5 整行连同槽口正下方都标成障碍。泊前点取 (65, -5) 时船体转到任何艏向都在 y < 0 一侧；(65, -0.75) 在细格上可以用，但切回粗格后船体压着障碍格，下一个普通导航任务起不了步。航路档改成 0.5 米后，`test_ocean_berth.py` 按航路档的实际分辨率检查 (65, -5)，仍然满足；泊前点没有重新选。

## 控制器

平移控制器是 `controller/translation_controller.py`。交付的 0914/0924 控制器里没有现成的平移功能，它用交付的三个内环组装：

| 轴 | 内环 | 输入 |
| --- | --- | --- |
| 艏向 | 0914 艏向控制器（`ADRCController`） | 泊位艏向 |
| 横向 | 0924 横向控制器（`LateralController`） | 参考点相对船的横向偏差 |
| 纵向 | 0914 航速 PI（`PIController`） | 参考点纵向速度 + 0.24 × 纵向位置偏差 |

三个需求仍由 `thruster_output.py` 分给两台桨。纯横移时两台桨外八约 23.4°、一正推一倒推；横向力换向只翻转转速符号，桨角不动。

参数在 `controller_params_wamv.yaml` 的 `translation_controller` 段，内环增益沿用值守和横向环已调好的值。纵向力、横向力限幅各 100 牛，力矩限幅 150 牛·米：三者同时到顶时单桨合力 238.6 牛，不超过 250 牛。这些参数不是热参数，改完要重启。

## LaDDS 0212

航路适配器收到的 0212 里，给了 `berthCenterLat`、`berthCenterLon` 时走靠离泊服务（靠泊还必须给 `berthHeading`；离泊不给泊位中心的情况见下面“注意”），对应关系：

| 0212 字段 | 用作 |
| --- | --- |
| `outBerthLat` / `outBerthLon` | 泊前点（靠泊）或离泊点（离泊） |
| `berthCenterLat` / `berthCenterLon` | 靠好时的船心 |
| `berthHeading` | 靠好时的艏向（协议原文"靠泊艏向"），真北顺时针度，90 是正东。靠泊必填。离泊时是到离泊点后要转到的艏向，可不填（不转） |
| `berthSpeed` | 靠泊航渡段航速，节 |
| `taskType` | 2 或 4 靠泊，1 或 3 离泊 |

完成后回 `0052`：靠泊 `taskFinish: 4`，离泊 `taskFinish: 3`。样例见 [`examples/ladds-0212-vector-berth.json`](examples/ladds-0212-vector-berth.json)（经纬度按航路适配器的默认原点换算自上面的泊位坐标）。

注意：

- 协议原文（东湖协议整理，不在仓库里）只写了 `berthCenter` "泊位中心点"、`berthHeading` "靠泊艏向"（0.1 度）、`berthDir` "靠泊方向"（0 左侧、1 右侧），没说 `berthCenter` 是船心还是泊位几何中心，这一点联调前要和上位机确认。
- `outBerth` 要按“泊前点怎么选”来给，离泊位太近的点切回航路档后可能走不掉。
- 离泊先保持船开始平移时的实际艏向平移到离泊点（船本来就靠在泊位上，在泊位里转艏可能碰码头），到点后再原地转到 `berthHeading`：决策换一个内部任务号，以离泊点为唯一折线点、以 `berthHeading` 为艏向再做一段平移（状态里 `berth.phase` 为 `TURN`），平移控制器先定住位置转艏（`ALIGN`），转完停稳才回 0052。离泊服务请求里的 `berth.theta` 就是这个离泊后的艏向，与船的艏向相差不超过 `translation_controller.heading_tolerance_deg`（2 度）时不转。`berthHeading` 可以不给：航路适配器订阅 `<namespace>/odom`，把船的当前艏向填进去，到点不转。
- `berthCenterLat`、`berthCenterLon` 都为 null 的离泊（`taskType` 1/3）以船收到报文时的位置为泊位平移离泊：航路适配器订阅 `<namespace>/odom`，离泊点离船 0.5～30 米时把泊位填成船位；超出范围或 2 秒内没有船位时退回单点航路并告警。靠泊不给泊位中心时仍按单点航路。给了泊位中心却缺另一项，或靠泊缺艏向，会被拒收。
- `berthDir`、`berthType`、`berthLength`、`berthWidth` 没有使用，有值时给告警。
- 按矢量平移执行的 0212 发给 Otter 会被决策拒绝（没有横向力），不会退回单点航路。
- 用 WAM-V 联调时，`start_ladds_route_sim.bash` 和 `start_ladds_route.bash` 都加 `--robot wamv`（见 [LaDDS 多航点快速联调](ladds-multi-waypoint-quickstart.md)）。`start_ladds_all.bash` 和分容器脚本仍只按 Otter 写。
- 0411 没有横向速度，桥解出的 odom 横向速度恒为 0，横移时航速被当成纵向速度，航控的纵向环会去纠正一个不存在的前后运动。经 0411 联调时靠泊仍能完成，终点误差比直接用仿真真值大。

## 限制

- 靠好后推力归零、不锁船。仿真里 20 秒漂了 1～2 厘米；有风浪流时会漂走。
- 航路档为 5 米一格时，靠好后船在粗格上是“压着障碍”的，只能发离泊，发普通导航目标起不了步。航路档改为 0.5 米后船体按几何不再压障碍格，但从泊位里直接发普通导航没有验证过，仍应先发离泊。
- 靠泊中途失败或被取消、船停在槽里时也是这样：发一次离泊（`berth` 填船当前的位置）把船移出来。
- 只验证了 ocean 世界这一个泊位、左舷靠、从默认出生点出发的情况。
- 横向没有主动制动，安全筛查的滑行尾迹靠船体阻尼衰减；贴岸段的 0.1 米/秒是按这个留的。
- 平移折线的转角处参考点不减速。航渡段到点判定是 1.5 米，所以入口到泊前点最多有约 1.5 米的斜移，这一段在槽口外。
- 航渡段到点时艏向不定（仿真里出现过冲过点又绕回来、到点时艏向 -135° 的情况），对准阶段会相应变长，那次转了 20 秒。
- 接近终点、推力很小时，两台桨的桨角会有几次大幅变化（此时推力接近零，对船的影响很小）。实船舵机是否接受要另看。
- 本机无界面仿真约为实时的 0.7 倍。

## 仿真记录（2026-10-13，无界面 Gazebo，工作区未提交版本）

### 自动切换代价地图的全流程

用当时的默认配置启动（航路档为 5 米粗格），从出生点 (23, -10) 靠泊到 (65, 8.25, 0)、泊前点 (65, -5)，随后离泊，再用普通导航开到 (35, -10)：

| 项 | 靠泊 | 离泊 |
| --- | --- | --- |
| 结果 | `GOAL_REACHED` | `GOAL_REACHED` |
| 切到细格 | 起航 4 秒后（进入 40 米范围），新地图 0.5 秒后到 | 受理时，新地图 0.4 秒后到 |
| 准备段等待 | 无（地图早已切好） | 约 2 秒 |
| 终点位置误差 | 0.029 米 | 0.029 米 |
| 船体离靠船面最小距离 | 0.454 米 | 0.450 米 |
| 船体离两侧凸堤最小距离 | 1.111 米 | 1.109 米 |
| 安全筛查拦截次数 | 0 | 0 |
| 结束后切回粗格 | 是 | 是 |

离泊后在粗格上的普通导航正常到达（到点判定 1.5 米）。四次切换期间感知和航控的会话都没有变。

这次运行之后还改了一处：准备段发给航控的参考改成非活动的。改之前，离泊的准备段里航控会拿还没切过来的粗格地图检查船体，状态短暂显示 `CURRENT_FOOTPRINT_BLOCKED`（约 2 秒，不影响结果）。改动后的单元测试通过，但全流程仿真的复跑被中途停掉了，还没有补跑。

### 全程细格（手动指定 `costmap_config`）

泊前点 (65, -0.75)，从默认出生点靠泊再离泊：

| 项 | 靠泊 | 离泊 |
| --- | --- | --- |
| 结果 | `GOAL_REACHED` | `GOAL_REACHED` |
| 平移段用时（仿真时间） | 64 秒 | 54 秒 |
| 终点位置误差 | 0.035 米 | 0.027 米 |
| 终点艏向误差 | -0.59° | 0.36° |
| 船体离靠船面最小距离 | 0.438 米 | 0.437 米 |
| 船体离两侧凸堤最小距离 | 1.090 米 | 1.119 米 |
| 安全筛查拦截次数 | 0 | 0 |

靠泊航渡段用时 82 秒。靠泊完成后 20 秒内漂移 0.017 米。

同样在全程细格下经航路适配器跑过一遍：向 `/ladds/berth_rx` 发带泊位位姿的 0212（`taskType` 4，完成后再发 3），适配器用 `navigation_namespace:=/wamv`、`map_frame:=wamv/map` 单独启动，没有接 LaDDS 中继。两次都走通，`/ladds/tx` 上分别收到 `{"travelId": 94, "taskType": 4, "taskFinish": 4}` 和 `{"travelId": 93, "taskType": 3, "taskFinish": 3}`。这一项是在加入自动切换之前跑的，之后没有重跑。
