# 远距离规划：滚动窗口与引导线（设计方案）

状态：第一阶段已提交（`baaf9fa`），验证结果见 3.10，单目标和航路模式都做过仿真；WAM-V 还没做仿真验证，0211 约 4 公里航路的 LaDDS 联调也还没跑。第二阶段见第 4 节：第 1～3 步都已完成，Otter 单目标在 VRX Sydney Regatta 场景的仿真里两个场景都到达了目标（4.10）；第二阶段的航路模式和 WAM-V 还没做仿真。本文的数字来自 2026-10-15 至 10-19 的源码、本机基准测试和仿真，不是验收结论。示意图（图 1～4）距离未按比例。

## 1. 问题

全局规划在一张随船滚动的 Nav2 代价地图上做栅格 A*，地图分辨率处处相同。搜索量和代价地图消息都随"面积 ÷ 分辨率²"增长：

| 配置 | 格数 | 后果 |
|---|---|---|
| 0.5 米/格、400 米窗口（原配置） | 800×800 = 64 万 | 障碍和 3 米膨胀都能体现；目标须在艇周围约 200 米以内 |
| 5 米/格、8500 米窗口（`6ea318d` 起的现配置） | 1700×1700 = 289 万 | 能装下约 4 公里的 0211 航路；障碍按 5 米格标记，膨胀半径小于一格，基本失效 |
| 0.5 米/格、8500 米窗口 | 17000×17000 = 2.89 亿 | 一帧 `costmap_raw` 就有几百 MB，地图本身就建不出来 |

现状还有两处与此相关：

- 目标或航点落在地图外时，A* 直接返回 `start or goal is outside the grid`（`astar_planner.py`）。
- 多航点航路每拍都把后面所有航点搜一遍（`runtime.py` 中 `plan_route_navigation` 的注释"后面的航点这次都搜索"），所以窗口必须盖住整条航路。

代价地图里的障碍只有两个来源：激光（标记距离 20 米），以及 LaDDS 0141 目标画成的障碍栅格（`route.yaml` 中 `obstacle_grid_max_size: 1500.0`，1 米/格）。窗口里绝大部分是"没看见的空水面"。

## 2. 总体思路

**病根不在地图大小，而在假设不一致。** 代价地图配置了 `track_unknown_space: false`，地图里没观测到的格子按可通行处理；地图外的点却被当成非法目标。两者同样是"没有任何信息的水面"。栅格地图不可能无限大，内存和搜索量都按面积增长，但能规划的范围可以没有边界：统一假设"地图外 = 未知 = 开阔水面"，看到障碍后由滚动重规划修正。这是未知环境导航的常规做法，Nav2 规划器的 `allow_unknown`、D* Lite 的自由空间假设都是这个思路。地图回到它本来的含义：已知信息的一块范围，而不是世界的边界。没有障碍信息的地方，直线本来就是最短路。

借鉴地图导航软件"远距离只在粗层上走、细节只在起终点附近展开"的分层做法：

- **近处细搜**：只在随船滚动的细格窗口（0.5 米/格、400 米）里做 A*。
- **远处沿引导线**：窗口外的部分不搜索，沿一条"引导线"走。
- **引导线分两个阶段**：
  - 第一阶段：引导线就是"当前位置/上一航点 → 目标航点"的直线；
  - 第二阶段：有了已知地图（岸线、浅滩、禁航区）后，引导线换成粗格全局图上的 A* 路径，同时把地图放进细格窗口。

```
              400 米细格窗口（随船滚动）
   ┌──────────────────────────────────────┐
   │   ┌──────── 规划窗口（内缩 margin）─────┐   │
   │   │                                │   │
   │   │   船 ●━━━━━━━━━━━━━━━━━━━━━━━━━━━◆ 出口点 ─ ─ ─ ─ ─ ─ ─ ─ ─ ▶ 目标（4 公里外）
   │   │      细格 A*，每拍复核          │   │        引导线（窗口外，不搜索）
   │   └────────────────────────────────┘   │
   └──────────────────────────────────────┘
```

![原来与第一阶段对比](images/long-range-planning/fig1_before_after.png)

第一阶段做完后，第二阶段只是把"直线引导线"换成"粗图 A* 路径"。出口点选择、窗口内复核、路线复用都不用重写。

## 3. 第一阶段：滚动窗口

### 3.1 术语

- **规划窗口**：当前代价地图快照的范围往里缩 `margin` 米。实际内缩量取参数 `navigation.planning_window_margin`，但不小于一格，避免出口点落在 `outline_map` 封住的边框格上；也不大于地图短边的 1/4，保证小地图上窗口不为空。
- **远目标**：在当前地图快照之外的目标或航点（`grid.world_to_map(...) is None`）。只有远目标才走新逻辑。
- **出口点**：引导线第一次离开规划窗口的位置，作为细格 A* 的临时目标。
- **窗口内前缀**：路线在第一次离开规划窗口处截断后的部分，只用于碰撞复核。

### 3.2 新模块 `usv_decision/planning_window.py`

两个与 ROS 无关的纯函数：

`planning_gate(guide, grid, *, margin, threshold, unknown_is_obstacle)`
- `guide`：引导线折线，第一个点是起点。第一阶段只有两个点：起点和目标航点。
- 起点不在规划窗口内时返回 `None`，由调用方决定怎么处理。
- 先取引导线离开规划窗口的交点。这个点可通行时直接用：判定规则与 A* 对终点的规则相同，即 `GridSnapshot.is_blocked(x, y, threshold, unknown_is_obstacle)` 为假。
- 交点被占时，只在"朝向下一个引导线点"的那一两条窗口边上找。按地图分辨率取样，选离交点最近的可通行点。只在朝外的边上找，是为了保证"出口点 → 下一个引导线点"的连线一出发就离开窗口，不会折回窗口内。
- 这些边上都找不到可通行点时返回 `None`。
- 返回 `(x, y, yaw)`，艏向指向下一个引导线点。另外返回该引导线点的下标，供调用方拼接后续引导线。

`window_prefix(path, grid, *, margin)`
- 路线所有点都在地图内时原样返回，所以地图内的目标完全走原有复核。
- 否则在第一次离开规划窗口处截断，截断点作为最后一个点，艏向取该段方向。
- 路线起点不在窗口内时返回 `None`，调用方按"复核不通过"处理。

另有两个小函数：`is_beyond`（点在地图快照外）和 `inside_window`（点在规划窗口内，含边界）。

### 3.3 单目标导航（`plan_navigation`）

目标在地图内时，代码路径完全不变。目标是远目标时：

1. **复用旧路线**：先按原规则修剪旧路线，再把"船位 + 剩余路线"在当前规划窗口边界处截断。用 `path_is_clear_with_inflation_escape` 复核截断后的部分，通过就复用，不搜索，路线改为"窗口内前缀 + 真实目标"。
   - 每拍的截断点随船前移，并作为路点留在路线里，所以出口点之后那段直线会自然变密。"按最近路点修剪"不会一直退回到船身后的旧出口点。
   - 修剪后第一个剩余路点已在窗口外时，截断只会落在船身后的短段上，前方路线无从复核，这种情况直接重新搜索。
2. **复核失败或没有旧路线**：用 `planning_gate` 求出口点，A* 从船位搜到出口点（照常剪枝、重采样），路线为"A* 路径 + 真实目标"。
3. **求不出出口点**：船不在窗口内，或朝外的边全被占，返回 `NO_PATH`，并附说明。
4. 之后的终点处理、LOS 生成、整船扫掠检查都照旧。路线最后一个点就是真实目标，所以：
   - 终点偏差为 0，不会再追加"终点连接"复核；
   - LOS 按真实剩余航程算速度剖面，不会在窗口边界前提前减速；
   - `trajectory.goal` 仍是用户请求的精确坐标，完成判定不变。

效果：开阔水面上 A* 只在开始时搜一次，此后每拍只做一次窗口内复核。窗口滚动时，原来窗口外的直线段逐渐进入窗口并被复核，有障碍才重新搜。

### 3.4 多航点航路（`plan_route_navigation`）

地图内的航点完全照旧。按顺序处理航点时，遇到第一个远航点：

1. 用 `planning_gate([本段起点, 该航点], ...)` 求出口点。
   - 本段起点是船位或上一航点。
   - 求不出出口点时：前面已有航段就保留安全前缀并结束，这正是现有"后段搜不到则保留前缀"的处理；前面没有航段就返回 `NO_PATH`。
2. A* 搜到出口点，航段为"本段起点 + A* 路径 + 出口点 + 该航点"。
   - 碰撞复核和直连剪枝都改用"只验窗口内前缀"的版本，所以开阔水面上这一段会被剪成一条直线。
   - Hybrid A* 的航段是"Hybrid 路径 + 该航点"，出口点的艏向与后续直线方向一致，运动学上是连续的。
3. 这一航段加入路线后就停止，后面的航点这一拍不再处理。消息记为窗口前缀。

航路模式下 A* 本来就每拍重搜，没有缓存，这一点不变。区别只是每拍只搜窗口内的一段（实测不到 1 秒）。远航点的 Hybrid 缓存不参与复用，原因见 3.8。

### 3.5 安全性

航控实际跟踪的只有决策下发的有限时域轨迹，而这条轨迹每一拍都在最新地图上做整船扫掠检查（`footprint_path_is_clear`，轨迹点出地图即判不通过）。窗口外未复核的直线只用作方向参考。

| 量 | 数值 |
|---|---|
| 轨迹时域 `trajectory_time` | 10 秒 |
| Otter `velocity_max` | 10.29 米/秒 → 轨迹最长约 103 米 |
| WAM-V `velocity_max` | 1.5 米/秒 → 约 15 米 |
| 出口点离船（400 米窗口、margin 10 米，沿坐标轴） | 约 190 米；地图 2 Hz 更新，滚动中心最多偏几米，按 185 米算 |
| 航路模式的减速包络 | 路线终点是真实航点而不是出口点，不会对出口点刹车 |

轨迹到不了未复核段。万一参数改得让轨迹伸出窗口，扫掠检查会判不通过，结果是规划失败（停船），不会撞上去。

### 3.6 配置改动

- `global_costmap_params_otter.yaml`、`global_costmap_params_wamv.yaml`：航行档改回 `resolution: 0.5`、`width/height: 400`。WAM-V 的靠泊档 `global_costmap_params_wamv_berth.yaml`（0.1 米）不变。
- 新参数 `navigation.planning_window_margin`，默认 10.0 米：
  - 在 `usv_navigation/configuration.py` 的 `DEFAULTS` 中登记。`navigation.` 下的浮点参数会被统一校验为正数，不需要另写校验。
  - 写进 `common_planner_params.yaml` 的 `navigation:` 段。
  - `usv_mission` 也读这份 YAML，并拒收未知键，所以它的 `DEFAULTS` 里也登记了一行。任务模块只接受这个参数，不使用。
  - 决策和航控加载的是同一份 YAML，航控的"只允许 HOT 键不同"校验不受影响。

### 3.7 不变的部分

- 目标和所有航点都在地图内时，行为与现在完全一致。
- 不改消息和接口：`NavigationReference`、服务、LaDDS 适配器都不动。
- 不改航控、感知节点代码，只改感知的 YAML 配置。
- 航点到达判定（`RouteProgress`，按实际航迹穿越到达盘）、终点完成判定、制动、值守、靠离泊都不变。

### 3.8 已知限制

- 窗口外没有任何障碍信息（现在也只有激光 20 米加 0141）。如果遇到比窗口还宽的障碍，可能进入局部死角，需要第二阶段的粗层才能提前绕开。
- 出口点被占时只沿朝外的窗口边找替代点。如果那条边整段被堵，本拍规划失败；窗口滚动后会再试。
- `hybrid_astar` 在目标仍是远目标时每拍重搜：它的缓存复用要求整条路线都在地图内，并且要求终点精确匹配。默认规划器 `astar` 不受影响。
- 单目标模式下，如果出口点因障碍偏到侧边，出口点处会留一个转折。转折点在约 190 米外，到达前若窗口内复核失败会重搜消除，否则船会先到该点再转向目标。

![第一阶段随航行的变化与弱点](images/long-range-planning/fig2_phase1_over_time.png)

### 3.9 测试计划

新增 `usv_decision/test/test_planning_window.py`（纯算法）：
- 交点可通行时，出口点就是交点，艏向指向目标；
- 交点被占时滑到朝外边上最近的可通行点；朝外边全被占时返回 `None`；
- 目标在对角方向时，两条朝外边都参与；
- 起点在规划窗口外时返回 `None`；小地图上 margin 被限到短边的 1/4；
- `window_prefix`：全在地图内时原样返回；有图外点时在第一次出窗口处截断。

新增 `usv_decision/test/test_runtime_window.py`（纯算法，经 `plan_navigation`）：
- 单目标远目标：`SUCCESS`；路线末点等于目标；`trajectory.goal` 等于目标；轨迹全部在地图内；起步速度不因窗口而降低；
- 第二拍带上旧路线时不搜索（`searched` 为假）；在窗口内的直线段上放障碍后重新搜索并绕开；
- 出口交点被占时路线经过替代出口点；
- 航路模式：远航点只处理到第一个，路线末点是该航点，后续航点不出现；第一个航点就是远航点且出口不可达时返回 `NO_PATH`；
- `hybrid_astar` 的单目标和航路远目标都能 `SUCCESS`。

现有测试：
- 所有地图内目标的用例应原样通过，这是"行为不变"的回归保证；
- `test_launch.py`、`test_launch_modules.py` 里航行档断言 `[5.0, 8500.0, 8500.0]` 改为 `[0.5, 400.0, 400.0]`；
- `test_runtime_route.py::test_unavailable_preview_anchor_keeps_safe_current_prefix` 去掉地图外点 `(150, 10)` 这一组参数。地图外的点不再算不可达，改由 `test_runtime_window.py` 覆盖；被障碍堵住的 `(30, 10)` 那组保留；
- `test_ocean_berth.py` 里原来断言"航路档是 5 米"的离泊点检查，改为按航路档的实际分辨率检查离泊点（两种格线对齐方式、任意艏向都不压障碍）。只在 5 米粗格上成立的两条反例断言删掉了。

2026-10-15 已在 WSL 中跑过：
- 新增两个测试文件共 22 项，全部通过；
- `src/core/decision_module`、`src/core/shared`、任务配置、两份 launch 测试和 `sim_env/test/test_runtime.py`（不含 `*_ros.py`）：683 项通过，1 项失败。失败的 `test_lightweight_support.py::test_ros_support_retains_the_shared_runner_alias` 需要导入 `usv_navigation_interfaces`，只有 source 了安装区才有，与本改动无关。
- `src/sim_env/test/test_ocean_berth.py`：12 项通过。

### 3.10 验证计划

1. WSL 中跑 `path_planner`、`usv_decision`、`usv_navigation`、`usv_perception` 的 pytest。
2. `colcon build --base-paths src` 后跑全量源码回归（`run_distributed_source_tests.bash`），与 2026-10-14 已知的 12 项既有失败对照，确认没有新增失败。
3. 仿真冒烟：`ocean` 世界无头启动，向约 1 公里外发目标，观察：
   - `navigation_status` 保持 `NAVIGATING`；
   - 航速达到巡航速度；
   - `planning_ms` 和 `global_searches` 计数：开阔水面应只搜一次。
4. LaDDS 0211 约 4 公里航路联调：需要 Windows 侧中继和 LaDDS 环境，由用户按 `docs/ladds-multi-waypoint-quickstart.md` 跑。

2026-10-15 的实际结果：

- **构建**：`build_ladds_route.bash --packages usv_navigation usv_decision usv_perception usv_mission` 成功，用时 1 分 16 秒。
- **全量源码回归**（`run_distributed_source_tests.bash`，20 分钟）：2197 项通过，7 项失败，5 项跳过。没有一项失败来自本改动：
  - `test_distributed_install.py::test_real_sourced_install`：审计项 `no_source_pythonpath` 失败。原因是 `build_ladds_route.bash` 叠在基线安装区上构建，属预期。
  - 另外 6 项（`test_vessel_configuration.py` 4 项、`test_launch_modules.py` 和 `test_wamv_assets.py` 各 1 项）都是 WAM-V 推力和阻尼断言。当时工作区里另有一项 WAM-V 推力和阻尼改动只做了一半，测试和 YAML 不一致。按改完后的文件重跑，这三个文件 73 项全部通过。
- **仿真冒烟**（`ocean` 世界无头运行，Otter，`navigate_to` 下发 `(423, -10)`，航速 8.231 m/s 即 16 节，起点 `(23, -10)`）：
  - 108 秒（墙钟）后 `GOAL_REACHED`，终点误差 2.14 米，全程没有进入失败状态。
  - 全局搜索整程只有 1 次，之后 323 拍都只复核窗口内前缀。每拍规划耗时中位 49 ms、p95 110 ms、最大 178 ms。
  - 目标仍在地图外、出口点在窗口边上的那段（x = 190～220），航速为全程最高的 8.08～8.17 m/s，没有在窗口边界前提前减速。剩余航程 170 米以内的减速是原有终点进近剖面。
  - 船在 x = 100～200 之间偏到 y ≈ -13.6，偏离直线约 3.6 米，此后保持在约 -13，到终点附近收回。判断是 16 节下航控的跟踪偏差，与窗口无关，但没有做改动前的对照运行。

2026-10-19 补跑航路模式（主目录 `144420e` 的安装区，`ocean` 世界无头运行，Otter，`navigate_route` 下发三个航点，每点航速 8.231 m/s 即 16 节，到达盘半径 3 米）：

- 出生点取自当时 `user_config.yaml` 里的出生位姿 `(488, -400.41)`。航点 `(323, -10)` → `(323, -260)` → `(573, -260)`，第一段 423 米，三个航点开始时都在地图外。
- 三个航点依次通过，181 秒（墙钟）后 `GOAL_REACHED`，终点误差 1.13 米，全程没有进入失败状态。
- 第一段航点仍在 180～240 米外、地图外时，航速已到 8.16～8.21 m/s，没有在窗口边界前提前减速。
- 航路模式每拍都重搜（第一阶段没改这一点），共 727 次；每拍规划耗时中位 71 ms、p95 429 ms、最大 526 ms。
- 与窗口无关的现象：
  - 每个转角前约 110 米开始减速，到转角时降到 1～3 m/s。这是原有的转角限速和 0.3 m/s² 减速包络。
  - 距原航线最大偏离 8.98 米，出在约 157° 的近掉头转角之后；90° 转角后约 7 米。这是 16 节下急转的跟踪偏差。航路模式每拍从当前船位重新连线，不会把船拉回原连线。

### 3.11 改动文件清单

| 文件 | 改动 |
|---|---|
| `src/core/decision_module/usv_decision/usv_decision/planning_window.py` | 新增：`planning_gate`、`window_prefix` |
| `src/core/decision_module/usv_decision/usv_decision/runtime.py` | 单目标和航路模式接入远目标处理 |
| `src/core/shared/usv_navigation/usv_navigation/configuration.py` | 登记 `navigation.planning_window_margin` |
| `src/core/mission_module/usv_mission/usv_mission/configuration.py` | 同一参数登记一行（只接受、不使用） |
| `src/core/shared/usv_navigation/config/path_planner/common_planner_params.yaml` | 新参数及注释 |
| `src/core/perception_module/usv_perception/config/robots/{otter,wamv}/global_costmap_params_*.yaml` | 航行档改回 0.5 米 / 400 米，并更新注释 |
| `src/core/decision_module/usv_decision/test/test_planning_window.py`、`test_runtime_window.py` | 新增测试 |
| `src/core/decision_module/usv_decision/test/test_runtime_route.py` | 去掉地图外点那组参数 |
| `src/core/perception_module/usv_perception/test/test_launch.py`、`src/sim_env/test/test_launch_modules.py` | 航行档断言 |
| `src/sim_env/test/test_ocean_berth.py` | 离泊点检查改为按航路档实际分辨率 |
| `docs/project-overview.md`、`docs/wamv-berthing.md` | 更新地图窗口描述、"目标须在 200 米以内"的限制，以及依赖 5 米粗格的靠泊说明 |

## 4. 第二阶段：已知地图与粗格引导线

状态：2026-10-19 在主目录的 `feature/wamv-berthing` 分支上完成第 1～3 步（先做第 3 步决策粗格引导线、后做第 2 步地图进细格代价地图），各步进度见 4.8，仿真结果见 4.10，改动文件见 4.11。

用途：算法开发和测试用 Sydney Regatta 场景或自建障碍场景；LaDDS 联调目前仍用空旷水域，不打开 `chart_map`，行为和第一阶段相同。真实海图暂不接入。

### 4.1 要解决的两个问题

以后会有地图，里面的不可通行区域形状任意（岸线、浅滩、禁航区）。第一阶段遇到它们有两个问题：

1. **激光看不到。** 浅滩、禁航区没有实体，细格代价地图里只有激光和 0141 目标，细格 A* 会直接穿过去。
2. **比窗口还宽。** 第一阶段窗口外走直线，遇到一长段岸线时会把船带进死角，见图 2 第三幅。

做法是**一份地图，喂给两处**：放进细格代价地图，解决问题 1；再由决策做成一张覆盖整个作业区的粗格图，在上面用 A* 求引导线，解决问题 2。

![第二阶段数据流](images/long-range-planning/fig4_phase2_dataflow.png)

之前设想过两种引导线来源：粗格 A* 和 0141 圆形目标的切线图。切线图只能处理圆形障碍，处理不了任意形状的地图区域，已经放弃。0141 目标要用的话，也涂进同一张粗格图。之前设想的"感知再起第二个代价地图节点"也改成由决策自己降采样：地图是静态的，降采样只需要做一次，不必每帧发布几 MB 的粗格图。

### 4.2 地图输入：格式还没定，入口统一

系统内部只认一种地图：**地图坐标系（`otter/map` 或 `wamv/map`）下的不可通行栅格**（`nav_msgs/OccupancyGrid`，100 = 不可通行，0 = 可通行）。各种格式都在入口处转换成它：

| 来源 | 接入方式 |
|---|---|
| GeoJSON 多边形，WGS84 经纬度 | 按原点参数换算到地图坐标后栅格化 |
| GeoJSON 多边形，地图坐标（米） | 直接栅格化；仿真测试用 |
| PGM/PNG 加 YAML（Nav2 `map_server` 格式） | 直接读成栅格 |
| S-57 等电子海图 | 不在船上解析；离线用 GDAL 等工具把陆地、浅滩、禁航区导出成 GeoJSON |
| 以后改由上位机经 LaDDS 下发 | 桥把报文转成同样的多边形交给地图节点，规划这边不用改 |

- **多边形含义**：内部不可通行，支持内洞（按奇偶规则填充）。第一版不做"只允许在某边界内航行"（keep-in）。
- **原点必须和桥一致。** 经纬度换算的原点必须和 LaDDS 桥换算 0211 航点用的原点相同，否则地图和航点会整体错开。仓库里现在有三套原点：`ocean.world` 的 `spherical_coordinates`、`route.yaml` 的 `origin_latitude/longitude`、单航段联调世界生成器里的常量。所以原点做成地图节点的参数，不从世界文件里推断。

### 4.3 地图节点（感知，新增）

- 纯算法模块 `perception/chart.py`：读取 GeoJSON 或 PGM，栅格化，返回栅格数组、分辨率和原点。与 ROS 无关，可以单独测试。
- 节点 `usv_perception/chart_node.py`（可执行文件 `perception_chart_node`，节点名 `chart`）：
  - 参数：`map_file`、`resolution`（默认 1.0 米，只对 GeoJSON 生效）；
  - **与原方案不同**：只读地图坐标（米），即 `map_server` 格式的 YAML 加 PGM，或地图坐标的 GeoJSON；没有接经纬度换算和原点参数，等真要接海图时再加（`perception/chart.py` 已支持）；
  - 启动时发布一次 `chart/obstacle_grid`，坐标系 `<命名空间>/map`，用锁存（transient local）QoS，和 0141 障碍栅格相同。
- 大小：5 公里见方、1 米一格是 2500 万格，只发一次，约 25 MB。作业区更大时可以把 `resolution` 调到 2 米。Sydney Regatta 的地图是 2472×1157 格。
- 感知 launch 新增参数 `chart_map:=<地图 YAML 路径>`，留空就不启动地图节点，Otter 和 WAM-V 都适用。`chart_map` 非空、且 YAML 里的 `navigation.chart_topic` 为空时，launch 同时把决策的 `navigation.chart_topic` 设成 `chart/obstacle_grid`，所以一个参数就能同时打开细格层和粗格引导线：

  ```bash
  ros2 launch sim_env main.launch.py world:=sydney_regatta headless:=true \
    chart_map:=$(ros2 pkg prefix --share sim_env)/config/charts/sydney_regatta.yaml
  ```

### 4.4 细格代价地图：chart 静态层

- 三份代价地图 YAML（Otter 航行档、WAM-V 航行档、WAM-V 靠泊档）新增 `chart_layer`（Nav2 `StaticLayer`，订阅 `/<命名空间>/chart/obstacle_grid`，transient local，`subscribe_to_updates: false`）。它默认不在 `plugins` 清单里，`chart_map` 非空时由 launch 插到最前面，做法和现有的 `ladds_obstacles` 开关一样。
- **图层顺序**：`chart_layer` → `obstacle_layer`（激光）→ `inflation_layer`。
- **与原方案不同：地图层和 0141 层不能同时打开。** 原方案想给 0141 层加 `use_maximum: true`，让两层取最大值叠加。2026-10-19 用 ROS 测试实测：Nav2 Humble 的静态层在滚动窗口下不认 `use_maximum`，仍直接用自己覆盖范围内的值改写下面的格子。0141 栅格覆盖 1500 米，大部分是可通行格，两层叠加时后一层会把前一层的障碍擦掉。所以 `use_maximum` 没有加，感知 launch 在 `chart_map` 和 `ladds_obstacles:=true` 同时出现时直接报错退出。LaDDS 联调目前不用地图，不受影响。以后要两者同时用，可以在感知里先把地图和 0141 合成一张栅格再发给代价地图。
- **效果**：细格 A*、决策侧的轨迹扫掠检查、航控每拍的船体占用检查都会看到禁航区，这三处的代码都不用改。膨胀层对地图里的禁航区同样生效。靠离泊切换到 0.1 米细格后，图层也照常生效。
- **ROS 测试**（`usv_perception/test/test_chart_layer_ros.py`）：真实的地图节点加 `costmap_support_node`，插件为 `chart_layer` 和 `inflation_layer`。确认了滚动窗口下禁航区能画进去、1 米地图换算到 0.5 米代价地图、膨胀生效、船移动后禁航区仍在正确的地图位置。

### 4.5 决策：粗格全局图与引导线

![第二阶段示例](images/long-range-planning/fig3_phase2.png)

以下按 2026-10-19 的实现写，实现与原方案不同的地方单独注明。

- **新参数**（登记到两份 `DEFAULTS` 和 `common_planner_params.yaml`）：
  - `navigation.chart_topic`：默认留空，表示关闭，行为和第一阶段完全相同。设成 `chart/obstacle_grid` 就订阅本船命名空间下的地图。原来的配置校验要求字符串参数都不能为空，这次新增了 `OPTIONAL_STRINGS`，只放过这一项；
  - `navigation.guide_resolution`：粗格大小，默认 5.0 米；
  - `navigation.guide_clearance`：船体外的安全距离，默认 5.0 米。
- **订阅与建图**（`usv_decision/decision.py`）：决策节点订阅 `chart_topic` 上的 `nav_msgs/OccupancyGrid`（锁存）。坐标系必须是本船的 `map`、原点不能旋转，否则拒收并记入 `invalid_chart` 计数。收到后调用 `guide.build_guide_grid` 建粗格图：
  1. 按最大值降采样到 `guide_resolution`，任何一个细格不可通行，对应的粗格就不可通行；
  2. 四周补 500 米开阔水面，地图外按开阔水面处理，引导线可以从地图范围外绕；
  3. 按"船体半对角线 + `guide_clearance`"膨胀。膨胀带的代价从 253 逐圈递减到刚好高于阻塞阈值，所以起点落在带里时，A* 可以按现有的"严格下降逃逸"规则离开。
- **规划请求**：`PlanningRequest` 增加 `guide_grid`（默认为空）。**与原方案不同**：没有另加 `guide` 字段。引导线本来就是路线在窗口外的那一段，会随 `route` 一起回传，复用时直接从上一拍的路线里取回。
- **求引导线**（`guide.coarse_guide`）：
  - 起点或目标所在的粗格不可通行时，先就近换到可通行粗格，但引导线的首尾仍是精确的起点和目标；
  - 两端在粗格上能直线连通就用直线，开阔水面上和第一阶段完全一样，也不跑 A*；
  - 否则跑粗格 A*（不允许斜穿障碍拐角），再用直连剪枝把阶梯拉直。
- **目标在窗口外、且起点和目标都在粗格图范围内时**：
  1. **复用**：上一拍路线在窗口外的部分终点仍是同一个目标、并且在粗格上仍畅通，就直接用；
  2. **否则重算**：先试着从上一拍路线里取回引导线，取不回才跑粗格 A*；
  3. **接上第一阶段**：`planning_gate(引导线)` 求出口点，细格 A* 搜到出口点，路线 = 细格路径 + 出口点之后的引导线；
  4. **失败处理**：粗格上无路可走，返回 `NO_PATH`，原因是 `unreachable on the known map`；粗格图不可用、或起点和目标不在其范围内时，退回第一阶段的直线。
- **粗格复核规则**（`guide.guide_is_clear`）：目标所在粗格可通行时检查整条引导线；目标在膨胀带里时，引导线在目标前必须有一个可通行的粗格顶点，只放过最后那一段短连接，等目标进入窗口后由细格复核。
- **航路模式**：遇到第一个地图外的航点时同样处理。直连剪枝的复核分两半：窗口内看细格，窗口外看粗格，剪枝不会把引导线拉成一条穿过陆地的直线。
- **目标在窗口内时**：不变。
- **开销**：粗格图随每个规划请求传给规划子进程。Sydney Regatta 加 500 米外扩后约 30 万格，即约 0.3 MB，和传细格图是同一量级。
- **出口点只选船能到达的水面**（`planning_window.reachable_cells`，**原方案以为 `planning_gate` 不用改**）：第一阶段在引导线的穿出点被占用时，沿窗口边找离穿出点最近的可通行点作出口点，只看距离，窗口边上被陆地隔开的一小片水面也会被选中，细格 A* 就搜不到出口点。现在先从起点做一次八邻域连通标记（有 SciPy 时用 `scipy.ndimage.label`，没有时退回纯 Python 广度优先搜索），出口点只在连通的那片水面里选。这一条对第一阶段同样生效，测试见 `test_planning_window.py` 的 `test_unreachable_pocket_is_not_chosen_as_gate`。

### 4.6 参数约束

- **粗格不能比最窄航道粗太多。** 航道宽度至少要有 2 ×（船体半对角线 + `guide_clearance`）+ 3 × `guide_resolution`，否则粗格会把航道堵死，或者出现"粗格认为能走、细格走不通"的情况。按默认值：
  - Otter（半对角线约 1.25 米）：约 28 米；
  - WAM-V（半对角线约 3.1 米）：约 31 米。
  更窄的航道要调小 `guide_resolution` 或 `guide_clearance`。
- **计算量**：粗格 A* 在开阔水面上展开数约等于航程格数；岸线复杂时 Python 版可能要几秒。只在开始和引导线失效时算，可以接受；以后嫌慢再换实现。

### 4.7 不变的部分

- 消息、服务、LaDDS 适配器都不改；航控代码不改。
- 不配置地图时（`chart_map`、`chart_topic` 都留空），行为和第一阶段完全一样（出口点可达性的修正除外，见 4.5 最后一条）。

### 4.8 分步实现与验证

每一步做完都可以单独用：

1. **地图读取与栅格化**：纯算法加单元测试，覆盖 GeoJSON（带内洞）、经纬度换算、PGM。**已完成**（`2a3880f`）。
2. **地图节点、chart 静态层、launch 开关**：**已完成。** 做完这一步，船就不会误入激光看不到的禁航区。测试：
   - `usv_perception/test/test_chart_layer_ros.py`（ROS）：见 4.4；
   - `usv_perception/test/test_launch.py` 新增 2 项：`chart_map` 启动地图节点并插入 `chart_layer`；与 `ladds_obstacles` 同时打开时报错；
   - `sim_env/test/test_launch_modules.py` 新增 `test_chart_map_reaches_perception_and_decision`：一个 `chart_map` 参数同时传到感知和决策。
3. **决策粗格图、引导线和缓存**：**已完成**，新增 `usv_decision/guide.py`，改了 `runtime.py`、`decision.py`、`planning_window.py`（新增 `split_at_window`、`reachable_cells`）和配置。测试：
   - `test_guide.py`（7 项）：粗格图构建、直线与绕行、缺口与封死、目标落在膨胀带、引导线复用条件；
   - `test_runtime_guide.py`（7 项）：
     - 比窗口还宽、只在远端留缺口的墙：第一阶段失败，第二阶段从缺口绕过；
     - 第二拍复用引导线、不再跑粗格 A*；
     - 地图上封死时报不可达；
     - 开阔水面上路线与第一阶段逐点一致；
     - 航路模式绕行且剪枝不穿墙；
     - Sydney 北湖两个场景的路线全程在水上（见 4.10）；
   - `test_chart_decision_ros.py`（2 项 ROS）：决策节点收到锁存地图后建出粗格图，坐标系不符的地图被拒收；话题留空时不订阅；
   - `usv_navigation/test/test_guide_parameters.py`：地图话题可以留空，其他字符串参数仍不能为空。
4. **仿真与回归**：改用 Sydney Regatta 场景（4.10）。Otter 单目标的两个场景，第一阶段都困在岸边，第二阶段都到达了目标。2026-10-19 全量源码 + ROS 回归（`run_distributed_source_tests.bash`，重建本次改到的 6 个包后）：2282 项通过、5 项跳过、1 项失败。失败的是 `test_distributed_install.py::test_real_sourced_install` 的 `no_source_pythonpath` 检查：仓库安装区叠在本机基线安装区上构建，PYTHONPATH 里带了基线，这项早于本改动、每次这样构建都会失败。还没做：第二阶段的航路模式仿真、WAM-V 仿真、0211 约 4 公里航路的 LaDDS 联调。
5. **文档**：本文、`usv_perception/README.md`（`chart_map` 参数）、`docs/distributed-navigation/README.md`（`chart/obstacle_grid` 话题）、`docs/ladds-0141-quickstart.md`（和地图互斥）。

### 4.9 风险与待定

- 地图格式和来源都还没定，靠入口统一来兜底；拿到真实样例后要先试读一次。地图节点现在只读地图坐标，接经纬度海图时要补原点参数（见 4.3）。
- 原点一致性，见 4.2。
- 地图层和 0141 层不能同时打开（Nav2 Humble 静态层在滚动窗口下不认 `use_maximum`，见 4.4）。
- 第一版不把 0141 的移动目标放进粗格图，只放地图。
- 粗格 A* 在大地图上的速度，要用真实地图实测。Sydney 两个场景的仿真里，每拍规划耗时最大约 1 秒。
- 场景 B 途中有约 2 秒报 `start or goal is blocked`，船减速后自行恢复，原因还没查（见 4.10）。

### 4.10 测试场景：VRX Sydney Regatta

暂时没有真实海图，第二阶段用仿真场景生成的地图来测。2026-10-19 调研了 VRX 仓库（`osrf/vrx`，`vrx_gz/worlds`）里的两个环境场景：

| | Sydney Regatta（采用） | Nathan Benderson Park |
|---|---|---|
| 地形 | 南边约 2.3 公里长的直赛道，北边是热身湖，中间隔着约 1.4 公里长的陆地 | 一个约 0.65 公里 × 2.3 公里的长方形湖，北端有岛和弯曲水道 |
| 碰撞体 | 专门的岸线碰撞网格，0.9 MB | 2048×2048 的高度图；Gazebo Classic 要求边长为 2ⁿ+1，要先重采样 |
| 坐标原点 | 与 `ocean.world` 相同 | 不同 |

做法：
- 只取 Sydney Regatta 模型（Open Robotics，Gazebo Fuel，CC BY 4.0）里的岸线碰撞网格，做成轻量模型 `src/sim_env/models/sydney_regatta_shore`，显示和碰撞都用它。不含贴图、建筑和树木；来源和作者写在 `model.config` 里。
- 新世界 `src/sim_env/worlds/sydney_regatta.world` 由 `ocean.world` 派生：水面、波浪、风、物理参数相同，去掉泊位，坐标原点相同。启动时用 `world:=sydney_regatta`。
- 地图生成工具 `scripts/charts/mesh_to_chart.py`：把网格按模型位姿放到世界里，取高于水面 0.1 米的部分投影成不可通行区，输出 `map_server` 格式。生成的 `src/sim_env/config/charts/sydney_regatta.yaml` 为 1 米一格、2472×1157 格，27% 是陆地，PGM 压缩后约 18 KB。`.gitattributes` 已把 `*.pgm` 标成二进制。
- 测试 `src/sim_env/test/test_sydney_regatta.py`：世界与模型的对应关系、署名、地图和网格逐格一致、测试点离岸超过 10 米。

连通性：按这份网格，**南赛道和北湖互不连通**，不膨胀也不通。默认出生点 `(23, -10)` 在南赛道里，所以远距离测试放在北湖做：

| 场景 | 起点 → 目标 | 直线 | 绕行 | 特点 |
|---|---|---|---|---|
| A | `(-520, 190)` → `(-985, 140)` | 465 米 | 约 680 米 | 直线横穿约 400 米宽的码头半岛 |
| B | `(520, 230)` → `(-760, 600)` | 1.34 公里 | 约 1.47 公里 | 直线穿过北岸陆地，绕行最大偏离 254 米，超过半个窗口 |

**第一阶段对照**（2026-10-19，Otter，3 m/s，无界面仿真，主目录 `144420e` 的安装区）：两个场景都困在岸边。

- **A**：沿直线走约 80 米冲到半岛东岸停下，离目标 388 米；
- **B**：沿直线走约 360 米撞到北岸停下，离目标 975 米；
- 原因相同：激光只看得到 20 米内的岸，船沿直线全速冲到岸边才发现前面是陆地。A* 只知道眼前一小段岸，绕开它的路线紧贴障碍，轨迹扫掠检查判碰撞（`NO_PATH`），船停下后看到的还是同一段岸，于是一直困在原地。

![Sydney 第一阶段仿真航迹](images/long-range-planning/fig5_sydney_phase1_sim.png)

**第二阶段规划结果**（第 3 步，规划函数离线计算；细格窗口里画入了地图，相当于第 2 步已经做完）：

- **A**：第一阶段 `no_path`；第二阶段从半岛北边绕到西侧，规划 0.8 秒；
- **B**：第一阶段返回 success，但窗口外是一条横穿北岸陆地的直线；第二阶段沿湖绕过去，规划 0.27 秒；
- 两个场景的第二阶段路线全程都在水上，见 `test_runtime_guide.py`。

![Sydney 第一、二阶段规划路线](images/long-range-planning/fig6_sydney_planned_routes.png)

**第二阶段仿真**（2026-10-19，Otter，3 m/s，无界面仿真，ROS 域 194，主目录工作区重建后的安装区，带 `chart_map:=…/sydney_regatta.yaml`；起点、目标和第一阶段对照相同）：

| 场景 | 第一阶段 | 第二阶段 | 全局搜索次数 | 每拍规划耗时（中位 / p95 / 最大） |
|---|---|---|---|---|
| A | 卡在 `(-599, 184)`，离目标 388 米 | 270 秒到达，终点误差 1.6 米 | 7 | 24.5 / 42.8 / 1008 毫秒 |
| B | 卡在 `(177, 328)`，离目标 975 米 | 616 秒到达，终点误差 0.7 米 | 6 | 27.1 / 50.1 / 638 毫秒 |

- 全局重搜次数：第二阶段 A 7 次、B 6 次；第一阶段同样的场景是 8 次和 67 次（困住后反复重搜）。
- **A**：从半岛北边绕到西侧，和离线规划的路线一致。
- **B**：从陆地南侧沿湖绕过去。第 479 秒、船位约 `(-563, 402)` 时报了约 2 秒 `NO_PATH`（`start or goal is blocked`），船速从 2.9 降到 1.1 m/s，之后恢复导航、到达目标。这里离岸较近，推测船进了地图障碍的膨胀带，原因还没查。
- 两次运行的 `chart_updates` 都是 1：地图只发一次，决策收到一次。

![Sydney 第一、二阶段仿真航迹](images/long-range-planning/fig7_sydney_phase2_sim.png)

### 4.11 改动文件清单

第 1 步已在 `2a3880f` 提交（`perception/chart.py` 及测试），下表是第 2、3 步和测试场景。

| 文件 | 改动 |
|---|---|
| `src/core/decision_module/usv_decision/usv_decision/guide.py` | 新增：粗格图、粗格 A* 引导线、引导线复用与复核 |
| `src/core/decision_module/usv_decision/usv_decision/runtime.py` | 单目标和航路模式接入引导线；`PlanningRequest.guide_grid` |
| `src/core/decision_module/usv_decision/usv_decision/planning_window.py` | 新增 `split_at_window`、`reachable_cells`；出口点只选可到达的水面 |
| `src/core/decision_module/usv_decision/usv_decision/decision.py` | 订阅 `navigation.chart_topic`，建粗格图 |
| `src/core/shared/usv_navigation/usv_navigation/configuration.py`、`src/core/mission_module/usv_mission/usv_mission/configuration.py` | 登记 `chart_topic`、`guide_resolution`、`guide_clearance`；`chart_topic` 允许为空 |
| `src/core/shared/usv_navigation/config/path_planner/common_planner_params.yaml` | 三个新参数的默认值 |
| `src/core/shared/usv_navigation/usv_navigation/launch_support.py` | `chart_map` 非空时给决策设 `chart_topic` |
| `src/core/perception_module/usv_perception/usv_perception/chart_node.py`、`scripts/perception_chart_node`、`CMakeLists.txt` | 新增地图节点及安装 |
| `src/core/perception_module/usv_perception/usv_perception/launch_support.py` | 参数 `chart_map`：启动地图节点、插入 `chart_layer`、与 `ladds_obstacles` 互斥 |
| `src/core/perception_module/usv_perception/config/robots/*/global_costmap_params_*.yaml` | 三份代价地图新增 `chart_layer` 段 |
| `src/sim_env/worlds/sydney_regatta.world`、`src/sim_env/models/sydney_regatta_shore/` | Sydney Regatta 测试场景（只含岸线） |
| `src/sim_env/config/charts/sydney_regatta.{yaml,pgm}`、`scripts/charts/mesh_to_chart.py` | 场景地图及生成工具 |
| 测试 | `test_guide.py`、`test_runtime_guide.py`、`test_chart_decision_ros.py`、`test_planning_window.py`、`test_guide_parameters.py`、`test_chart_layer_ros.py`、`test_launch.py`、`test_launch_modules.py`、`test_sydney_regatta.py` |

## 5. 附：A* 基准（0.5 米/格、400 米窗口）

本机 Windows Python 3.12，仓库现有 `AStarPathPlanner`，从窗口中心出发、航程约 190 米：

| 场景 | 欧氏启发：展开 / 耗时 | octile 启发：展开 / 耗时 |
|---|---|---|
| 空旷，沿坐标轴 | 381 / 0.01 秒 | 381 / 0.02 秒 |
| 空旷，沿对角线 | 269 / 0.01 秒 | 269 / 0.02 秒 |
| 空旷，斜向 | 38458 / 0.93 秒 | 29890 / 0.78 秒 |
| 绕 40×40 米方块岛 | 31519 / 0.59 秒 | 14844 / 0.64 秒 |

窗口内搜索都在 1 秒以内。换 octile 启发能减少展开数，但耗时差别不大，所以本方案不改启发函数。
