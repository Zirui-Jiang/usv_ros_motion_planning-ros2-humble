# LaDDS 与 ROS 2 双向通信桥

## 算法协议 1130 版：0153 物标接收、0154 物标列表

《算法协议整理1130》（2026-11-30）新增 0153（算法接收）和 0154（算法发送）：前端界面添加若干物标后点下发，每个物标一条 0153，
算法把它们记进自己维护的障碍物里；前端查询时回一条 0154。只做了这两条，1130 版的其他变化见本节最后。

- **物标表在 `usv_ladds_rx` 里**，和 0141 画进同一张障碍栅格（`/<船>/ladds/obstacle_grid` → 代价地图 `ladds_obstacle_layer`），
  决策照常绕开。物标与任务无关：不随任务结束、0141 超时清空，一直保留到 0153 删除或桥重启（重启后要前端重新下发，可先查询核对）。
  - **浮标**（`type` 1）：一个点，按 `threatingRadius`（米）画圆；半径为 0 或没带时按 `obstacle_default_radius`（5 米）画并告警。
  - **禁航区**（`type` 2）：至少 3 个点的多边形，向外扩 `marker_keepout_margin`（5 米，与 `usv_ladds_route` 的 `keepout_margin` 取同一个值）画，
    `threatingRadius` 不看。与 0211 `areas` 里的禁航区画法相同，但不做 0211 那样的航点检查：航点落在物标里时由决策规划失败报出来。
  - 栅格只画以船位为中心 `obstacle_grid_max_size`（1500 米）窗口内的部分，窗口外的船开近了再画。
- **`cmdType` 1 添加**：`markId`、`type`、`points` 必填，经纬度按解 0411 的同一个原点换成地图坐标。浮标不是正好 1 个点、禁航区不足 3 个点、
  经纬度无效时整条丢弃并告警（0153 协议没有回执）。`pointCount` 与实际点数不符按实际点处理并告警。同一 `markId` 再添加时覆盖原来的。
- **`cmdType` 3 删除**：按 `deleteId` 删（没带 `deleteId` 时认 `markId`），没有这个物标时只告警。
- **`cmdType` 2 查询**：立刻回一条 0154，`searchType` 0（或没带）回全部，1 只回浮标，2 只回禁航区。`platform` 回报文里的值（没带填 1001），
  每个物标的经纬度、威胁半径原样回收到的值，按添加的先后排列。
- 前端可能把用不到的字段也带上（如添加时带 `searchType`、`deleteId` 填 0），各指令只看自己的字段。`markId` 须是整数（8 字节，0～2⁶⁴−1）。
- 每条添加、删除、查询在 `usv_ladds_rx` 的日志里记一行（中文），坏包记告警。
- 配置（`route.yaml` 的 `usv_ladds_rx`）：`marker_receive_topic: "0153"`、`marker_reply_topic: "0154"`、`marker_keepout_margin: 5.0`，
  0154 加进了 `extra_send_topics`（订了 0153 而 0154 没登记时桥起不来）。示例报文：
  [`ladds-0153-add-buoy.json`](../../../../docs/examples/ladds-0153-add-buoy.json)（联调起点以北 150 米、半径 20 米的浮标）、
  [`ladds-0153-add-keepout.json`](../../../../docs/examples/ladds-0153-add-keepout.json)（起点以北 250～350 米、边长 100 米的禁航区）、
  [`ladds-0153-query.json`](../../../../docs/examples/ladds-0153-query.json)、[`ladds-0153-delete.json`](../../../../docs/examples/ladds-0153-delete.json)。
- **Windows 中继要用新的 `start_ladds_route_relay.ps1` 重开**（多登记了接收 0153、发送 0154），否则 0153 收不到，`usv_ladds_tx` 启动就报 0154 没登记。

1130 版相对 1123 版的其他变化，**本版没有实现**，仍按 1123 版工作：

- 0093 改名“规划参数修改”，去掉了 `paramOp`（只剩设置），应答改到新增的 **0094 规划参数反馈**（收到 0093 后回一次）。现在仍在 0093 上应答，
  不带 `paramOp` 的帧按查询处理。
- 0235 由“任务终止”改成“航控任务执行情况查询”：收到后立即回一次 0234。现在仍按 `taskTerminate` 终止/继续处理，不带 `taskTerminate` 的帧丢弃并告警。

## 算法协议 1123 版

按《算法协议整理1123》（2026-11-23）相对 1111(6) 的变化：新增两条算法接收报文 0014、0093，0234 的任务类型表加了 40 紧急停船。
其余变化（0211 的 `taskId`、`loopCount`、`endType`、`time`，0234 的 `taskId`、`errorInfo`、`taskState` 3）此前已按前端要求实现。

- **0014 推进设备权限切换**（`platform`、`driveMode`、`permissonNode`、`switchMode`）：按报文改 0612 上报的驾驶模式和控制权，收到后马上发一次 0612。
  协议只给了字段，切换规则是本适配器的理解：`driveMode` 0（无人）、1（有人）改驾驶模式，255 不改；带了 `switchMode`（1～7）就把控制权切过去；
  没带而 `permissonNode`（被夺权节点；文档拼写如此，拼对的 `permissionNode` 也收）正是当前控制权所在节点时记为 7 控制释放；其余不变。
  - 控制权从 6（自主）切走时（2026-11-24 用户定）：当前任务按 0235 的做法终止——排队没开始的作废（0211、0221 回 0001=0），执行中的取消导航
    （零推力、不刹车、不发 0052），确认后发正常结束的 0234（`taskState` 2）和 `taskState` 2 的 0236。
  - 控制权不是 6 期间，0211、0212、0221、0331 一律拒收（0211、0221 回 0001=0，0212、0331 协议没有拒收回执，只记日志）；0332 紧急停船照常执行；
    切回 6 后照常受理，原来的任务不会自己恢复。启动时按 `usv_ladds_route` 的 `drive_mode`、`control_permission`（默认 0、6），
    `control_permission` 配成 6 以外的值时一启动就拒收任务。
- **0093 规划参数查询/控制**（应答发回同一主题 0093）：12 个字段对应决策的避碰参数（`collision_avoidance.*`），经决策服务
  `navigation/avoidance_parameters` 查询、修改。数值按协议示例用 UDP 表的整数单位（2026-11-24 用户定），应答同单位：

  | 0093 字段 | 决策参数 | 报文单位 |
  |---|---|---|
  | `avoidSwitch` | `enabled` | 0/1 |
  | `visibilityMode` | `restricted_visibility` | 0/1 |
  | `ruleMode` | `colregs_enabled` | 0/1 |
  | `safetyDistance` | `safety_distance` | 0.1 米（3704 即 370.4 米） |
  | `preferredMargin` | `sda_maneuver_margin` × `safety_distance`（理想通过富余 P − R） | 0.1 米 |
  | `actionLead` | `dwa_action_lead`（-1 不开时机门） | 秒 |
  | `avoidRange` | `consider_range` | 米 |
  | `targetTimeout` | `target_timeout` | 0.1 秒 |
  | `tcpaGate` | `encounter_tcpa` | 秒 |
  | `dcpaFactor` | `encounter_dcpa_factor` | 0.1 倍 |
  | `passMarginTime` | `dwa_pass_margin_time` | 秒 |
  | `returnAngle` | `dwa_return_angle_deg` | 0.1 度 |

  - 每帧都在 1 秒内回一帧应答：按协议顺序给全部字段的当前生效值，`paramOp` 回收到的值，`platform` 回报文里的值（没带填 1001），最后是 `applyState`：
    0 已生效（查询也回 0）；2 决策拒绝（整组不合法，如要求净距不大于碰撞净距 5 米）、决策服务不在、或 0.8 秒内没回复；
    3 帧不合法（字段超出协议的取值范围、不是整数、`paramOp` 不认识、JSON 解不开），什么都不改。1（下次启动生效）不用。
  - 设置帧里没带或填全 1（1 字节 255、2 字节 65535）的字段保持原值；`actionLead` 的 -1 是“不开时机门”，不当全 1。
    `preferredMargin` 换成系数时用同一帧的 `safetyDistance`，没带时用当前值。
  - 改动从下一次规划起生效，不打断当前任务；关掉避碰时正在执行的机动同时结束。改动只留在决策进程里，决策重启后回到启动配置（YAML）；
    当前值在决策状态 `navigation_status` 的 `avoidance.parameters` 里。
  - 应答与请求同一主题，桥会收到自己发出的应答：内容与最近 10 秒内发过的应答相同、`head.sendPlatform` 是 1001 的帧直接丢掉。
  - LaDDS 联调默认 0141 目标只进 `perception/track_targets`、不参与动态避碰（见下面目标跟踪一节），要让这些参数看得出效果，先把 0141 接进避碰。
- **0234 任务类型 40 紧急停船**：0332 刹停按任务类型 40 报 0234——收到时一包 `taskState` 1（被打断任务结束的那包在它前面），刹停期间每秒一包，
  决策确认停稳时一包 `taskState` 2；重试用完仍没得到决策确认时报 `taskState` 3。0332 不带任务编号，这几包不带 `taskId`。
- **0221 绝对目标跟踪**（协议之外加的字段 `directType`，2026-11-24 用户定）：不带或 0 为相对跟踪（原有行为，方位相对目标船头）；
  1 为绝对跟踪，`relativeDirect` 按真方位（正北为 0、顺时针）解释，阵位不随目标转向。0236 原样带回 `directType`（不带时不加）。
  见 [`docs/target-tracking.md`](../../../../docs/target-tracking.md)。
- **Windows 中继要用新的 `start_ladds_route_relay.ps1` 重开**（多登记了接收 0014、0093，发送 0093），否则 0014、0093 收不到，
  `usv_ladds_tx` 启动就报 0093 没登记。

## 算法协议 1109 / 1110 / 1111 版

按《算法协议整理 1109》新增或放宽的部分，以及 1110 版（2026-11-11）改的任务类型编码、1111 版加的 0612、0235 和 0237 执行平台。除下面列的以外，字段含义以协议原文为准。

1111 版相对 1110 版（以《算法协议整理1111(4)》为准）：

- 新增 **0612 推进设备权限状态**（算法启动后每秒一条，见下面任务回报表）；0237 第一项加了执行平台编码 `platform`。
- 新增 **0235 任务终止**（算法接收，`{"platform", "taskTerminate"}`）：
  - `taskTerminate` 1：终止当前任务（0211、0212、0331、值守都算），走取消导航：决策清目标、航控零推力，船靠阻力减速，**不主动刹车**（刹车用 0332），不发 0052。决策还没受理的任务等受理后再取消；排队没开始的直接作废（0211 回 0001=0）。取消确认后发结束的 0234（`taskState` 2）和一次 `taskState` 2 的 0236。
  - `taskTerminate` 0：任务继续，什么都不改，只再发一次当前任务的 0236（`taskState` 1）。没有任务时两种都只在 `/ladds/task_status` 记一笔（`TASK_TERMINATE`、`TASK_CONTINUE`）。新 0211 还在排队、没被受理时（前端常在 0211 后紧跟 0235），不拿将被替换的旧任务回，新任务受理时发的那包 0236 就是回复。
  - 文档里 0235 的标题和"要求"抄的 0234（"航控任务执行情况""每 1 秒上报"），按字段把它当作下发的终止命令处理。
- 《算法协议整理1111(6)》又新增 **0012 平台状态**（每秒一条，见下面任务回报表）。仿真没有主机、电机、螺旋桨，六个转速字段一律按 `25.5 × 航速（节）+ 600` 估算（2026-11-11 用户定）。文档"要求"一句抄的 0234（"任务开始后立即回执……"），按平台状态处理成有没有任务都每秒发。
- **Windows 中继要用新的 `start_ladds_route_relay.ps1` 重开**（多登记了发送 0612、0012，接收 0235），否则 `usv_ladds_tx` 启动就报主题没登记，0235 也收不到。

1110 版相对 1109 版只改了任务类型编码，另在 0211 加了值守类型：

- **0211 `taskType`**：16 航渡、17 航渡-避碰关闭、20 航渡-轨迹跟踪（时间航渡）、80 定点值守。17 按普通航渡执行并告警：这个分支没有动态避碰，17 与 16 走法相同（0141 目标仍画进代价地图、照样绕开）。20 按各点的到达时间走，见下一条。1110 版表里去掉的 0（修改航路）、18（巡逻）仍照收。
- **航路修改（`taskType` 0，2026-11-23 前端清单）**：执行中航点变了时下发，带的仍是全局航线，只有还没到的点变了。收到后照常取消当前航线、提交新航线，但只把没走过的点交给决策，船从当前位置直接开往第一个没走过的点，不回头走已走过的点：
  - 已走过几个点取原任务最后报的 0053 进度；新航线开头与这些点一致（1 米以内）的部分算已走过。已走过的点被改了就从改了的那个点接着走，新航线的点都已走过时只开往最后一个点，两种情况都告警。修改之后再修改，已走过的点数接着累计。
  - 0053 `taskIndex`、0234 `taskPointIndex`、0237 `currentLeg` 接着按整条航线的序号报；0236 带新航线的全部航点；0234 `taskType` 报 0。修改后的第一段与决策一样从受理时的船位连到第一个没走过的点，航迹误差按这一段算；0237 完成度按航点之间的总航程算。
  - 没有可改的航线（空闲，或在执行 0212、0331、0221）时从第一个点走并告警。修改后的航线按普通航渡执行：原任务若是 80 值守、带 `endType` 或循环，这些不会带到修改后的航线上。
  - 原任务换成修改后的航线时，和被新任务替换一样发一包结束的 0234（`taskState` 2），再按新任务回 0001、0236、0234；切换中有约一两秒零推力（决策要先取消再受理）。
- **时间航渡（`taskType` 20，1111(6) 版在路径点里加了 `time`）**：`time` 是到达该点的耗时，相对开始时间的秒数；开始时间取决策受理任务的那一刻（2026-11-11 用户定），在 0236 的 `trajectoryTrackTime` 里报出去。
  - 字段取舍：时间航渡不看 `speed`，其余任务不看 `time`，不用的字段前端置 0。`time` 为 0、全 1（4294967295）或没带的点不限定到达时间。至少要有一个点带有效的 `time`，各点的 `time` 须沿航线递增，否则整包拒收（0001=0）。
  - 走法：决策按受理时刻建时刻表，每次规划（5 Hz）用“到下一个限时点的剩余航程 ÷ 剩余时间”重算航速，船慢了、绕了障碍，后面自动提速补回来。相邻两个限时点之间的各段同速，不限时的点跟它后面最近的限时点一起算。航时不只按“航程 ÷ 航速”：拐角前减到过点限速、航控预瞄造成的提前减速、过点后再加速、终点停船多花的时间都算在里面（拐角限速与航路预测共用 `corner_speed`），否则每个拐角晚约 10 秒。2026-11-11 WAM-V 无界面仿真（三段各约 150 米、各 50 秒，两个 45° 拐角）：两个中间航点到达误差 -0.1、+0.2 秒，终点 0052 早 1.9 秒（按仿真时间）。
  - 赶不上和提前：赶不上时顶着船模的最大航速 `velocity_max` 走完，不跳航点、不抄近路；提前时减到 0.5 米/秒为止，不在航线上停船等，所以可能早到。决策状态 `navigation_status` 的 `schedule.lag_s` 是下一个限时点的预计滞后（秒，正为晚到）。
  - 回报：0236 用轨迹跟踪形式（`trajectoryTrackTime`、`trajectoryTrackCount`、`trajectoryTrackPoints`，每点 `type`、经纬度、`arriveTime`，不限时的点填全 1），`taskType` 回 20。0237 的航时、航速按决策当前给的航速估算。
  - 验收口径是各航点的到达时刻，不保证途中每一时刻的位置都在时刻表上。时刻表用决策的时钟（仿真里是仿真时间），仿真跑不到实时的时候按墙钟看会晚到。
- **0211 `guardingType`**（新增，只对 80 有意义）：没带时仍是定点值守（到点保持位置和 `guardingHeading`）。1、2 由决策执行（`NavigateRoute` 的 `guard_mode`），值守中心是最后一个航点，半径取 `guardingRadius`（米；比 `usv_ladds_route` 的 `guard_min_radius` 10 米小时按 10 米并告警；不给时用决策的 `navigation.guard_radius` 20 米），航速用 `position_hold_speed`（4 节），都不看 `guardingHeading`：
  - **1 绕圆值守**：最后一段开进半径时不停船，直接切到以中心为圆、半径为 `guardingRadius` 的圆上绕圈（默认顺时针，决策参数 `navigation.guard_orbit_clockwise`），一直绕到新任务、0332 或取消；
  - **2 随漂值守**：开到中心停稳后零推力随漂；漂出半径就开回中心、停稳，再随漂。
  
  两种方式都在进入值守时回一次 0052（`taskType: 80`、`taskFinish: 2`），之后 0234 照常每秒发（`taskType` 80）。不认识的值守类型按定点值守并告警。换了值守类型或半径算不同的任务。非 80 任务里的这一项不看。
- **0212 `taskType`**：63 抵泊、64 离泊、65 靠泊（2026-11-12 前端定，与协议文档 1110、1111 写的相反）；旧编码 2 靠泊 / 1 离泊（及更早的 4/3）仍照收。抵泊只开到抵泊点 `outBerth`，按单点航路执行，不看泊位中心和泊位艏向，完成回 `taskFinish: 1`（协议没给抵泊定义完成码，自定，待前端确认）。0052 原样带回收到的任务类型。
- **`taskId`**（2026-11-12 前端定）：0211、0212、0331 带了 `taskId`（任务编号，整数或字符串）时，这次任务的 0001、0234、0236、0237、0052、0053 都加一项 `taskId` 原样带回；没带时不加。报文解析失败而拒收时回的 0001 不带。
- **0234 `taskType`**：改用与任务报文一致的编码。0211 原样报它的 `taskType`，0212 报 63 抵泊 / 64 离泊 / 65 靠泊（收到旧编码也换成新编码），0331 定点位控报 48（动力定位）。0236 的任务类型表协议里没变（仍是 2 路径跟踪、6 阵位保持），但前端要求 0236 回与 0234 相同的编码（2026-11-11 联调定）：0211 回下发的 `taskType`（如 16），0331 回 48。

- **0332 紧急停船**：不看内容，收到就主动刹停，空包也算。
- **0331 定点位控**：开到 `longitude`、`latitude` 并在那里保持（决策的值守模式，和 0x50 同一套），艏向转到 `heading`（真北顺时针度，没带或 361 时不限制）。报文不带航速，开过去的航速是 `usv_ladds_route` 的 `position_hold_speed`（4 节）。到点不发 0052（协议没给它定义），0234 一直发到被新任务或 0332 结束。没有有效经纬度的 0331 拒收，不打断当前任务，**也不再当刹车用**，旧工具要改发 0332。
- **0211 受理范围**：`taskType` 0（修改航路，新航路替换当前航路，从第一个没走过的点接着走，见上）、0x10（航渡）、0x11（航渡-避碰关闭，1110 版）、0x12（巡逻，暂按一次性航渡，告警）、0x14（时间航渡，按各点的 `time` 走，见上）、0x50（走完航路后定点值守）。路径点类型 0、1、6（直线段）照常走，9（值守中心）只在 0x50 里有效，圆弧点（2～5、7、8）整包拒收。`areas` 的禁航区见下一条。`travelId`、`head` 可以没有，没带 `travelId` 时回报填 0。值守艏向 361 表示不限制。
- **禁航区**：0211 里 `funcId` 0、0212 里 `funcId` 4 的区域按禁航区执行（其他区域仍只告警）。多边形按与 0411 相同的原点换成地图坐标，向外扩 `keepout_margin` 米（`usv_ladds_route` 的参数，默认 5 米）画进 0141 的障碍栅格，代价地图、全局规划和避碰的候选机动都会绕开。航线提交前先等 2 秒，让禁航区进了代价地图再规划；任务结束时撤销。航点（或泊位）离禁航区不到外扩距离、或者船已经在禁航区里的任务拒收（0211 回 0001=0）；船在外扩的范围里只告警。绕禁航区偏离原航线时 0234 不报航迹误差。障碍栅格是以船为中心 1500 米的窗口，远处的禁航区等船开近了才画进去，船每走四分之一窗口重画一次。
- **任务回报**走 `usv_ladds_tx` 的通用发送通道 `/ladds/topic_tx`（JSON `{"topic", "content"}`，补 `head` 后发到该主题；主题要写进 `extra_send_topics`，Windows 中继也要用 `-ExtraSendTopics` 登记，`start_ladds_route_relay.ps1` 已写好，旧中继没登记时 `usv_ladds_tx` 启动就报错）：

| 报文 | 什么时候发 | 内容的取法 |
|---|---|---|
| 0001 | 每条 0211 一次：决策受理回 1；报文无效、决策拒绝、被新航线或停船顶替回 0；决策忙（与其他目标抢占）时等重试的结果 | |
| 0236 | 决策受理时一次，发路径跟踪、轨迹跟踪（时间航渡）和阵位保持（0331，期望艏向不限制时填 361）三种形式；收到 0235 时再发一次（终止确认后 `taskState` 2，任务继续 `taskState` 1），形式与受理时相同 | 路径点原样；`cmdNum` 本节点自增；`platform` 取 0211 报文头的 `recvPlatform`，没有时 1001；`precision` 取航点到达半径 |
| 0234 | 所有任务（0211 各类型、0212、0331、0221）都发：受理时、每秒、结束时（到达、取消、停船、异常结束）；值守和定点位控到点后继续发 | `taskState`（1 执行中、2 结束、3 异常结束）、`errorInfo`（异常结束时的说明，其余时候为空串）：到达、0235 终止、被新任务替换、0332 刹停算正常结束（2）；决策或航控/感知重启、时钟回拨、目标无效、靠离泊失败、目标丢失、被界面等其他来源取消或替换算异常结束（3），`errorInfo` 是中文说明，决策给了细节时附在冒号后（如 `感知或航控模块重启，任务中断：control restarted; submit a new goal`）；决策拒收的任务没开始过，仍只回 0001。`taskType`：文档示例写成小写 `taskstate`、`tasktype`，按前端要求两个都用大写（`S`、`T`）。`taskType` 按 1110 版编码：0211 原样报它的 `taskType`（0 修改航路、16、17、20、80 等），0212 报 63 抵泊 / 64 离泊 / 65 靠泊，0331 报 48 动力定位；`taskPointIndex` 正在前往的航点（从 0 起）；`isAvoidingObstacle` 取决策的避碰摘要；`trackErrorAlarm` 船离当前航段超过 `track_error_alarm_distance`（50 米，`usv_ladds_route` 的参数），避碰机动中不报 |
| 0237 | 路径跟踪时每秒 | `platform` 与 0236 同取法；航程、航时按各段直线和各段航速估算；局部路径取决策的 `local_trajectory`，最多 5 个点 |
| 0053 | 执行中每秒，航点前进时也立即发一次；最后一包先于 0052 | |
| 0612 | `usv_ladds_route` 起来后每秒一条，有没有任务都发 | `{"platform": 1001, "driveMode": 0, "currentPermission": 6}`：执行平台为本侧编码 1001；本系统不知道真实的控制权归属，驾驶模式（1 有人、0 无人）和控制权（1 驾驶台…6 自主、7 控制释放）按 `usv_ladds_route` 的参数 `drive_mode`（0）、`control_permission`（6）固定上报 |
| 0012 | 与 0612 一起，每秒一条，有没有任务都发 | 左右柴油机、左右电机、两个螺旋桨的转速都是 `round(25.5 × 航速 + 600)`，航速取 `<ns>/odom` 的前进速度（节），船位超过新鲜期时按 0（即 600）；舵角、侧推、动力组合、水流、风、水深、供配电填 0；设备与软件状态只有 `autoNavigationState` 报 1（正常），其余 0；`errorNum` 0、`errorInfo` 空 |

**0141 目标过滤**：飞机（`type` 2）和已消失（`state` 5、8）不算障碍；水下目标（水雷、蛙人等）和 `type` 1（J 船和水下 QT 共用）宁可多算，仍按障碍。`Location` 没用。

- **CCS 平台的四条报文**（`COLTYP`、`OSBHV`、`OSCA`、`OSJET`）：节点 `usv_ladds_ccs` 随 `route.launch.py` 起，主题名就是报文名，content 为
  `{"key": "<文档 $ 行去掉 $名称,>"}`，经 `/ladds/topic_tx`（`OSJET` 走只留最新一条的 `/ladds/latest_tx`）发出，平台不回执。`OSJET` 每秒一条，由航控发给推进器的
  `thrusters/vector_cmd` 换算：主机转速 = |转速| ÷ 转速上限 × 100（上限取决策参数快照里的 `thrust_allocator.left/right_rpm_max`，或 `usv_ladds_ccs` 的 `rpm_max`），
  倒车时动力栏（翻斗）发 -100，方位角 = 桨角（左正右负，限 ±45°）；航控命令断流时发零油门。`COLTYP`、`OSBHV`、`OSCA` 按决策状态里的避碰摘要发，**这个分支的决策没有避碰，
  所以这三条现在不会发出去**，合入避碰后自动生效。

**目标跟踪（0221、0238）**：0221（`taskType` 32）按 `batch` 在 0141 里找目标，跟在它周围 `maintainDistance` 米、`relativeDirect` 度（目标正前方为 0、顺时针；`directType` 1 时为真方位）的阵位上，`trackTime` 秒后结束（0 不限时）；受理回 0001，发目标跟踪形式的 0236（`taskType` 32）、每秒 0234 和 0238（局部路径），不发 0052、0053、0237。`route.launch.py` 为此多起一个 `usv_ladds_targets`，把 0141 发到只供跟踪用的 `perception/track_targets`（不参与动态避碰）。字段、行为、参数见 [`docs/target-tracking.md`](../../../../docs/target-tracking.md)。

禁航区的 `funcId` 在 0211 是 0、在 0212/0221 是 4，两边定义本来就不同（协议方已确认）。还没确认的：0141 `type` 1 同时表示 J 船和水下 QT；“平台标识”表缺失；0331 的 `heading` 文档一处写“相对船艏向方位”，这里按真北顺时针处理。

## 其他

0332 主动刹停及 0211/taskType=80 终点定点值守的新协议语义、启动参数和示例见
[停船与终点值守](README.stop-guard.md)。普通 taskType=16 仍按原航路完成流程回 0052；
taskType=80 到终点进入值守时也回一次 0052，回传 `taskType: 80`、`taskFinish: 2`，表示航路终点到达，不表示微控退出。
值守保持活动，周期状态不重复反馈；0332 主动刹停仍不回 0052。
`0212` 靠离泊有两种执行方式。报文给了 `berthCenterLat`、`berthCenterLon`（靠泊还必须给 `berthHeading`）时按 **矢量平移靠离泊** 执行
（调用决策的 `navigation/berth` 服务，需要 WAM-V 这类能出横向力的船，见 [`docs/wamv-berthing.md`](../../../../docs/wamv-berthing.md)）；
离泊先保持船的当前艏向平移到离泊点，再原地转到 `berthHeading`（可不给，不给就不转）；
`berthCenterLat`、`berthCenterLon` 都为 null 时，离泊（`taskType` 64，旧编码 1/3）以船当前位置为泊位平移离泊（离泊点须在船 0.5～30 米内，否则退回单点航路并告警），其余按 **单点航路** 执行。两种方式都在停稳后回一次 `0052` 并原样带回任务类型：离泊 `taskFinish: 3`，靠泊 `taskFinish: 4`；
协议原文格式（`outBerthLat`/`outBerthLon`/`berthSpeed`）用 `taskType` `63` 抵泊、`64` 离泊、`65` 靠泊，也兼容旧编码 `1`/`2` 和 `3`/`4`；旧 `points` 单点格式收 `63` 抵泊、`64`/`3` 离泊、`65`/`4` 靠泊；
不做锁船。单点航路的示例报文见
[`docs/examples/ladds-0212-single-waypoint.json`](../../../../docs/examples/ladds-0212-single-waypoint.json)。
航路联调时 Windows 中继需显式加上 `-BerthReceiveTopic '0212'`，只改 ROS YAML 不够。

## 0254 完整航路 → 0255 当前航段

人工接管后点"继续行驶"时，后端发 `0254` 完整航路（`travelId` 和按 `taskNo` 分段的经纬度点），航路适配器按当前船位回一条 `0255`，告诉后端船现在在哪个任务段、下一个点是哪个；后端再按 `0255` 把剩下的航段用 `0211` 重新下发，船收到 `0211` 才走。`0254` 只是查询，不会启动导航，也不会打断正在执行的导航。2026-10-21 与前端联调时，后端在回执后 150–260 毫秒内就重发了航段。`0255` 的 `content`：

```json
{"taskIndex": 1, "taskNo": 2, "travelId": 3}
```

- 定位方法：各段按 `taskNo` 顺序连成一条折线，上一段末点到下一段首点的连接边也算在内；找到离船最近的边，这条边的终点就是下一个点。船进入某点的 `waypoint_radius`（`route.yaml` 设为 3 米）就算已经过了这个点；一段的末点已经过了，就报下一段的首点；船还没到起点时，报第一个点。最后一个点不会被算作已过。
- `taskIndex` 的口径和 `0053` 一致：等于这一段里已经过的点数，也就是下一个点在本段里的序号（从 0 起，已与后端确认）。后端按它重发时，新 `0211` 只含剩下的点，之后的 `0053` 按新 `0211` 从 0 数，换算回原航段要加上这个偏移。
- 判断规则看的是"船投影落在哪条边"，不是"离哪个点最近"：船在第 1 点正南、航线往东北走时，沿航线方向看船还没越过第 1 点，报第 1 点。船停在航线拐弯外侧、离两条边差不多远时，结果可能在相邻两个点之间翻转（联调中遇到过两条边只差 2 厘米的情况）。
- 船以 0.5 米/秒以上的速度前进时，用艏向区分往返航线的去程和返程；低速或倒车时只看距离。
- 船位取自 `/otter/odom`（联调时由 0411 解出）。收到 0254 时如果船位已超过 2 秒没更新，就先挂起；10 秒内等到新船位再回复，超时放弃，并在 `/ladds/task_status` 报 `FULL_ROUTE_UNANSWERED`。船离航线超过 100 米时仍回 0255，但会打告警。新到的 0254 会替换还没回复的旧 0254。
- 尚未处理的情况：环线（起点和终点重合）或往返航线的掉头点附近停船时，分不清是刚出发还是快跑完，目前只按几何最近来判断。
- 外层 `head` 由发布节点补上，`packageSeq` 用桥自己的递增序号，不回填 0254 的序号。
- Windows 中继必须同时登记这两个主题：`start_ladds_route_relay.ps1` 已带上 `-FullRouteReceiveTopic '0254' -SegmentSendTopic '0255'`，改用旧中继时收不到 0254。中继没登记 0255 时，ROS 端的发布节点启动时会报错提示，但不会退出，其它主题照常工作。

改了桥的代码后要按下文第 1 节重新构建。仿真按[多航点快速联调](../../../../docs/ladds-multi-waypoint-quickstart.md)起好以后（Windows 中继也要开着：桥连不上中继就起不来，仿真里也就没有 `/otter/odom`），不用联调工具也能自测，直接往航路适配器的 ROS 话题发报文。

两份示例围绕 `user_config.yaml` 的联调出生点 (488, -400)（船头朝北）：[`ladds-0254-full-route.json`](../../../../docs/examples/ladds-0254-full-route.json) 是 `travelId` 3 的完整航路，航段 1 为 (488,-400) → (488,-320) → (568,-320)，航段 2 为 (568,-240) → (488,-240)；[`ladds-0211-full-route-segment-1.json`](../../../../docs/examples/ladds-0211-full-route-segment-1.json) 是同一航次的航段 1（4 节）。各位置的预期回执：

| 船的位置 | 预期 0255 `content` |
| --- | --- |
| 出生点不动 | `{"taskIndex": 1, "taskNo": 1, "travelId": 3}`（起点已在到达半径内，下一个点是正北 80 米处） |
| 发航段 1 的 0211 后，在前 80 米中途用 0332 刹停 | `{"taskIndex": 1, "taskNo": 1, "travelId": 3}` |
| 转过 (488,-320) 往东开时刹停 | `{"taskIndex": 2, "taskNo": 1, "travelId": 3}` |
| 航段 1 跑完、停在 (568,-320) 的 3 米内 | `{"taskIndex": 0, "taskNo": 2, "travelId": 3}`（差几米没到时仍报 `taskNo` 1、`taskIndex` 2） |

```bash
# 在仓库根目录执行；ROS 域要与联调仿真一致（默认 42）
source /opt/ros/humble/setup.bash && source install/setup.bash
export ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=1
ros2 topic echo /ladds/segment_tx &
ros2 topic pub --once /ladds/full_route_rx std_msgs/msg/String \
  "{data: '$(tr -d '\n' < docs/examples/ladds-0254-full-route.json)'}"
```

## 0054 航控推力

航控在唯一推进输出口把归一化左右桨命令经 0924 推力分配器换算为桨角与转速，发布 `/otter/thrusters/vector_cmd`（`usv_navigation_interfaces/ThrusterCommand`）。`route.yaml` 的 `thrust_send_topic: "0054"` 使发布节点订阅它并发到 LaDDS `0054`，外层同样带 `head`，`content` 为暂定格式：

```json
{"mode": 0, "left_angle": 0.0, "left_rpm": 283.4, "right_angle": 0.0, "right_rpm": 301.2}
```

- 桨角单位弧度、0 指向船艏；转速单位 rpm，带符号，正值沿桨角方向推。正桨角表示推力方向由船艏转向左舷（俯视逆时针），这是本工程 ROS 侧的约定，实船执行端的桨角正方向需与之核对。固定桨船型 `mode` 恒为 0、桨角恒为 0；仿真船型为 WAM-V（两台全回转桨）且横向力需求非零时 `mode` 为 1，桨角不超过 ±45°，倒推用负转速。
- 航控每拍（10 Hz）都发，空闲时就是零推力；命令到达即转发，只保留最新一条，中继回执卡住后不会补发旧命令。
- 看门狗：超过 `thrust_timeout_sec`（0.5 s）收不到有效航控命令，或航控尚未启动时，每 0.1 s 发一次零推力，直到命令恢复。
- 执行端须自行实现 0.5 s 收不到 0054 即归零；桥、中继或网络中断时只有这一层能兜底。
- `start_ladds_relay.ps1` 默认 `-ThrustSendTopic '0054'`，启动行末尾列出已登记的发送主题；中继未登记 0054 时 ROS 端桥启动即报错退出。不发推力时把 `thrust_send_topic` 设为 `""`，或给中继传 `-ThrustSendTopic ''`（两端都关）。
- 同一 DDS 域中订阅 0054 的实船执行端也会收到仿真算出的推力，仿真联调时注意隔离。

## 当前推荐：0211 多航点航路

已支持按 `points` 原顺序执行 1–255 个必经点。中间点在实测进入 1.5 m 范围后连续切换，最终点停稳后发送一次 0052。每点 `speed` 是进入该点的航段速度（节），允许为转弯和变速提前减速。
航点进度变化时发送 `0053`（`travelId` / `taskIndex`，`taskIndex` 为已到达的航点数，0 表示尚未到达第一个点），语义见[多航点快速联调](../../../../docs/ladds-multi-waypoint-quickstart.md)第 5 节。

启动、构建和三点报文见 [多航点快速联调](../../../../docs/ladds-multi-waypoint-quickstart.md)。使用新的 `start_ladds_route_sim.bash` 和 `start_ladds_route.bash`，两端均加载多航点 overlay；新增 ROS 消息需要一起更新决策、控制和适配器。

下面保留通信桥及早期单点联调说明。

本船导航 `0411` 的接入见 [LaDDS 0411 本船导航](../../../../docs/ladds-0411-quickstart.md)。
ROS 图里节点：`/usv_ladds_rx` 接收，`/usv_ladds_tx` 发布，
`/usv_ladds_route` 航路适配，`/usv_ladds_radar` 把仿真激光雷达扫描编成 0141。
`rx`/`tx` 同进程、共用一个 LaDDS 句柄；`tx` 使用 `use_global_arguments=False`，
避免被同一进程的 `__node` 改名。

障碍物/目标运动 `0141` 的接入见 [LaDDS 0141 目标运动联调](../../../../docs/ladds-0141-quickstart.md)。
`route.yaml` 按"只收不发"配置 0141：接收节点订 0141，剥外壳后把业务对象转到 `/ladds/targets`，
并用解 0411 的同一个原点把目标画成障碍栅格 `/otter/ladds/obstacle_grid`，由感知 costmap 的
`ladds_obstacle_layer` 叠加（LaDDS 启动入口会打开感知的 `ladds_obstacles`）。
`usv_ladds_radar` 仍随 `bridge.launch.py` / `route.launch.py` 启动，把仿真激光聚类成 0141 目标；
`route.yaml` 把它的输出改到 `/ladds/lidar_targets`，不再发到 LaDDS，`bridge.yaml` 仍写 `/ladds/obstacle_in` 走上行。

单段航渡已增加独立入口：见 [0211 单段航渡联调](README.single-leg.md)，包含给定经纬度原点、4节速度、任务执行及0052完成反馈。

当前实测链路：**Windows LaDDS SDK 1.0.5 → 本机 TCP → WSL Ubuntu 22.04 / ROS 2 Humble**，双向可用。1.0.5 不需要授权文件；中继默认加载 `local\ladds\LaDDS.dll`，1.0.5 之前的旧版 SDK（没有 `LaDDS_Init`）启动即报错。

用户联调配置：DDS 数据域 **1**、主题字符串 **`0211`**、**`0212`**、**`0254`**、**`0331`**、**`0332`**、**`0051`**、**`0052`**、**`0053`**、**`0054`**、**`0255`**、**`0411`** 和 **`0141`**（均保留前导零）、QoS **尽力传输 / best_effort**、IP 留空使用活动接口。报文为可按 UTF-8 解码的 JSON，现场样本含 `head` 与 `content`。桥接原样接收 0211/0212/0254/0331；发出的 `0051`、`0052`、`0053`、`0054`、`0255`、`0411`、`0141` 在 LaDDS 上带 `head`（`sendPlatform` 1001、`recvPlatform` 1001、`packageType` 0、递增 `packageSeq`、发出时刻 `time`）和 `content`。`0411` 由发布节点把 `nav_msgs/Odometry` 编成 JSON，由接收节点再解回 odom；`0141` 收到后剥外壳解到 `/ladds/targets`，并画成障碍栅格供 costmap 使用。

感知、决策、航控的心跳从 `0051` 出去。`content.code` 分别为 `perception`、`decision`、`control`；`content.state` 为 0（未启动或未正常工作）或 1（已启动且正常工作）。发布节点订阅 `/otter/navigation/heartbeat`，约每秒每个模块一条，状态变化时立即再发。任务完成仍走 `0052`，报文是 `travelId` / `taskFinish`。

## 为什么有 Windows 中继

Windows 上的 SDK 1.0.5 不需要授权就能创建通信句柄并收发。早先提供的麒麟 Linux SDK 在 Ubuntu 中直接加载报告 `undefined symbol: SSL_CTX_free`；在单独探针进程预加载现有 `libssl.so.3` 后能读取版本，但创建句柄仍报告授权失败。未修改或复制厂商授权。

因此当前默认 `backend=tcp`：Windows 使用有效 SDK，WSL 仅运行 ROS 适配。TCP 是本机部署连接，不是将 ROS 2 底层 RMW 换成 LaDDS。Linux 兼容 SDK/授权齐备后，可使用已保留的 `backend=native`。

## 1. 构建一次

在 WSL 的 Bash 中，项目根目录执行：

```bash
source /opt/ros/humble/setup.bash
colcon build --base-paths src/core/communication_module/usv_ladds_bridge \
  --packages-select usv_ladds_bridge --cmake-args -DBUILD_TESTING=ON
```

构建只需要 ROS 2、ament_cmake_python、标准消息和 Python 标准库，不链接厂商 SDK。厂商 DLL/许可证保留在原目录，不放入仓库。

## 2. Windows 启动 LaDDS 中继

在项目根目录的 PowerShell 中执行，终端保持运行：

```powershell
.\scripts\start_ladds_relay.ps1
```

脚本默认读取本机原有联调工具的 DLL，自动选择 Windows 的 WSL 虚拟网卡作为 TCP 监听地址。2026-09-15 实测地址是 `172.27.128.1:17880`，WSL 地址是 `172.27.138.43`；重启后地址可能改变。

若需指定配置：

```powershell
.\scripts\start_ladds_relay.ps1 -ListenAddress '172.27.128.1' -DomainId 1 -Topic '0211' -Qos best_effort
```

`-LibraryPath`、`-PythonExe` 可指定本机 SDK 和 Python。SDK 需要的工作目录由脚本切换为 DLL 所在目录。

中继只允许一个活动 TCP 客户端，绑定本机 WSL 网卡，不应暴露到公共网络；此初版没有远程认证或 TLS。DDS `--encryption` 与 TCP 加密无关。WSL 连接断开后，中继允许新的客户端连接；ROS 节点需要重新启动，不自动重连。

## 3. WSL 启动 ROS 桥

另开 WSL 终端，在项目根目录执行：

```bash
export ROS_DOMAIN_ID=196
export ROS_LOCALHOST_ONLY=1
bash scripts/start_ladds_bridge.bash
```

脚本默认用 WSL 默认网关作为 Windows 中继 IP，也可以显式指定：

```bash
bash scripts/start_ladds_bridge.bash 172.27.128.1
```

正常启动会显示 `LaDDS bridge started (rx; TCP relay ... version 1.0.5)`。若端口已被占用，先检查是否已有本桥运行，不要重复启动中继。

`ROS_DOMAIN_ID=196` 是本轮隔离测试域，**不要求与 LaDDS 域 1 相同**。需要与现有 ROS 节点同域时，可由你明确选择相同 ROS 域，但本桥仍仅使用 `/ladds/*` 测试话题。

本轮工具验证使用独立安装区 `/tmp/usv_ladds_20260915/install`，没有修改原仿真安装区。直接复用该安装区时，在运行脚本前添加：

```bash
export LADDS_INSTALL_BASE=/tmp/usv_ladds_20260915/install
```

该临时目录若被清理，重新按第 1 步构建即可。也可手动加载 overlay 后直接启动：

```bash
source /opt/ros/humble/setup.bash
source /tmp/usv_ladds_20260915/install/setup.bash
ros2 launch usv_ladds_bridge bridge.launch.py relay_host:=172.27.128.1
```

## 4. 观察收到的 JSON

第三个 WSL 终端：

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=196
export ROS_LOCALHOST_ONLY=1
ros2 topic echo /ladds/rx
```

此时在联调工具里持续发送到域 1、主题 `0211`，应看到原样 JSON。ROS CLI 输出外层 `data:` 是 `std_msgs/msg/String` 的字段，里面才是原始 JSON。

| ROS 话题 | 类型 | 用途 |
| --- | --- | --- |
| `/ladds/tx` | `std_msgs/msg/String` | UTF-8 文本发到默认 LaDDS 发送主题（单腿配置为 `0052`） |
| `/ladds/progress_tx` | `std_msgs/msg/String` | 航路适配器给出的 0053 裸 JSON，发布节点补 `head` 后发到 `progress_send_topic`（默认 `0053`） |
| `/otter/thrusters/vector_cmd` | `usv_navigation_interfaces/msg/ThrusterCommand` | 航控桨角/转速命令，发布节点编码并补 `head` 后发到 `thrust_send_topic`（航路配置 `0054`） |
| `/otter/navigation/heartbeat` | `usv_navigation_interfaces/msg/ModuleHeartbeat` | 感知、决策、航控的心跳；发布节点按模块编成 `0051` 并补 `head` 后发出，约每秒每模块一条，状态变化时立即补发 |
| `/ladds/rx` | `std_msgs/msg/String` | LaDDS `0211` 收到的有效 UTF-8 文本 |
| `/ladds/berth_rx` | `std_msgs/msg/String` | LaDDS `0212` 收到的有效 UTF-8 文本 |
| `/ladds/stop_rx` | `std_msgs/msg/String` | LaDDS `0332`：不看内容，固定发 `{}` |
| `/ladds/position_hold_rx` | `std_msgs/msg/String` | LaDDS `0331` 收到的有效 UTF-8 文本 |
| `/ladds/track_rx` | `std_msgs/msg/String` | LaDDS `0221`（目标跟踪）收到的有效 UTF-8 文本 |
| `/otter/perception/track_targets` | `usv_navigation_interfaces/msg/TrackedTargetArray` | `usv_ladds_targets` 由 0141 转出的目标列表，只供 0221 目标跟踪按批号找目标，不参与动态避碰 |
| `/ladds/full_route_rx` | `std_msgs/msg/String` | LaDDS `0254` 收到的有效 UTF-8 文本，航路适配器据此回 0255 |
| `/ladds/segment_tx` | `std_msgs/msg/String` | 航路适配器给出的 0255 裸 JSON，发布节点补 `head` 后发到 `segment_send_topic`（航路配置 `0255`） |
| `/ladds/task_status` | `std_msgs/msg/String` | 航路适配器的执行状态 JSON（状态、原因、航点进度、警告等），只在 ROS 内观察，不发到 LaDDS |
| `/otter/odom_gt` | `nav_msgs/msg/Odometry` | 仿真真值里程计；发布节点编成 `0411` 发出，同时回灌到 `/ladds/ownship` |
| `/ladds/ownship` | `std_msgs/msg/String` | 发布节点编出的 0411 JSON；接收节点订阅后解 odom |
| `/otter/odom` | `nav_msgs/msg/Odometry` | 接收节点把 0411 解回的内部里程计 |
| `/ladds/obstacle` | `std_msgs/msg/String` | 发布节点转发的 0141 JSON；接收节点再订（`route.yaml` 已关闭这条回灌） |
| `/ladds/targets` | `std_msgs/msg/String` | 接收节点解回的 0141 业务对象（已去掉 `head`/`content` 外壳） |
| `/otter/ladds/obstacle_grid` | `nav_msgs/msg/OccupancyGrid` | 接收节点按 0411 同一原点把 0141 目标画成的障碍栅格，transient_local，每包整张替换；costmap `ladds_obstacle_layer` 订阅 |
| `/otter/sensors/lidars/lidar/scan` | `sensor_msgs/msg/LaserScan` | 仿真激光雷达，0141 雷达适配器输入 |
| `/ladds/obstacle_in` | `std_msgs/msg/String` | 发布节点发送到 0141 的 JSON；`bridge.yaml` 下由雷达适配器写入 |
| `/ladds/lidar_targets` | `std_msgs/msg/String` | `route.yaml` 下雷达适配器的输出，不转发到 LaDDS |
| `/ladds/tx_bytes` | `std_msgs/msg/UInt8MultiArray` | 原始字节发送 |
| `/ladds/rx_bytes` | `std_msgs/msg/UInt8MultiArray` | 每包原始字节，包括 NUL 和非 UTF-8 |
| `/ladds/rx_info` | `std_msgs/msg/String` | JSON 格式的域、主题、src/dst 和长度 |

有效文本包会同时出现在 `/ladds/rx` 与 `/ladds/rx_bytes`，表示同一份数据的两种观察形式，不是 DDS 重复收包。非 UTF-8 只出现在字节和元信息话题，不做有损替换。

## 5. ROS 发给联调工具

工具订阅域 1、主题 `0211`、尽力传输。在具有上述 ROS 环境变量的终端执行：

首次启动时应先让双方完成 DDS 发现，并用持续的低频测试消息确认已能接收。注册主题成功不等于远端已匹配；本轮同时启动时的少量早期测试消息没有被新 DDS 进程收到，先启动独立 DDS 端、再发测试标记后往返通过。Best Effort 不会补发发现完成前丢失的首包。

```bash
ros2 topic pub --once /ladds/tx std_msgs/msg/String \
  "{data: '{\"bridge_test\":\"hello_from_ros2\"}'}"
```

在工具中检查 `bridge_test` 标记。这不是航行任务报文。桥不会自动发送或把 RX 转发回 TX；若收发使用同一 DDS 主题，自己发送的消息也可能被本地订阅者收到，不能仅用这种回环证明另一端已收到。

ROS 发布成功只代表提交给 ROS；TCP 的 `sent` 响应代表 SDK 的 `LaDDS_SendEx` 返回成功，不代表业务对端执行成功。应用级 ACK、任务重试和去重不在本阶段范围内。正式验收应像本轮一样用独立 DDS 订阅端核对唯一标记。

## 停止与排错

- 分别在 ROS 桥、中继所在终端按 Ctrl+C。只停止本桥，不执行 `killall` 等全局进程清理。
- `Connection refused`：Windows 中继未运行，或 IP/端口不匹配。
- `relay disconnected`：检查中继终端错误，修复后重启 ROS 桥。
- 如果工具暂停发送，`ros2 topic echo` 保持等待属于正常现象；不要用历史包中不变的时间戳判断链路是否断开。
- `LaDDS_Create 返回空句柄`：核对 DLL 是否为 1.0.5、位数和依赖库；`LaDDS_Init 数据域 N 失败`：核对绑定 IP 和网络（1.0.5 数据域最大 232）。
- 收不到数据：先确认工具确实正在发送，域为 1、主题是字符串 `0211`、QoS 尽力传输。工具显示“添加订阅”本身不表示它在发布。
- TCP 模式的 DDS 域、主题和 QoS 以 **Windows 中继参数**为准；ROS 同名参数仅对 native 后端生效。
- 队列默认最多 100 包，满时丢弃新包并计数，适用于本轮低频通信检查；不是可靠任务队列，也不提供状态新鲜度保证。
- 中继逐包日志：中继把收到的每包（高频的 `0411`、`0141` 除外）记一行时间、主题、长度、是否入队（队列满被丢时标 `DROPPED`）和报文开头，桥连上、断开也各记一行；同时打在中继窗口里，并追加到 `%LOCALAPPDATA%\usv_ladds\relay_packets.log`（启动行末尾会打出路径，可用 `-PacketLog` 改位置）。报文"发了没反应"时先查这里：没有这包就是没到中继，有而桥上没有就是中继到桥这一段的问题。

## 代码和测试

- `ladds_client.py`：ctypes 参数、句柄和回调生命周期，按长度复制原始字节。
- `wire.py` / `relay.py` / `tcp_client.py`：本机 TCP 长度前缀报文、SDK 收发结果及连接管理。
- `bridge_node.py` / `config.py`：ROS 消息适配与参数校验。

从项目根目录执行单元测试：

```bash
python3 -m pytest -q src/core/communication_module/usv_ladds_bridge/test
```

单元测试使用 SDK 替身及真实本机 socket，不能替代厂商互通测试。真实抓包、ROS 接收以及独立 DDS 订阅端证据见项目 `docs/validation/ladds-communication-20260915/`。
