# 动态避碰算法说明

动态避碰是决策规划进程里的一层（`collision_avoidance` 包，纯 Python）。它按目标船将来的位置判断会遇和碰撞风险，
需要时选一个提前、明显、整段执行的避让机动，再由 LOS 沿机动折线生成参考轨迹。会遇局面、让路/直航责任和风险等级
按 COLREGs 第 8、13–19 条和 GB/T 46851—2025 判定。没有目标时，规划结果与关闭避碰完全相同。

本文的参数默认值是包里的通用默认值；CCS 场景整体放大到海里、分钟量级，取值见 `ccs-platform.md` 的“动态避碰”一节。

## 1. 接口

| 话题 | 方向 | 内容 |
|---|---|---|
| `perception/targets`（本船命名空间下） | 目标来源 → 决策 | `usv_navigation_interfaces/TrackedTargetArray`。每条消息是某一时刻的**完整**目标快照（没列出的视为不在视野内）；`header.frame_id` 必须是本船 map，`header.stamp` 是测量时刻。每个目标有跨帧稳定的 `id`、地图系 `x/y`（米）、对地 `vx/vy`（米/秒）、外接圆 `radius`（米）、`length/width`、`category`。CCS 里由 `usv_ladds_targets` 把 0141 转成这个话题 |
| `collision_avoidance/safety_distance` | 适配节点 → 决策 | `std_msgs/Float64`（锁存），运行中替换安全会遇距离（米），见第 9 节 |
| `avoidance_path` | 决策 → 显示 | `nav_msgs/Path`：正在执行的避让折线，没有机动时为空 |
| `navigation_status` 的 `avoidance` 字段 | 决策 → 监控 | 见第 10 节 |

## 2. 每次规划的流程

1. **抹掉运动目标。** 规划和扫掠检查用的代价地图，先按“目标半径 + `mask_margin`”抹掉运动目标此刻的痕迹。运动目标改由
   本层按预测处理；对地速度低于 `static_speed` 的目标按静止物留在地图里，由全局规划绕行。
2. **照常规划原航线**（A* + LOS），得到“原航线”。
3. **战术决定**（第 3～8 节）：判断会遇与风险，决定沿原航线、保持当前机动、换新机动或平滑回航线。
4. **生成并复核轨迹**：选中的机动交给 LOS 沿折线生成参考轨迹，经整船扫掠检查和独立安全复核（第 7 节）后发布。
5. **容错**：避碰环节自身的任何异常都不中断导航。输入或参数异常时照常规划、不抹地图；决策或机动轨迹出错时沿原航线结果。
   两种情况都在诊断里记下 `error`，决策计数并告警。

避碰记忆（当前机动、会遇记录、风险等级、目标快照）跨规划周期保存，换任务时清空。某一帧漏检、但快照未过 `target_timeout`
的目标按匀速外推继续参与判断。

## 3. 目标与预测

- **筛选**：丢掉过期（超过 `target_timeout`）的快照和 `consider_range` 以外的目标；同一编号只留最新一条，按距离最多取
  `max_targets` 个。
- **多模式预测**：匀速直线（CV）之外，另有左、右两个协调转弯模式（CTRV）：以 `prediction_turn_rate_deg` 转过
  `prediction_turn_angle_deg` 后直航，两个转弯模式合计概率 `prediction_turn_probability`。静止目标只有匀速模式。
- **不确定度**：目标状态（位置、航速、航向）的一倍标准差 `position_sigma`、`speed_sigma`、`course_sigma_deg`，用确定性
  西格玛点传播到各预测时刻；预测从测量时刻起算，数据越旧协方差越大。两船距离按视线方向的标准差近似成正态分布，
  求出安全域被突破的概率。标准差和转弯概率都设为 0 时，就是确定值的匀速外推。
- **动态安全域**：本船在目标船首方向时，要求距离放大 `(bow_domain_factor − 1) × safety_distance × max(0, cos β)`
  （β 为“目标指向本船”的方向与目标航向的夹角）；正横及船尾方向不放大。

这些标准差和模式概率是配置的先验，不是从量测估出来的；目标若有跟踪器给出协方差，应换成实测值。

## 4. 会遇局面与责任

**进入会遇**：按本船打算的运动（没有机动时取原航线方向与计划航速）直线外推，DCPA 小于“期望距离 × `encounter_dcpa_factor`”
且 0 ≤ TCPA ≤ `encounter_tcpa`；或原航线推演的最近距离进入“期望距离 × `trigger_factor`”。

**什么时候出手**：进入会遇只是记下局面。`dwa_action_lead` ≥ 0 时（CCS 配置 60 秒），让路对象和静止物要到碰撞危险临界时刻
T(DCRC) 前这么久才算要避让，之前保向保速走航线；保向保速就能在理想距离外驶过的（T(DCRC) 不存在）不用动。一旦决定出手
（有目标到点、直航船紧迫，或正在执行偏置机动），这次行动把所有有风险的让路对象一起考虑，免得只为眼前这条船让清就回归、
半路改平行再转出去。`dwa_action_lead` 为负（默认）时没有这道门，进入会遇就出手。

**分类**按进入时两船的位置和本船艏向，结果锁定到驶过让清（距离拉开到“期望距离 × `release_factor`”以外）或目标消失超过
`forget_time`；本船转向之后局面不因几何变化而改判。顺序如下（相对方位以本船艏向为基准，右舷为负）：

| 局面 | 判定 | 责任 |
|---|---|---|
| 静止物 STATIC | 对地速度低于 `static_speed`、类别为锚泊或搁浅，或关闭了规则（`colregs_enabled: false`） | 只要求净距 |
| 能见度不良 RESTRICTED_VISIBILITY（规则 19） | `restricted_visibility: true` 时所有有风险的运动目标 | 都要避让，没有直航船 |
| 追越 OVERTAKING（规则 13） | 本船在目标正横后 22.5° 以外（`overtaking_sector_deg`）且在接近 | 让路 |
| 让路给特殊船 PRIVILEGED_VESSEL（规则 18） | 目标类别为失控、操纵受限、限于吃水、捕鱼、帆船 | 让路 |
| 被追越 OVERTAKEN（规则 13、17） | 目标在本船正横后 22.5° 以外且在接近 | 直航 |
| 对遇 HEAD_ON（规则 14） | 航向差大于 `180° − head_on_course_deg`，目标在艏向左 `head_on_bearing_deg`（22.5°）、右 `head_on_starboard_deg`（6°）以内 | 让路（向右转） |
| 交叉让路 CROSSING_GIVE_WAY（规则 15） | 目标在本船右舷 | 让路，避免横越其船首 |
| 交叉直航 CROSSING_STAND_ON（规则 17） | 目标在本船左舷 | 直航 |

**GB/T 46851 附录 C 的扇区**：对遇、追越、被追越、静止物按局面；其余按进入时目标的相对方位（顺时针）：6°～67.5° 右舷交叉、
67.5°～180° 右正横、180°～292.5° 左正横、292.5°～350° 左舷交叉，350°～6° 按对遇。扇区用来查安全会遇距离和首次改向角：

- **安全会遇距离** SDA = `safety_distance`（随航速放大后）× 局面系数（`sda_*_ahead`/`sda_*_astern`，附录 B 各局面相对对遇的比值；
  对遇、追越、被追越为 1）× 目标船长系数（`sda_length_breaks_m` / `sda_length_factors`）。
- **理想距离** SDApref =（λ1 + `sda_maneuver_margin`）× SDA，λ1 互见为 1、能见度不良为 2。
- **首次改向角**（附录 A 表 A.1）：对遇 `apparent_head_on_deg`、右舷交叉 `apparent_right_crossing_deg`、右正横
  `apparent_right_abeam_deg`、追越 `apparent_overtaking_deg`，其余局面 `apparent_course_deg`；让路船的首次改向不小于它，
  规划另加 `apparent_margin_deg`（实际执行的改向会比计划小几度）。

## 5. 碰撞风险等级

**GB/T 46851 附录 A 的等级**按数值求解：本船从此刻起延迟若干秒后以可达转艏角速度转过改向角再直航（航速不变，目标匀速）。

- T(DCRC)：以首次改向角改向、仍能在 SDApref 外驶过的最晚开始时刻；
- T(DCQS)：以最大改向角 `gb_max_turn_deg` 改向、仍能在 SDA 外驶过的最晚开始时刻。

还没到 T(DCRC) 为无危险（NO_RISK），T(DCRC) 与 T(DCQS) 之间为碰撞危险（COLLISION_RISK），过了 T(DCQS) 为紧迫局面
（CLOSE_QUARTERS）；那两个时刻两船的距离即 DCRC、DCQS。多船时取 T(DCRC) 最小的目标作为避让重点船。

**概率风险等级**（供显示和告警，选择机动不看它）：按原航线预测，侵入动态安全域的概率达到 `risk_caution_probability` /
`risk_warning_probability` 为 CAUTION / WARNING，进入碰撞净距的概率达到 `risk_danger_probability` 为 DANGER，且在
`risk_emergency_time` 秒内为 EMERGENCY；升级立即生效，降级要持续 `risk_hold_time` 秒。

## 6. 候选机动（默认局部规划 `local_planner: dwa`）

候选是本船可达的“航速—转艏角速度”窗口里的**整段机动**：

- **偏置平行航线**：以转艏角速度 `dwa_turn_rate` 转出到偏出角（`dwa_offset_angles_deg`）→ 沿与原航线平行的航向直航 →
  目标预测驶过让清后再走 `dwa_pass_margin_time` 秒航程 → 以 `dwa_return_angle_deg` 平滑转回原航线；艏向按
  `dwa_smooth` × 转弯半径的窗口平滑。航速为原航速 × `dwa_speed_factors`。
- **偏出角**：默认查固定表 `dwa_offset_angles_deg`。`dwa_angle_step_deg` > 0 时（CCS 配置 5°）不查表，每拍在
  [下限, `dwa_angle_max_deg`] 里采样：下限是 `dwa_angle_min_deg`，首次行动时是“改向明显”的要求；另加速度障碍边界算出的“刚好避开”
  的角度（再加 `dwa_tangent_margin_deg`）和此刻相对航线的艏向（不用再转）。先隔档粗采样，再在最好的候选两边细化，粗采样没有
  合格的才把所有档试一遍。
- **横距**：在“需避让目标中最大的（要求距离 + 跟踪余量）”乘 `dwa_offset_scales` 的网格上找第一个可行值，再在相邻两档之间
  二分 `dwa_bisect_steps` 次，取刚好够的横距（最小偏置）。采样偏出角时只细化代价最低的 3 组。
- **转到偏出角后保持**（`dwa_hold_candidates`，CCS 配置打开）：先按一直保持推演，求驶过让清的时刻，那时的横距就是这个候选的横距；
  评价时域内让不清的不算。打开时，评价时域结束还没回到航线的候选另计回航线要多走的航程、耽误的时间和转艏。
- **沿原航线降速**：航速系数 `dwa_slow_factors`。
- **已偏离航线时**：保持此刻横距平行前进（原速或降速）、平滑回航线，也作为候选。
- **紧迫时的急转**：直航船到了出手条件或已进入紧迫局面时，另加一组以 LOS 转艏角速度上限 × `dwa_urgent_turn_fraction`
  转出的候选。
- **舷别**：已有机动时沿用同一舷；本轮会遇已向一舷改过向时沿用该舷；有对遇、交叉等局面时只向右；只有追越或静止物时两舷都试。

另有两个固定候选：原航线、继续当前机动。

## 7. 评价与选择

**推演**：全部候选一起按纯追踪推演 `dwa_eval_horizon` 秒、步长 `dwa_step`，转艏角速度受限，航速按一阶惯性
（`dwa_speed_time_constant`）趋向命令，接近终点按减速度刹停。任务终点之后的时刻不计间距（到点即结束）。

**逐项过关**：

1. **速度障碍预筛**：改向候选第一段的速度在 `min(驶完第一段的时间, velocity_obstacle_time)` 内会进入某个目标的碰撞净距的，
   归入较低的一层。
2. **海事规则**（硬约束，不靠权重）：每个候选算一组规则标志：让路给对遇船、右舷交叉船、右舷特殊船时向左改向；对遇预测为
   右舷对右舷通过；让路时横越直航船或特殊船船首；直航船在出手条件之前做新机动；交叉直航紧迫时向左；能见度不良时为正横前
   的船向左、朝正横或正横后的船改向；首次行动改向不明显；本轮会遇中先向一舷又向另一舷改向。
3. **机会约束**：每条需避让目标的安全域（SDA + 跟踪余量，船首方向放大）被突破的概率不超过 `dwa_breach_probability`；
   不确定度只传播到 `dwa_uncertainty_time`（之后每拍用新量测重规划）。
4. **经济代价**（米）：多走的航程 + `dwa_weight_time` × 耽误的时间按原航速折成的航程 + `dwa_weight_turn` × 累计转艏（弧度）。

**分层**：从高到低取第一层里经济代价最小、又通过门禁的候选。

| 层 | 条件 |
|---|---|
| 0 | 合规、满足机会约束、不在速度障碍里、不造成急转折返 |
| 1 | 同 0，但造成急转折返（状态里 `hook_unavoidable`） |
| 2 | 满足机会约束，但为此背离了方向性规则（须声明，状态里列出 `rule_departure`，即规则 2(b) 的“为避免紧迫危险而背离”） |
| 3 | 合规，需避让目标不进入要求距离本身、不碰撞 |
| 4 | 只要不碰撞 |
| 不可取 | 直航船在出手条件之前的任何新机动；会碰撞的候选 |

**急转折返**（`dwa_hook_gap` > 0 时检查，CCS 配置 90 秒；GB/T 46851 7.3.1 f）：规划器记住本船近期艏向，接上每个候选的推演航向，
切成一段段同向的转弯；相邻两段方向相反、都不小于 `dwa_hook_turn_deg`、中间直航不到 `dwa_hook_gap` 秒，且后一段此刻之后还没转完的，
算这个候选造成折返。它不放宽任何安全约束，只决定排序；已经完全过去的折返不算。

**门禁**（按代价从低到高逐个做，每拍有次数上限）：

- 可达性校核（`reachability_enabled`）：用船模的水平面三自由度模型（推力饱和）再推演，会碰撞的判为不可达。
- 静态障碍：与全局规划同一规则检查代价地图（窗口外按开阔水面），最多 `max_static_checks` 个。
- 独立安全复核：对**要发布的轨迹本身**检查：概率不低于 `review_mode_weight` 的预测模式在 `review_sigma` 倍标准差下，
  两船外接圆之间不小于 `hard_distance`；轨迹末端按减速度刹停的一段同样检查；航速和转艏角速度不超操纵边界；目标数据没有过期。
  每拍最多复核 `max_review_checks` 条。

**保持**：机动开始后 `commit_time` 内只要不碰撞就保持；之后只要仍满足放宽到 `dwa_keep_probability` 的机会约束、预测的通过方式
不违反规则，就整段执行下去，不因代价小幅变化而换（规则 8(b)：避免一连串小幅改动）。同一舷、横距变化不大的调整算同一机动的
细化，保留开始时刻。需避让的目标都已驶过让清后，在回航线、保持横距平行前进、继续当前机动三者中取不形成新危险的代价最小者。

**紧急处置**：没有任何候选通过时，从已生成的轨迹里取复核净距最大的一条作为最小风险参考发布，状态里 `emergency`、
`takeover_request` 为真，决策计数并告警。控制权切换不在本系统里。

## 8. 直航船

直航船保向保速。只有下面任一条成立时才自行避让（GB/T 46851 7.3.1 c、g）：

- 对直航对象已过 T(DCRC)（让路船本该已经行动），且按规划器自己的转弯能力，最晚还剩 `stand_on_lead_time` 秒就来不及在
  “SDA + 跟踪余量”外通过；
- 按船的最大转弯能力已过 T(DCQS)（进入紧迫局面）。

交叉直航船自行避让时不向左转。对一条船的直航义务不妨碍对另一条船的让路。

## 9. 运行中替换安全会遇距离

收到 `collision_avoidance/safety_distance`（米）时，决策把 `safety_distance` 换成它；新距离比启动配置大时，下列时间、长度尺度
按同一比例放大，步数不变、规划耗时相当：`consider_range`、`horizon`、`rollout_step`、`dwa_eval_horizon`、`dwa_step`、
`dwa_point_spacing`、`encounter_tcpa`、`velocity_obstacle_time`、`dwa_uncertainty_time`、`risk_emergency_time`、
`dwa_apparent_window`、`dwa_pass_margin_time`、`dwa_settle_hysteresis`、`dwa_weight_turn`、`stand_on_lead_time`、
`stand_on_action_time`。比启动配置小时只换距离、尺度不缩。跟踪余量、碰撞净距这类与船本身有关的量不变。覆盖值只进规划请求，
参考里的参数快照仍是启动配置。

## 10. 状态上报

`navigation_status` 的 `avoidance` 字段：

| 键 | 含义 |
|---|---|
| `enabled`、`safety_distance`、`targets` | 是否打开、当前安全会遇距离（米）、新鲜目标数 |
| `active`、`maneuver`、`maneuver_detail` | 是否在机动、机动说明、机动参数（偏出角 `offset_deg`、航速系数、开始时刻、方式 `mode`、横距 `lateral`、避让点和回归点） |
| `decision` | 本拍决定：`clear`/`nominal`（沿原航线）、`new`（新机动）、`adjust`（换一个机动）、`commit`/`keep`（保持当前机动）、`parallel`（保持横距平行前进）、`return`/`resume`（平滑回航线、回到原航线）、`emergency`（紧急处置）、`fallback`（没有生成出任何轨迹，沿原航线） |
| `encounters` | 各目标的局面、责任、进入时方位与扇区 |
| `risky`、`targets_detail` | 判为有风险的目标；各目标距离、TCPA、DCPA |
| `nominal_clearance`、`trajectory_clearance` | 原航线 / 所发轨迹预测的最小净距（米） |
| `risk_levels`、`gb`、`gb_level`、`gb_key_ship` | 概率风险等级；各目标的 GB/T 46851 等级、SDA、T(DCRC)、T(DCQS)、DCRC、DCQS；重点船及其等级 |
| `review` | 所发轨迹的独立复核结果 |
| `rule_departure` | 声明的规则背离 |
| `emergency`、`takeover_request` | 紧急处置与人工接管请求 |

## 11. 主要参数

全部在 `common_planner_params.yaml` 的 `collision_avoidance:` 段（键前缀 `collision_avoidance.`），默认值、单位和取值校验见
`collision_avoidance/config.py`，启动后不可在线修改（安全会遇距离除外，见第 9 节）。CCS 的取值写在
`usv_ccs_bridge/config/navigation_overrides.yaml`。

| 参数 | 默认 | 含义 |
|---|---|---|
| `enabled` / `targets_topic` | true / `perception/targets` | 总开关；目标话题 |
| `target_timeout` / `consider_range` / `max_targets` | 2 s / 2500 m / 8 | 快照过期时间；考虑的范围与数量 |
| `static_speed` | 0.3 m/s | 低于此值按静止物处理 |
| `safety_distance` / `hard_distance` / `tracking_margin` | 20 / 5 / 5 m | 要求的会遇净距（两船外接圆之间）；碰撞净距；规划另加的跟踪余量 |
| `safety_time` / `tracking_time` | 6 / 1.5 s | 随计划航速 v 放大：要求净距不小于 6v、跟踪余量不小于 1.5v |
| `prediction_turn_*`、`position_sigma`、`speed_sigma`、`course_sigma_deg` | 3°/s、45°、0.2；2 m、0.1 m/s、3° | 多模式预测与不确定度（第 3 节） |
| `bow_domain_factor` | 1.5 | 船首方向安全域放大倍数 |
| `colregs_enabled` / `restricted_visibility` | true / false | 海事规则开关；能见度不良模式 |
| `head_on_bearing_deg` / `head_on_starboard_deg` / `head_on_course_deg` / `overtaking_sector_deg` | 22.5° / 6° / 30° / 112.5° | 局面判定 |
| `encounter_dcpa_factor` / `encounter_tcpa` | 1.5 / 120 s | 会遇进入门槛 |
| `trigger_factor` / `release_factor` / `forget_time` | 1.0 / 1.2 / 10 s | 进入、解除、遗忘 |
| `sda_*`、`sda_length_*`、`sda_maneuver_margin` | 见 config.py | SDA 的局面系数、船长系数、操纵富余系数（第 4 节） |
| `apparent_*_deg`、`apparent_course_deg`、`apparent_margin_deg` | 20/30/60/10°、30°、10° | 首次改向角 |
| `gb_max_turn_deg` / `stand_on_lead_time` | 90° / 5 s | DCQS 的最大改向角；直航船出手提前量 |
| `local_planner` | `dwa` | 局部规划方法（第 12 节） |
| `dwa_offset_angles_deg` / `dwa_speed_factors` / `dwa_slow_factors` | 40, 55, 70, 90° / 1, 0.7, 0.5 / 0.5, 0.25 | 偏出角；偏置机动航速系数；沿航线降速系数 |
| `dwa_offset_scales` / `dwa_bisect_steps` | 0.6–3.0（8 档）/ 3 | 横距网格与二分次数 |
| `dwa_turn_rate` / `dwa_return_angle_deg` / `dwa_smooth` / `dwa_urgent_turn_fraction` | 0.08 rad/s / 25° / 0.5 / 0.8 | 曲线形状 |
| `dwa_eval_horizon` / `dwa_step` / `dwa_uncertainty_time` | 180 / 1 / 30 s | 评价时域、步长、不确定度传播时长 |
| `dwa_breach_probability` / `dwa_keep_probability` | 0.15 / 0.3 | 机会约束；保持机动时放宽到的值 |
| `dwa_weight_time` / `dwa_weight_turn` | 1 / 20 m/rad | 经济代价 |
| `dwa_action_lead` | -1 s（不用） | 到 T(DCRC) 前多久才出手 |
| `dwa_angle_step_deg` / `dwa_angle_min_deg` / `dwa_angle_max_deg` / `dwa_tangent_margin_deg` | 0（用固定表）/ 10° / 90° / 3° | 偏出角采样 |
| `dwa_hold_candidates` | 关 | “转到偏出角后保持”的候选与回航代价 |
| `stand_on_turn_deg` | 0（按最大偏出角）| 直航船按“以这个角度转还来得及的最后时刻”出手 |
| `dwa_hook_gap` / `dwa_hook_turn_deg` | 0 s（不查）/ 30° | 急转折返的判定 |
| `dwa_point_spacing` / `dwa_return_offset` / `dwa_done_distance` / `dwa_pass_margin_time` / `dwa_apparent_window` / `dwa_settle_hysteresis` | 2 m / 3 m / 5 m / 5 s / 60 s / 10 m | 执行折线点间距、偏离多少才回航线、机动结束判定、让清后再走的航程、首次改向的判定窗口、让清后改回航线的迟滞 |
| `commit_time` / `mask_margin` / `max_static_checks` | 5 s / 4 m / 24 | 机动最短保持；抹地图余量；静态复核上限 |
| `risk_*` | 0.1 / 0.5 / 0.5、30 s、5 s | 概率风险等级（第 5 节） |
| `review_mode_weight` / `review_sigma` / `max_review_checks` | 0.25 / 2 / 6 | 独立安全复核 |
| `reachability_enabled` / `reachability_candidates` / `reachability_thrust_limit` | true / 6 / 1.0 | 三自由度可达性校核 |
| `velocity_obstacle_enabled` / `velocity_obstacle_time` | true / 60 s | 速度障碍预筛 |

## 12. 其他局部规划方法

`local_planner` 另有三种，只作对照，没有按 CCS 的尺度调过，不建议使用：`vo_v1`（会遇状态机 + 速度障碍选保持航向）、
`dwa_v1`（转艏角速度采样的两段式机动）、`sbmpc`（改向角 × 航速 × 保持时间的候选机动推演，参数为 `course_offsets_deg`、
`speed_factors`、`hold_times`、`weight_*` 等）。它们与默认的 `dwa` 共用目标预测、会遇分类、规则标志和独立复核。

## 13. 限制

- 目标预测的模式概率和标准差是配置的先验；目标转向时靠每拍重新评估跟上。
- 他船按“不配合”处理：不预测对方按规则让路，对遇时本船独自完成全部避让。
- 规则 6（安全航速）、9（狭水道）、10（分道通航）没有实现：需要海图里的航道和分隔带信息。规则 18 靠目标的 `category`；
  能见度不良靠参数手动切换。
- 多航点航线上，避让机动必须在下一个航点之前回到航线（航点是必经的）。离转向点太近、偏置放不下时只能沿航线降速。
- 只在仿真和仿冒平台上验证过，没有用真实雷达或后端数据跑过。
