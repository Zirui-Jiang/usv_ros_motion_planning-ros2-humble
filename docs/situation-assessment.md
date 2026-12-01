# 态势判断逻辑说明

本文说明动态避碰里“态势判断”这一段的完整逻辑：从收到目标开始，到判定会遇局面、责任和风险等级，再到决定本拍要不要机动。
候选机动怎么生成、怎么选，见 [dynamic-collision-avoidance.md](dynamic-collision-avoidance.md) 第 6～8 节。

**对应版本**：`delivery/ccs` 工作树的当前状态（提交 4b92273 加未提交改动）。主工作树（`feature/wamv-berthing`）没有
`collision_avoidance` 包。已导出的现场包 v11 更早，不含第 9 节的出手时机门、0141 首帧先不发和舷别随局面作废。

文中没有标注“CCS”的数值都是包内默认值，CCS 的取值见第 12 节。

## 1. 总览

态势判断回答四个问题：哪些目标要考虑、有没有碰撞风险、是什么局面由谁让路、现在要不要动。决策的规划定时器默认 5 Hz
（`navigation.planning_frequency`），每拍走一遍下面的流程；上一拍没算完时只保留最新的一份请求。

```text
0141 报文 → 目标快照（编号、位置、对地速度、半径）
    │  筛选：未过期、在探测范围内、按距离取最近 8 条
    ▼
明显无冲突？ ──是──→ 沿原航线，后面都不做
    │ 否
    ▼
进入会遇判断：这条目标有没有碰撞风险（risky）
    ▼
局面分类并锁定：对遇 / 交叉 / 追越 / 被追越 / 静止物 → 让路、直航或无责任
    ▼
查距离：按扇区得到安全会遇距离 SDA 和理想距离 SDApref
    ▼
算风险等级：T(DCRC)、T(DCQS) → 无危险 / 碰撞危险 / 紧迫局面
    ▼
决定要不要动：得出本拍需要避让的目标（need）
    ├─ 为空：沿原航线（已偏离则回航线）
    └─ 非空：按局面限定舷别、改向下限和规则，搜索机动
```

会遇记录、风险等级、当前机动、舷别和目标快照保存在避碰记忆（`Memory`）里跨拍传递，换任务时清空。

## 2. 输入

**目标**。CCS 链路上，0141 报文由 `TrackConverter` 转成目标：

- 编号优先用批号（`b<批号>`），其次 MMSI（`m<MMSI>`），都没有时用序号（`i<序号>`）。
- 报文带非零航速时用报文的 `absSpeed`、`absCourse`；否则用同一批号前后两帧的位置差估计，并做系数 0.5 的一阶平滑。
- 速度还不知道时（报文没给、也没有前一帧），这一帧先不发（`hold_unknown`），否则会被当成静止物。
- 半径取半对角线和 `threatingRadius` 中较大的。

决策收到后再做一次筛选（`select_targets`）：丢弃龄期超过 `target_timeout`（2 秒）或来自未来 1 秒以上的快照，同一编号只留最新的，
去掉 `consider_range`（2500 米）以外的，按距离取最近的 `max_targets`（8）条。上一拍记忆里未过期的快照也参与筛选，所以漏检一两帧的
目标会按匀速外推继续参与判断。目标按匀速外推到当前时刻。

**本船的两个方向**。局面分类和风险计算用的本船方向不同，这是读代码最容易混淆的地方：

| 用途 | 本船方向 | 本船航速 |
|---|---|---|
| 局面分类（第 5 节） | 实际运动方向：艏向 + 漂角 `atan2(v, u)`；航速低于 `static_speed` 时用艏向（`encounter_reference: course`） | 打算的航速（见下一行） |
| 风险外推、T(DCRC)、T(DCQS) | 没有机动或正在回航线：航线前方 max(10, 5×航速) 米处的方向；偏置机动中：此刻艏向 | 没有机动或回航线中：max(此刻航速, 计划航速)；偏置机动中：此刻航速 |

局面按实际运动方向定，是因为船还没转上航线时按航线方向判，会把正前方对驶的来船判成交叉。风险按打算的运动算，是因为要回答“照计划走下去
会不会出事”。

## 3. 提前放行

下面两种情况不做后续判断，风险等级记为 SAFE，只更新已有的会遇记录（可能解除）：

- 没有目标、航线为空或计划航速为 0。
- 没有在执行机动、船在航线上（横距小于 `dwa_return_offset`），并且沿原航线理想推进时，所有预测模式下离目标的距离减去 3 倍标准差，
  都大于“期望中心距 × `trigger_factor` + 船首扩张量 + 10 米”。

这时诊断里没有 `gb` 字段，属于正常现象。

## 4. 进入会遇（有没有碰撞风险）

先定义**期望中心距** = 本船半径 + 目标半径 + `safety_distance` + `tracking_margin`。满足下面任意一条，目标就是有风险目标（`risky`）：

| 条件 | 内容 | 用来覆盖 |
|---|---|---|
| A | 按打算的运动直线外推，DCPA < 期望中心距 × `encounter_dcpa_factor`（1.5），且 0 ≤ TCPA ≤ `encounter_tcpa`（120 秒，CCS 900 秒） | 远距离的直线冲突 |
| B | 此刻距离已小于期望中心距，且 TCPA > 0 | 已经很近、仍在接近 |
| C | 沿原航线推演（含转向点，匀速目标），最近距离 < 期望中心距 × `trigger_factor`（1.0）；期望中心距按预测时间每秒增加 `uncertainty_growth` | 转向点之后才出现的冲突 |

进入会遇只表示记下局面，不等于马上机动。什么时候动由第 9 节决定。

## 5. 局面分类

只对新进入会遇的目标分类一次，按下面的顺序取第一个成立的：

| 顺序 | 局面 | 判定 | 责任 |
|---|---|---|---|
| 1 | 静止物 `STATIC` | 对地速度 < `static_speed`（0.3 米/秒）、类别为锚泊或搁浅，或关闭了规则 | 无（只要求距离） |
| 2 | 能见度不良 `RESTRICTED_VISIBILITY`（规则 19） | `restricted_visibility: true` | 让路 |
| 3 | 追越 `OVERTAKING`（规则 13） | 本船在目标正横后 22.5° 以外（本船相对目标船首的方位绝对值 > 112.5°），且两船在接近 | 让路 |
| 4 | 特殊船 `PRIVILEGED_VESSEL`（规则 18） | 目标类别为失控、操纵受限、限于吃水、捕鱼、帆船 | 让路 |
| 5 | 被追越 `OVERTAKEN`（规则 13、17） | 目标在本船正横后 22.5° 以外，且两船在接近 | 直航 |
| 6 | 对遇 `HEAD_ON`（规则 14） | 航向差 > 150°，且目标在本船左舷 22.5° 以内（不含）或右舷 6° 以内 | 让路（向右） |
| 7 | 交叉让路 `CROSSING_GIVE_WAY`（规则 15） | 其余情况，目标在本船右舷 | 让路 |
| 8 | 交叉直航 `CROSSING_STAND_ON`（规则 17） | 其余情况，目标在本船左舷 | 直航 |

“接近”指相对位置与相对速度的点积为负。对遇的左右不对称是有意的：右舷按 GB/T 46851 附录 C 取 6°，再偏一点是右舷交叉，本船同样让路、向右；
左舷取 22.5°，因为按附录 C 的 10° 划分，之外会判成交叉，两船可能都认为自己是直航船，而规则 14(c) 要求有疑问时按对遇。

下面的边界用实际代码核对过（本船 22.8 节、目标距离 8 公里）：

| 目标位置与运动 | 结果 |
|---|---|
| 正前方，反航向 | 对遇 |
| 右舷 5°，反航向 | 对遇 |
| 右舷 7°，反航向 | 交叉让路（右舷交叉扇区） |
| 左舷 20°，反航向 | 对遇 |
| 左舷 25°，反航向 | 交叉直航（左舷交叉扇区） |
| 右舷 45°，向西 12 节 | 交叉让路 |
| 左舷 45°，向东 12 节 | 交叉直航 |
| 正前方，同向 8 节 | 追越 |
| 正后方，同向 35 节 | 被追越 |

## 6. 局面的锁定与解除

局面在进入会遇时定下来，之后不因本船转向或目标改航重判。规则按形成时的几何定责任，让路船不会因为转开了就变成直航船。进入时目标的相对方位
也一起锁定，规则 18 的特殊船在哪一舷按它判断。

解除条件是下面任意一种：

- 两船正在远离，距离 > 期望中心距 × `release_factor`（1.2），且本拍不再是有风险目标。
- 目标消失超过 `forget_time`（10 秒）。
- 换任务。

唯一的改判：原来判成静止物的目标开始运动，按此刻的几何重新分类。解除之后如果再次有风险，也按当时的几何重新分类。

## 7. 距离：SDA 与理想距离

进入时目标的相对方位（顺时针）决定 GB/T 46851 附录 C 的扇区。对遇、追越、被追越、静止物直接按局面；其余按方位：

| 方位 | 扇区 | SDA 局面系数（从目标船尾过） | 首次改向角 ACi |
|---|---|---|---|
| 350°～6° | 对遇 | 1.00 | 20° |
| 6°～67.5° | 右舷交叉 | 1.18 | 30° |
| 67.5°～180° | 右正横 | 1.03 | 60° |
| 180°～292.5° | 左正横 | 1.05 | `apparent_course_deg` |
| 292.5°～350° | 左舷交叉 | 1.10 | `apparent_course_deg` |
| 按局面 | 追越 | 1.00 | 10° |
| 按局面 | 被追越 | 1.00 | `apparent_course_deg` |

三个距离的算法（都是两船外接圆之间的净距，换成中心距要再加两船半径）：

- **SDA** = `safety_distance`（不小于 `safety_time` × 航速）× 局面系数 × 目标船长系数。规划统一按“从目标船尾过”取系数，从船首前过的额外要求由船首扩张
  `bow_domain_factor` 处理。
- **SDApref** =（λ1 + `sda_maneuver_margin`）× SDA。互见时 λ1 为 1，能见度不良时为 2；`sda_maneuver_margin` 为 0.274，所以互见时是 1.274 倍 SDA。
- **硬净距** `hard_distance`：进入即视为碰撞。

## 8. 风险等级

系统里有两套等级，用途不同。

**GB/T 46851 三级**，只对让路和直航的目标计算，参与决策。做法是数值搜索本船“延迟多久开始转向还来得及”：沿打算的方向直航若干秒，以
`los.yaw_rate_max` 转过改向角后再直航，航速不变，目标匀速。

| 量 | 改向角 | 要在什么距离外驶过 | 含义 |
|---|---|---|---|
| T(DCRC) | 第 7 节的 ACi | SDApref | 碰撞危险临界时刻 |
| T(DCQS) | `gb_max_turn_deg`（90°） | SDA | 紧迫局面临界时刻 |

只算右转；追越和被追越两舷都算，取较晚的。特殊值：保向保速就能在界限外驶过，记为“不需要改向”（代码 `NEVER`，状态里为 `null`）；现在开始转也
来不及，记为 −1。等级这样定：

| 等级 | 条件 |
|---|---|
| 无危险 `NO_RISK` | T(DCRC) 不需要改向或 > 0 |
| 碰撞危险 `COLLISION_RISK` | T(DCRC) ≤ 0 且 T(DCQS) ≥ 0 |
| 紧迫局面 `CLOSE_QUARTERS` | T(DCRC) ≤ 0 且 T(DCQS) < 0 |

多船时，T(DCRC) 最小的目标作为避让重点船，整体等级取它的等级。DCRC、DCQS 是两个临界时刻两船沿直线运动时的距离，只用于上报。

**概率五级**，对所有筛选出的目标计算，只用于显示和告警，不参与选择机动。按原航线和多模式预测（匀速 80%，左转、右转各 10%，含位置、航速、航向的
不确定度）计算：

| 等级 | 条件 |
|---|---|
| `SAFE` | 以下都不满足 |
| `CAUTION` | 侵入动态安全域的最大概率 ≥ 0.1 |
| `WARNING` | 侵入动态安全域的最大概率 ≥ 0.5 |
| `DANGER` | 进入碰撞净距的最大概率 ≥ 0.5 |
| `EMERGENCY` | 同 `DANGER`，且首次达到的预测时刻 ≤ `risk_emergency_time`（30 秒） |

升级立即生效，降级要持续 `risk_hold_time`（5 秒）。

## 9. 现在要不要动

这一步得出本拍需要避让的目标集合 `need`。按责任分三类：

**让路对象**

- `dwa_action_lead` < 0（默认）：有风险就避让。
- `dwa_action_lead` ≥ 0（CCS 为 60 秒）：要到 T(DCRC) ≤ `dwa_action_lead` 才避让，在此之前保向保速走航线。T(DCRC) 为“不需要改向”的不避让。

**静止物**：门槛与让路对象相同。由于静止物没有局面，单独按“以 `apparent_course_deg` 改向、在 SDApref 外驶过”计算最晚时刻，两舷都算。

**直航对象**：平时不避让，下面任意一条成立才算紧迫、进入 `need`：

- 已到 T(DCRC)（T(DCRC) ≤ 0），且按规划器的平缓转艏角速度（`dwa_turn_rate`）转过 `stand_on_turn_deg`（CCS 20°，默认 0 表示用最大偏出角）、
  在“SDA + 跟踪余量”外驶过的最晚时刻 ≤ `stand_on_lead_time`（5 秒，CCS 15 秒）。
- T(DCQS) ≤ `stand_on_lead_time`。

**联动规则**（只在设置了 `dwa_action_lead` 时才有意义）：一旦有目标到点、有直航对象紧迫，或正在执行偏置机动，所有有风险的让路对象和静止物一起算作
要避让。否则机动只算到为眼前这条船让清就回归，下一条船到点时又得转出去。

已在执行的机动，其针对的目标只要仍在会遇记录里，就继续留在 `need` 里。

结果：

| `need` 和机动状态 | 本拍行为 |
|---|---|
| 为空，没有机动，在航线上 | 沿原航线，直航船保向保速 |
| 为空，已偏离航线或机动还在收尾 | 回航线、保持此刻横距平行前进、继续当前机动三者一起过规则和机会约束，取代价最小的 |
| 非空 | 进入机动搜索（第 10 节）；已有机动仍满足放宽的约束时优先保持 |

## 10. 判断结果如何约束机动

**舷别**，按下面的顺序取第一个成立的：

1. 正在执行有横距的机动，且舷别锁定没有作废：沿用原舷别。
2. 本轮会遇已向一舷改过向：沿用该舷。
3. `need` 里有追越、静止物以外的局面：只向右。
4. 其余（只有追越或静止物）：两舷都试。

首选舷别找不到可行机动时才评价另一舷，这时要声明背离规则。

**舷别锁定作废**（`dwa_side_by_situation`，默认开）：锁定时记下的局面变了（例如先按静止物避让，随后判成对遇），或者正在向左偏时出现了要求向右的新会遇，
这一拍不再限定在原舷别搜索，换舷也不算规则 8 的换舷。

**首次行动的改向下限**：取各让路对象中最大的 max(ACi, `apparent_course_deg`)，再加 `apparent_margin_deg`。

**每个局面的规则约束**：候选违反时记标志。标志是硬约束，权重改变不了；只有没有合规且安全的候选时，才允许背离方向性规则并声明。

| 局面 | 约束 |
|---|---|
| 对遇 | 不向左改向；预测不得右舷对右舷通过 |
| 交叉让路 | 不向左改向；不横越其船首 |
| 特殊船 | 不横越其船首；它在右舷时不向左改向 |
| 能见度不良 | 正横前的船（本船追越的除外）不向左改向；正横及正横后的船不朝它转 |
| 直航对象（交叉直航、被追越） | 没有紧迫，也没有对其他船的让路义务时，一律不机动；交叉直航采取行动时不向左转 |
| 所有让路局面 | 改向要明显（不小于上面的下限，或降速到一半及以下）；机动中途不换舷 |
| 追越、静止物 | 没有方向要求 |

**距离界限**：`need` 里的目标按“SDA + 跟踪余量”，其余按 SDA；直航对象不做船首扩张。

**急转**：有直航对象紧迫，或 `need` 里有目标已到紧迫局面时，另加一组以 LOS 转艏角速度上限 × `dwa_urgent_turn_fraction`（0.8）转向的候选。

## 11. 输出

决策状态 `navigation_status` 的 `avoidance` 字段：

| 字段 | 内容 |
|---|---|
| `encounters` | 各目标的局面、责任、进入时刻、进入时方位、扇区 |
| `risky` | 本拍有风险的目标 |
| `targets_detail` | 各目标的距离、TCPA、DCPA、航速 |
| `gb` | 各目标的等级、SDA、T(DCRC)、T(DCQS)、DCRC、DCQS |
| `gb_level`、`gb_key_ship` | 整体等级和避让重点船 |
| `risk_levels` | 概率五级 |
| `nominal_clearance` | 沿原航线的最小净距 |
| `decision` | 本拍决定，例如 `clear`、`new`、`keep`、`resume`、`emergency` |

CCS 适配节点把 `encounters` 换成 `COLTYP`：对遇报 `headon`，两种交叉报 `cross`，追越报 `overtaking`，被追越报 `overtaken`。静止物、特殊船、能见度不良
没有对应的取值，不上报。出现新目标或某目标局面变化时发一条列出全部会遇目标的报文，只是解除不发。因为第 4 节的进入条件比第 9 节的出手时机早得多，
`COLTYP` 通常远早于机动发出。

## 12. CCS 的取值与算例

CCS 配置在 `usv_ccs_bridge/config/navigation_overrides.yaml`。与态势判断有关的取值：

| 参数 | 默认 | CCS |
|---|---|---|
| `safety_distance` | 20 米 | 926 米（0.5 海里），运行中由 `--sda-nm` 覆盖 |
| `tracking_margin` | 5 米 | 50 米 |
| `hard_distance` | 5 米 | 100 米 |
| `consider_range` | 2500 米 | 20000 米 |
| `target_timeout` | 2 秒 | 5 秒 |
| `encounter_tcpa` | 120 秒 | 900 秒 |
| `dwa_eval_horizon` | 180 秒 | 900 秒 |
| `dwa_action_lead` | −1（关） | 60 秒 |
| `apparent_course_deg` | 30° | 20° |
| `stand_on_turn_deg` | 0（最大偏出角） | 20° |
| `stand_on_lead_time` | 5 秒 | 15 秒 |
| `forget_time` | 10 秒 | 30 秒 |
| `los.yaw_rate_max` | 0.3 弧度/秒 | 0.08 弧度/秒 |

运行中下发的安全会遇距离比配置大时，时间和长度尺度同比放大；比配置小时（例如 0.2 海里）只换 `safety_distance`，其他不变。

下面的算例直接调用 `latest_turn` 计算，用来说明量级，不是闭环仿真结果。条件：`--sda-nm 0.2`（370 米），本船 22.8 节，目标半径 10 米，两船正好对撞。

| 局面 | 目标 | 最早记入会遇（TCPA 900 秒） | 出手（T(DCRC) 前 60 秒） | DCRC | DCQS |
|---|---|---|---|---|---|
| 对遇 | 12 节反航向 | 8.70 海里 | 1.79 海里 | 1.21 海里 | 0.39 海里 |
| 右舷交叉 | 12 节向西 | 6.44 海里 | 1.29 海里 | 0.86 海里 | 0.39 海里 |
| 追越 | 8 节同向 | 3.70 海里 | 1.25 海里 | 1.01 海里 | 0.25 海里 |

## 13. 现有局限

以下都是从代码读出来的，没有专门跑仿真验证。

1. **局面只在进入时判一次，而进入可能很早。** 第 12 节的对遇算例在约 8.7 海里就锁定局面，用的是那一刻的本船方向和目标航向。此后目标改航，只要两船还在接近，
   局面就不会更新。
2. **CCS 链路上“实际运动方向”等于艏向。** 0411 入站时横向速度写死为 0（`inbound_node.py` 第 263 行），漂角恒为 0。进入会遇那一刻艏向摆动，局面可能判错。
3. **T(DCRC)、T(DCQS) 按直线外推。** 第 4 节的条件 C 会沿航线推演到转向点之后，但临界时刻只沿此刻方向直线计算。冲突在下一个转向点之后时，目标已记入会遇，
   T(DCRC) 却可能是“不需要改向”，要等船转上新航段才到点，留给避让的时间可能偏短。
4. **局面和临界时刻都按目标匀速。** 目标转弯只在概率层（机会约束、五级风险）考虑。
5. **目标按距离取前 8 条，不按风险。** 目标很密时，远处的高速目标可能被挤掉。
6. **CCS 链路上有些局面不会出现。** 0141 转换后不带船舶类别，所以特殊船、锚泊、搁浅都不会判出；`restricted_visibility` 在 CCS 配置里没有打开。
7. **兜底分支是交叉。** 不满足追越、被追越、对遇的目标都按左右舷归入交叉，包括没有在接近的目标，例如右舷后方的同向慢船。这类目标一般只有靠第 4 节的条件 C 才会
   进入会遇，实际很少见。

## 14. 代码位置

| 内容 | 位置 |
|---|---|
| 0141 转目标 | [target_tracks.py](../src/core/communication_module/usv_ladds_bridge/usv_ladds_bridge/target_tracks.py) |
| 目标筛选 | [targets.py:69](../src/core/decision_module/collision_avoidance/collision_avoidance/targets.py#L69) |
| 主流程 `decide_dwa` | [dwa_planner.py:532](../src/core/decision_module/collision_avoidance/collision_avoidance/dwa_planner.py#L532) |
| 提前放行 | [tactical.py:841](../src/core/decision_module/collision_avoidance/collision_avoidance/tactical.py#L841) |
| 进入会遇条件 A、B | [vo_planner.py:128](../src/core/decision_module/collision_avoidance/collision_avoidance/vo_planner.py#L128) |
| 进入会遇条件 C | [dwa_planner.py:783](../src/core/decision_module/collision_avoidance/collision_avoidance/dwa_planner.py#L783) |
| 局面分类 | [encounters.py:71](../src/core/decision_module/collision_avoidance/collision_avoidance/encounters.py#L71) |
| 扇区 | [encounters.py:53](../src/core/decision_module/collision_avoidance/collision_avoidance/encounters.py#L53) |
| 锁定与解除 | [encounters.py:117](../src/core/decision_module/collision_avoidance/collision_avoidance/encounters.py#L117) |
| SDA、改向角 | [config.py:576](../src/core/decision_module/collision_avoidance/collision_avoidance/config.py#L576) |
| T(DCRC)、T(DCQS) 求解 | [gb_risk.py:42](../src/core/decision_module/collision_avoidance/collision_avoidance/gb_risk.py#L42) |
| 风险等级计算与直航紧迫 | [dwa_planner.py:818](../src/core/decision_module/collision_avoidance/collision_avoidance/dwa_planner.py#L818) |
| 概率五级 | [risk.py:118](../src/core/decision_module/collision_avoidance/collision_avoidance/risk.py#L118) |
| 出手时机与 `need` | [dwa_planner.py:862](../src/core/decision_module/collision_avoidance/collision_avoidance/dwa_planner.py#L862) |
| 舷别与锁定作废 | [dwa_planner.py:799](../src/core/decision_module/collision_avoidance/collision_avoidance/dwa_planner.py#L799)、[dwa_planner.py:924](../src/core/decision_module/collision_avoidance/collision_avoidance/dwa_planner.py#L924) |
| 规则标志 | [rules.py:66](../src/core/decision_module/collision_avoidance/collision_avoidance/rules.py#L66) |
| `COLTYP` 上报 | [encounter.py:18](../src/core/communication_module/usv_ccs_bridge/usv_ccs_bridge/encounter.py#L18)、[bridge_node.py:492](../src/core/communication_module/usv_ccs_bridge/usv_ccs_bridge/bridge_node.py#L492) |
