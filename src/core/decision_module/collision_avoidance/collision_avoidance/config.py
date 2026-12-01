# 避碰层参数：键、默认值与取值校验。决策与任务模块都把这些键登记到各自的 DEFAULTS（前缀 collision_avoidance.）。
"""Validated parameters of the dynamic collision-avoidance layer.

Distances are metres, times seconds, speeds m/s and angles degrees. Clearances
are measured between the two hulls' bounding circles, so a target of radius
``r`` and the own hull of radius ``r_own`` are ``r + r_own + clearance`` apart
centre to centre.
"""
from dataclasses import dataclass, fields, replace
import math

DEFAULTS = {
    # 总开关；关闭时决策不订阅目标、不改规划结果。
    "enabled": True,
    # 目标列表话题（usv_navigation_interfaces/TrackedTargetArray，本船命名空间下的相对名）。
    "targets_topic": "perception/targets",
    # 目标快照超过这么久（秒）没有更新就丢弃。
    "target_timeout": 2.0,
    # 只考虑这个距离（米）以内的目标，最多 max_targets 个（按距离取最近的）。
    "consider_range": 2500.0,
    "max_targets": 8,
    # 对地速度低于此值（米/秒）的目标按静止物处理：不分会遇局面，也不从代价地图里抹掉。
    "static_speed": 0.3,
    # 要求的会遇净距（米，两船外接圆之间，规则 8(d) 的“安全距离”）；小于 hard_distance 视为碰撞。
    "safety_distance": 20.0,
    "hard_distance": 5.0,
    # 规划时在要求净距上再加的跟踪余量（米）：航控跟踪误差会让实际净距比预测小，验收仍按 safety_distance 判。
    "tracking_margin": 5.0,
    # 随本船计划航速放大（AvoidanceConfig.scaled）：要求净距不小于 safety_time × 航速，跟踪余量不小于 tracking_time × 航速，
    # 避让段最短长度不小于 min_leg_time × 航速，推演步长不大于 max_step_distance / 航速（秒、秒、秒、米）。
    # 低速时（Otter 2 米/秒、WAM-V 4 节）都不起作用，仍是上面的固定值；16 节时要求净距约 49 米、跟踪余量约 12 米。
    "safety_time": 6.0,
    "tracking_time": 1.5,
    "min_leg_time": 4.0,
    "max_step_distance": 4.0,
    # 预测不确定度：期望净距随预测时间每秒增加这么多（米/秒）。
    "uncertainty_growth": 0.05,
    # 目标多模式预测：匀速（CV）之外另有左、右两个协调转弯（CTRV）模式，按 prediction_turn_rate_deg（度/秒）
    # 转到 prediction_turn_angle_deg（度）后直航；两个转弯模式合计概率 prediction_turn_probability，为 0 时只有匀速模式。
    "prediction_turn_rate_deg": 3.0,
    "prediction_turn_angle_deg": 45.0,
    "prediction_turn_probability": 0.2,
    # 目标状态一倍标准差：位置（米）、对地航速（米/秒）、航向（度）。用确定性西格玛点传播到各预测时刻（含数据龄期），
    # 得到目标位置协方差，据此近似动态安全域被突破的概率；全为 0 时按确定值计算，与单模式匀速预测完全相同。
    # 默认值是没有感知侧跟踪器时的先验（雷达定位约 2 米量级），感知给出协方差后应换成实测值。
    "position_sigma": 2.0,
    "speed_sigma": 0.1,
    "course_sigma_deg": 3.0,
    # 动态安全域按方位扩张：目标船首方向的要求净距放大到 safety_distance × bow_domain_factor，随偏离船首方向余弦递减，
    # 正横及船尾方向不放大；静止目标不放大。1 为不扩张。
    "bow_domain_factor": 1.5,
    # 候选机动的推演时长与步长，秒。
    "horizon": 120.0,
    "rollout_step": 1.0,
    # 候选机动：相对原航线方向的改向角（度，右舷为正）、航速系数、保持时间（秒）。0 度只与降速组合。
    "course_offsets_deg": [-90.0, -60.0, -45.0, -30.0, -15.0, 15.0, 30.0, 45.0, 60.0, 90.0],
    "speed_factors": [1.0, 0.5, 0.25],
    "hold_times": [15.0, 30.0, 60.0, 90.0],
    # 避让段最短长度，米；回归段与原航线的夹角，度（回归点取在避让点投影前方 横距/tan(夹角) 处）。
    "min_leg_length": 10.0,
    "rejoin_angle_deg": 45.0,
    # 推演用的加速度与减速度上限，米/秒²（不超过船模加减速能力）。
    "acceleration": 0.5,
    "deceleration": 0.3,
    # 风险的时间权重 (t_ref / max(t, t_ref)) ** power：越远的冲突权重越低，但仍足以促成及早行动。
    "time_weight_reference": 20.0,
    "time_weight_power": 0.5,
    # 代价权重：侵入期望净距、碰撞、预测净距小于要求净距本身（规则 8(d)）、违反会遇规则、直航船擅自机动、改向幅度、左转、
    # 降速、机动持续、改向幅度太小（让路船）、航程损失、换机动、机动中途改到另一舷。
    # weight_rule 大于 weight_risk、weight_intrusion 与机动各项之和：只要有合规又不碰撞的机动就一定选它，
    # 只有合规机动都会碰撞时才偏离规则（规则 2(b)）。weight_stand_on 须大于 weight_risk + weight_collision，
    # 否则直航船会因远期的预测冲突提前让路，而不是保向保速到紧迫危险（规则 17）。
    # 这些规则另有不靠权重的硬复核（rules.py 的规则标志与 _select 的门禁），权重只决定合规候选之间的先后。
    "weight_risk": 10.0,
    "weight_collision": 100.0,
    "weight_intrusion": 10.0,
    "weight_rule": 40.0,
    "weight_stand_on": 500.0,
    "weight_course": 1.0,
    "weight_port": 0.5,
    "weight_speed": 1.0,
    "weight_duration": 0.25,
    "weight_apparent": 10.0,
    "weight_progress": 1.0,
    # 偏离原航线的代价：推演全程离原航线的平均横距（米）除以 100 再乘此权重。追越慢船时让已经让开的船平行前进，
    # 而不是一直沿大角度改向越走越远。
    "weight_deviation": 1.0,
    "weight_switch": 1.0,
    "weight_reversal": 20.0,
    # 让路船改向小于此角度（度）时视为不够明显（规则 8）。
    "apparent_course_deg": 30.0,
    # 首次行动的计划改向至少比 apparent_course_deg 大这么多（度）：实际执行的改向会比计划小几度
    # （Gazebo 里从静止起步的 30° 计划改向实测 23–31°），按计划刚好 30° 不能保证对方看到的改向够明显。
    "apparent_margin_deg": 10.0,
    # 海事规则（COLREGs 8、13–19）：会遇分类、让路/直航责任和规则代价；关闭后只按安全与代价选机动。
    "colregs_enabled": True,
    # 能见度不良（规则 19，互不可见、只靠雷达等探测）：没有让路/直航之分，每条有风险的目标都要及早避让；
    # 改向时不向左转避让正横前的船（本船追越的船除外），也不朝正横或正横后的船转。
    "restricted_visibility": False,
    # 对遇：两船航向接近相反（相差 180 度减 head_on_course_deg 以上），目标在本船航向（见 encounter_reference）左舷
    # head_on_bearing_deg、右舷 head_on_starboard_deg 以内（度）。右舷按 GB/T 46851 附录 C 取 6°，之外是右舷交叉（本船
    # 照样让路、向右转）；左舷仍取 22.5°：附录 C 的 10° 之外按交叉会让两船都当自己是直航船，规则 14(c) 有疑问按对遇。
    "head_on_bearing_deg": 22.5,
    "head_on_starboard_deg": 6.0,
    "head_on_course_deg": 30.0,
    # 判会遇局面时本船的方向（dwa；GB/T 46851 附录 C 按船舶航向划分，文献取速度矢量方向）：course 为船实际运动的方向，
    # 即船体系速度 (u, v) 算出的对地航向（艏向 + 漂角），航速低于 static_speed 或没有速度时用艏向；heading 为此刻艏向；
    # route 为沿原航线航行时取航线方向，只作对比。
    "encounter_reference": "course",
    # 追越：从被追越船正横后 22.5 度以外（相对方位大于此值，度）赶上。
    "overtaking_sector_deg": 112.5,
    # 会遇时最近距离小于 期望净距×rule_distance_factor 才计较从哪一侧、是否横越船首。
    "rule_distance_factor": 3.0,
    # 对遇、右舷交叉（及右舷特殊船）中继续执行向左的机动也记规则 14/15/18 的左转标志；false 时只记新出手的左转。
    "rule_port_continue": True,
    # 原航线预测最近距离小于 期望净距×trigger_factor 时进入会遇并锁定局面；
    # 距离拉开且大于 期望净距×release_factor 时解除。目标消失超过 forget_time（秒）也解除。
    "trigger_factor": 1.0,
    "release_factor": 1.2,
    "forget_time": 10.0,
    # 直航船：原航线在 stand_on_action_time（秒）内会进入 硬净距 + stand_on_action_margin（米）时才允许自行避让（规则 17(b)）。
    # vo_v1、dwa_v1、sbmpc 用这一条；dwa 按 GB/T 46851 的口径（见下面 gb_*）。
    "stand_on_action_time": 30.0,
    "stand_on_action_margin": 10.0,
    # GB/T 46851 附录 A 表 A.1（开阔水域）的常用改向角（度）：对遇、右舷小角度交叉（附录 C 右舷交叉）、右舷大角度交叉
    # （附录 C 右正横）、追越。用作碰撞危险临界距离 DCRC 的初始改向角，也是让路首次行动的改向下限（不小于
    # apparent_course_deg；规划再加 apparent_margin_deg）。其余局面按 apparent_course_deg。
    "apparent_head_on_deg": 20.0,
    "apparent_right_crossing_deg": 30.0,
    "apparent_right_abeam_deg": 60.0,
    "apparent_overtaking_deg": 10.0,
    # 紧迫局面临界距离 DCQS 用的最大改向角（度，附录 A 的 ACm）。
    "gb_max_turn_deg": 90.0,
    # 安全会遇距离 SDA（GB/T 46851 7.3.2 的验收线，两船外接圆净距）= safety_distance（已按航速放大）× 局面系数 × 目标船长系数。
    # 局面系数按附录 C 的扇区与本船从目标船首前（ahead）还是船尾后（astern）驶过，取附录 B 表 B.1 各局面相对对遇的比值；
    # 对遇、追越、被追越为 1。规划按 astern 取，船首前另由 bow_domain_factor 放大。
    "sda_right_crossing_ahead": 1.30,
    "sda_right_crossing_astern": 1.18,
    "sda_right_abeam_ahead": 1.25,
    "sda_right_abeam_astern": 1.03,
    "sda_left_crossing_ahead": 1.23,
    "sda_left_crossing_astern": 1.10,
    "sda_left_abeam_ahead": 1.25,
    "sda_left_abeam_astern": 1.05,
    # 目标船长系数：船长（米，没有时按外接圆直径估）不超过各分界依次取各系数，超过最后一个分界取最后一个系数。
    "sda_length_breaks_m": [15.0, 50.0, 150.0],
    "sda_length_factors": [1.0, 1.2, 1.5, 1.8],
    # 安全会遇理想距离 SDApref =（λ1 + λM）× SDA（附录 A 式 A.3，船型系数取 1）：λ1 互见 1、能见度不良 2，λM 为操纵富余系数。
    "sda_maneuver_margin": 0.274,
    # dwa 的直航船（GB/T 46851 7.3.1 c、g）：对直航对象到了碰撞危险临界距离（让路船本该已经行动），且按规划器自己的转弯能力
    # 最晚还剩 stand_on_lead_time 秒就来不及在 SDA 外通过时出手；按船的最大转弯能力已进入紧迫局面时立即出手。
    "stand_on_lead_time": 5.0,
    # 直航船出手按“以这个改向角转还来得及的最后时刻”判断（度）；0 为按最大偏出角。
    "stand_on_turn_deg": 0.0,
    # 新机动至少保持这么久（秒）才允许换成别的机动；回到原航线须在期望净距放大 resume_margin 倍后仍无冲突。
    "commit_time": 5.0,
    "resume_margin": 0.1,
    # 运动目标在代价地图里的痕迹按 目标半径 + mask_margin（米）抹掉，避免按它此刻的位置绕行。
    "mask_margin": 4.0,
    # 每拍最多对这么多候选做静态障碍复核（按代价从低到高）。
    "max_static_checks": 24,
    # 目标风险等级（RiskProfile，报告 4.7.2 (3)）：按原航线预测，侵入动态安全域的概率达到 caution / warning 为
    # CAUTION / WARNING，进入碰撞净距的概率达到 danger 为 DANGER，且在 risk_emergency_time 秒内为 EMERGENCY；
    # 升级立即生效，降级须持续 risk_hold_time 秒（迟滞）。
    "risk_caution_probability": 0.1,
    "risk_warning_probability": 0.5,
    "risk_danger_probability": 0.5,
    "risk_emergency_time": 30.0,
    "risk_hold_time": 5.0,
    # 独立安全复核（报告 4.7.2、4.8）：所发轨迹及其末端刹停段上，概率不低于 review_mode_weight 的预测模式在
    # review_sigma 倍标准差下都不得进入碰撞净距；每拍最多为这么多候选生成并复核轨迹。
    "review_mode_weight": 0.25,
    "review_sigma": 2.0,
    "max_review_checks": 6,
    # 第二层可达性校核：代价最低的若干候选再用水平面三自由度模型（推力饱和）推演，预测碰撞的剔除。
    "reachability_enabled": True,
    "reachability_candidates": 6,
    # 三自由度校核时推进器命令上限（满推力为 1）。
    "reachability_thrust_limit": 1.0,
    # 速度障碍（VO）预筛：改向候选的第一段速度在这么多秒内（且不超过驶完第一段的时间）会进入碰撞净距的，不再推演。
    "velocity_obstacle_enabled": True,
    "velocity_obstacle_time": 60.0,
    # 局部规划方法（报告 4.5“VO 与 Predictive DWA”）：dwa 为 VO 预筛 + 预测型动态窗口，候选是可达航速—转艏角速度窗口里的
    # 整段机动（转出 → 平行航线 → 驶过让清后转回），按机会约束与规则筛选、经济代价最小（默认，见 dwa_planner.py）。
    # 以下三种只作对照：vo_v1 为会遇状态机 + 速度障碍选保持航向（vo_planner.py）；dwa_v1 为 10-22 版转艏角速度采样的
    # 两段式机动；sbmpc 为候选机动推演（改向角 × 航速 × 保持时间）。
    "local_planner": "dwa",
    # dwa：偏出峰值角（度，相对原航线；最小的一档应满足“改向明显”）、偏出与平行段的航速系数、沿原航线降速的系数、
    # 横距网格（× 需避让目标中最大的“要求净距 + 跟踪余量”中心距离）与二分细化次数。
    "dwa_offset_angles_deg": [40.0, 55.0, 70.0, 90.0],
    # dwa 偏出角采样：步长（度）> 0 时不用上面那张固定表，每拍在 [下限, dwa_angle_max_deg] 里采样，下限是 dwa_angle_min_deg，
    # 首次行动时是“改向明显”的要求；另加速度障碍边界算出的“刚好避开”的角度（再加 dwa_tangent_margin_deg）和此刻相对航线的艏向。
    # 先按两倍步长粗采样，再在最好的候选两边按步长细化；粗采样没有合格的才把步长上的角度全试一遍。
    "dwa_angle_step_deg": 0.0,
    "dwa_angle_min_deg": 10.0,
    "dwa_angle_max_deg": 90.0,
    "dwa_tangent_margin_deg": 3.0,
    # dwa：另加“转到偏出角后保持，让清了再回航线”的候选（横距由让清的时刻算出，不查横距网格；评价时域内让不清的不算）；评价时域结束时
    # 还没回到航线的候选另计回航线要多走的航程、耽误的时间和转艏，否则保持得越久越显得便宜。
    "dwa_hold_candidates": False,
    "dwa_speed_factors": [1.0, 0.7, 0.5],
    "dwa_slow_factors": [0.5, 0.25],
    "dwa_offset_scales": [0.6, 0.8, 1.0, 1.25, 1.55, 1.9, 2.4, 3.0],
    "dwa_bisect_steps": 3,
    # dwa：紧迫时（直航船出手或已进入紧迫局面）另加一组急转候选，转弯用 LOS 转艏角速度上限的这个比例。
    "dwa_urgent_turn_fraction": 0.8,
    # dwa：曲线形状与推演用的转艏角速度（弧度/秒，不超过 LOS 的 yaw_rate_max）、回归航线的角度（度）、
    # 艏向平滑窗口（× 转弯半径）、推演航速的一阶时间常数（秒）。
    "dwa_turn_rate": 0.08,
    "dwa_return_angle_deg": 25.0,
    "dwa_smooth": 0.5,
    # dwa 急转折返（规则 8(b)、GB/T 46851 7.3.1 f）：相邻两次反向转弯都不小于 dwa_hook_turn_deg 度、中间直航不到
    # dwa_hook_gap 秒的候选，排在没有折返的候选之后（安全上还有别的选择时不选）；gap 为 0 时不检查。
    "dwa_hook_gap": 0.0,
    # dwa 出手时机（秒）：>= 0 时，让路对象（和静止物）要到 GB/T 46851 附录 A 的碰撞危险临界时刻 T(DCRC) 前这么多秒才算要避让，
    # 之前只记会遇局面、保向保速沿航线走；负数不用这道门，TCPA 进入 encounter_tcpa（或推演时域内最近距离不够）就出手。
    "dwa_action_lead": -1.0,
    "dwa_hook_turn_deg": 30.0,
    "dwa_speed_time_constant": 2.0,
    # dwa：评价时域（秒，回归段多半在 horizon 之外）、规划用不确定度传播到的时刻（秒，之后每拍用新测量重规划）、
    # 机会约束（安全域被突破的概率上限）与执行中复核时放宽到的概率（迟滞，免得在边界上来回换）。
    "dwa_eval_horizon": 180.0,
    "dwa_uncertainty_time": 30.0,
    "dwa_breach_probability": 0.15,
    "dwa_keep_probability": 0.3,
    # dwa 舷别锁定跟着会遇局面走：记住改向舷别时同时记下所针对各目标当时的局面。之后其中任一目标的局面变了（例如先按静止物
    # 避让、随后判成对遇），或正在向左偏时出现了不在其内、规则要求向右的会遇，锁定作废：这一拍不只在原舷别找、刚开始的机动
    # 也按规则复核、换舷不算规则 8 的换舷；仍决定继续原机动的，按此刻的局面重新锁定。false 时舷别锁定到目标不再被跟踪为止。
    "dwa_side_by_situation": True,
    # dwa 的经济代价（米）：多走的航程 + weight_time × 耽误的时间按原航速折成的航程 + weight_turn × 累计转艏（弧度）。
    "dwa_weight_time": 1.0,
    "dwa_weight_turn": 20.0,
    # dwa 的尺度（默认按 WAM-V 小场景；海里量级的场景如 CCS 整体放大）：推演与评价的时间步长（秒）、执行折线点间距（米）、
    # 不需要避让时偏离航线超过多少（米）就平滑回去、离执行折线终点多近（米）算机动结束、驶过让清处再往前多少秒航程才回归、
    # 首次行动的实际改向按推演开始后多少秒内的艏向变化算、让清后改回航线须比继续当前机动省多少（米）。
    "dwa_step": 1.0,
    "dwa_point_spacing": 2.0,
    "dwa_return_offset": 3.0,
    "dwa_done_distance": 5.0,
    "dwa_pass_margin_time": 5.0,
    "dwa_apparent_window": 60.0,
    "dwa_settle_hysteresis": 10.0,
    # vo_v1：保持航向的候选航向（度，相对原航线方向，右舷为正，0 为与航线平行）与航速系数。
    "vo_v1_course_offsets_deg": [-90.0, -80.0, -70.0, -60.0, -50.0, -40.0, -30.0, -20.0, -10.0, 0.0,
                                 10.0, 20.0, 30.0, 40.0, 50.0, 60.0, 70.0, 80.0, 90.0],
    "vo_v1_speed_factors": [1.0, 0.5],
    # 会遇进入门槛（dwa、vo_v1；Eriksen 等 2020 的状态机）：按打算的运动直线外推，DCPA 小于 期望距离 × encounter_dcpa_factor
    # 且 0 ≤ TCPA ≤ encounter_tcpa（秒）。
    "encounter_dcpa_factor": 1.5,
    "encounter_tcpa": 120.0,
    # dwa_v1：转艏角速度采样数（在 ±yaw_rate_max 上对称取，含 0）、目标航速系数、终了艏向（度，相对原航线方向，
    # 右舷为正，0 为与航线平行；以采样的转艏角速度转到它为止）、转完后沿终了艏向直航的时长（秒，之后回到原航线）。
    "dwa_v1_yaw_rate_samples": 5,
    "dwa_v1_speed_factors": [1.0, 0.5, 0.25],
    "dwa_v1_heading_offsets_deg": [-90.0, -60.0, -45.0, -30.0, -15.0, 0.0, 15.0, 30.0, 45.0, 60.0, 90.0],
    "dwa_v1_keep_times": [0.0, 30.0, 60.0],
}

# 局部规划方法：dwa 为默认，其余只作对照。
LOCAL_PLANNERS = ("dwa", "vo_v1", "dwa_v1", "sbmpc")
ENCOUNTER_REFERENCES = ("course", "heading", "route")

# 角度类参数的取值范围（开区间下限、闭区间上限），度。
_ANGLE_LIMITS = {
    "rejoin_angle_deg": (0.0, 89.0), "apparent_course_deg": (0.0, 180.0),
    "head_on_bearing_deg": (0.0, 90.0), "head_on_course_deg": (0.0, 90.0),
    "overtaking_sector_deg": (90.0, 180.0),
}


# 已校验的参数集合；列表参数转成去重排序的元组，改向角不含 0。
@dataclass(frozen=True)
class AvoidanceConfig:
    enabled: bool
    targets_topic: str
    target_timeout: float
    consider_range: float
    max_targets: int
    static_speed: float
    safety_distance: float
    hard_distance: float
    tracking_margin: float
    safety_time: float
    tracking_time: float
    min_leg_time: float
    max_step_distance: float
    uncertainty_growth: float
    prediction_turn_rate_deg: float
    prediction_turn_angle_deg: float
    prediction_turn_probability: float
    position_sigma: float
    speed_sigma: float
    course_sigma_deg: float
    bow_domain_factor: float
    horizon: float
    rollout_step: float
    course_offsets_deg: tuple
    speed_factors: tuple
    hold_times: tuple
    min_leg_length: float
    rejoin_angle_deg: float
    acceleration: float
    deceleration: float
    time_weight_reference: float
    time_weight_power: float
    weight_risk: float
    weight_collision: float
    weight_intrusion: float
    weight_rule: float
    weight_stand_on: float
    weight_course: float
    weight_port: float
    weight_speed: float
    weight_duration: float
    weight_apparent: float
    weight_progress: float
    weight_deviation: float
    weight_switch: float
    weight_reversal: float
    apparent_course_deg: float
    apparent_margin_deg: float
    colregs_enabled: bool
    restricted_visibility: bool
    head_on_bearing_deg: float
    head_on_starboard_deg: float
    head_on_course_deg: float
    encounter_reference: str
    overtaking_sector_deg: float
    rule_distance_factor: float
    rule_port_continue: bool
    trigger_factor: float
    release_factor: float
    forget_time: float
    stand_on_action_time: float
    stand_on_action_margin: float
    apparent_head_on_deg: float
    apparent_right_crossing_deg: float
    apparent_right_abeam_deg: float
    apparent_overtaking_deg: float
    gb_max_turn_deg: float
    sda_right_crossing_ahead: float
    sda_right_crossing_astern: float
    sda_right_abeam_ahead: float
    sda_right_abeam_astern: float
    sda_left_crossing_ahead: float
    sda_left_crossing_astern: float
    sda_left_abeam_ahead: float
    sda_left_abeam_astern: float
    sda_length_breaks_m: tuple
    sda_length_factors: tuple
    sda_maneuver_margin: float
    stand_on_lead_time: float
    commit_time: float
    resume_margin: float
    mask_margin: float
    max_static_checks: int
    risk_caution_probability: float
    risk_warning_probability: float
    risk_danger_probability: float
    risk_emergency_time: float
    risk_hold_time: float
    review_mode_weight: float
    review_sigma: float
    max_review_checks: int
    reachability_enabled: bool
    reachability_candidates: int
    reachability_thrust_limit: float
    velocity_obstacle_enabled: bool
    velocity_obstacle_time: float
    local_planner: str
    dwa_offset_angles_deg: tuple
    dwa_speed_factors: tuple
    dwa_slow_factors: tuple
    dwa_offset_scales: tuple
    dwa_bisect_steps: int
    dwa_urgent_turn_fraction: float
    dwa_turn_rate: float
    dwa_return_angle_deg: float
    dwa_smooth: float
    dwa_hook_gap: float
    dwa_angle_step_deg: float
    dwa_angle_min_deg: float
    dwa_angle_max_deg: float
    dwa_tangent_margin_deg: float
    dwa_hold_candidates: bool
    stand_on_turn_deg: float
    dwa_action_lead: float
    dwa_hook_turn_deg: float
    dwa_speed_time_constant: float
    dwa_eval_horizon: float
    dwa_uncertainty_time: float
    dwa_breach_probability: float
    dwa_keep_probability: float
    dwa_side_by_situation: bool
    dwa_weight_time: float
    dwa_weight_turn: float
    dwa_step: float
    dwa_point_spacing: float
    dwa_return_offset: float
    dwa_done_distance: float
    dwa_pass_margin_time: float
    dwa_apparent_window: float
    dwa_settle_hysteresis: float
    vo_v1_course_offsets_deg: tuple
    vo_v1_speed_factors: tuple
    encounter_dcpa_factor: float
    encounter_tcpa: float
    dwa_v1_yaw_rate_samples: int
    dwa_v1_speed_factors: tuple
    dwa_v1_heading_offsets_deg: tuple
    dwa_v1_keep_times: tuple

    # 由（去掉前缀的）参数映射构造；缺项取默认值，未知键、类型或范围不对都报错。
    @classmethod
    def from_mapping(cls, values=None):
        supplied = dict(values or {})
        unknown = set(supplied) - set(DEFAULTS)
        if unknown:
            raise ValueError(f"Unknown collision avoidance parameters: {sorted(unknown)}")
        merged = {**DEFAULTS, **supplied}
        result = {}
        for key, default in DEFAULTS.items():
            value = merged[key]
            if isinstance(default, bool):
                if type(value) is not bool:
                    raise ValueError(f"collision_avoidance.{key} must be a bool")
            elif isinstance(default, str):
                if not isinstance(value, str) or not value:
                    raise ValueError(f"collision_avoidance.{key} must be a nonempty string")
            elif isinstance(default, int):
                if type(value) is not int or value <= 0:
                    raise ValueError(f"collision_avoidance.{key} must be a positive integer")
            elif isinstance(default, float):
                if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
                    raise ValueError(f"collision_avoidance.{key} must be a finite number")
                value = float(value)
            else:
                if (not isinstance(value, (list, tuple)) or not value
                        or any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v)
                               for v in value)):
                    raise ValueError(f"collision_avoidance.{key} must be a nonempty list of finite numbers")
                value = tuple(sorted({float(v) for v in value}))
            result[key] = value
        config = cls(**result)
        config._validate()
        return config

    # 物理与几何约束：距离、时间为正，权重非负，硬净距小于期望净距，推演步数有上限。
    def _validate(self):
        positive = ("target_timeout", "consider_range", "safety_distance", "horizon", "rollout_step",
                    "min_leg_length", "acceleration", "deceleration", "time_weight_reference",
                    "rule_distance_factor", "trigger_factor", "release_factor", "forget_time",
                    "stand_on_action_time", "risk_emergency_time", "velocity_obstacle_time",
                    "max_step_distance")
        nonnegative = ("static_speed", "hard_distance", "tracking_margin", "uncertainty_growth", "time_weight_power",
                       "stand_on_action_margin", "commit_time", "resume_margin", "mask_margin",
                       "prediction_turn_rate_deg", "prediction_turn_angle_deg", "position_sigma", "speed_sigma",
                       "course_sigma_deg", "risk_hold_time", "review_sigma", "apparent_margin_deg",
                       "safety_time", "tracking_time", "min_leg_time", "dwa_hook_gap", "dwa_hook_turn_deg", "dwa_angle_step_deg",
                       "dwa_angle_min_deg", "dwa_tangent_margin_deg", "stand_on_turn_deg",
                       *(f.name for f in fields(self) if f.name.startswith("weight_")))
        if any(getattr(self, key) <= 0 for key in positive):
            raise ValueError("collision_avoidance distances, times and factors must be positive")
        if any(getattr(self, key) < 0 for key in nonnegative):
            raise ValueError("collision_avoidance weights and margins must be nonnegative")
        if not 0.0 <= self.prediction_turn_probability < 1.0:
            raise ValueError("collision_avoidance.prediction_turn_probability must be in [0, 1)")
        probabilities = ("risk_caution_probability", "risk_warning_probability", "risk_danger_probability",
                         "review_mode_weight", "reachability_thrust_limit")
        if any(not 0.0 < getattr(self, key) <= 1.0 for key in probabilities):
            raise ValueError("collision_avoidance probabilities and command limits must be in (0, 1]")
        if self.risk_warning_probability < self.risk_caution_probability:
            raise ValueError("collision_avoidance.risk_warning_probability must not be below the caution level")
        if self.bow_domain_factor < 1.0:
            raise ValueError("collision_avoidance.bow_domain_factor must be at least 1")
        if self.local_planner not in LOCAL_PLANNERS:
            raise ValueError(f"collision_avoidance.local_planner must be one of {LOCAL_PLANNERS}")
        if self.encounter_reference not in ENCOUNTER_REFERENCES:
            raise ValueError(f"collision_avoidance.encounter_reference must be one of {ENCOUNTER_REFERENCES}")
        if any(not 0.0 < v <= 90.0 for v in self.dwa_offset_angles_deg) \
                or any(not 0.0 < v <= 1.0 for v in self.dwa_speed_factors + self.dwa_slow_factors) \
                or any(v <= 0.0 for v in self.dwa_offset_scales) or self.dwa_bisect_steps > 10:
            raise ValueError("collision_avoidance dwa offset angles must be in (0, 90], speed factors in (0, 1], "
                             "offset scales positive and at most 10 bisection steps")
        if (self.dwa_turn_rate <= 0.0 or not 0.0 < self.dwa_return_angle_deg < 90.0 or self.dwa_smooth < 0.0
                or self.dwa_speed_time_constant <= 0.0 or self.dwa_eval_horizon < self.horizon
                or self.dwa_uncertainty_time < 0.0 or self.dwa_weight_time < 0.0 or self.dwa_weight_turn < 0.0):
            raise ValueError("collision_avoidance dwa shape, timing and weight parameters out of range")
        if (self.dwa_step <= 0.0 or self.dwa_point_spacing <= 0.0 or self.dwa_return_offset <= 0.0
                or self.dwa_done_distance <= 0.0 or self.dwa_pass_margin_time < 0.0 or self.dwa_apparent_window <= 0.0
                or self.dwa_settle_hysteresis < 0.0 or self.dwa_eval_horizon / self.dwa_step > 2000):
            raise ValueError("collision_avoidance dwa scale parameters out of range (at most 2000 evaluation steps)")
        if not 0.0 < self.dwa_breach_probability <= self.dwa_keep_probability <= 1.0:
            raise ValueError("collision_avoidance dwa probabilities must satisfy 0 < breach <= keep <= 1")
        if any(not -180.0 < v < 180.0 for v in self.vo_v1_course_offsets_deg) \
                or any(not 0.0 < v <= 1.0 for v in self.vo_v1_speed_factors):
            raise ValueError("collision_avoidance vo_v1 course offsets must be in (-180, 180), speed factors in (0, 1]")
        if self.encounter_dcpa_factor < 1.0 or self.encounter_tcpa <= 0.0:
            raise ValueError("collision_avoidance.encounter_dcpa_factor must be >= 1 and encounter_tcpa positive")
        if any(v < 0.0 for v in self.dwa_v1_keep_times):
            raise ValueError("collision_avoidance.dwa_v1_keep_times must be nonnegative")
        if self.dwa_v1_yaw_rate_samples < 3 or any(not 0.0 < v <= 1.0 for v in self.dwa_v1_speed_factors) \
                or any(not -180.0 < v < 180.0 for v in self.dwa_v1_heading_offsets_deg):
            raise ValueError("collision_avoidance dwa_v1 samples need >= 3 yaw rates, factors in (0, 1], "
                             "heading offsets in (-180, 180)")
        if not 0.0 <= self.head_on_starboard_deg <= self.head_on_bearing_deg:
            raise ValueError("collision_avoidance.head_on_starboard_deg must be in [0, head_on_bearing_deg]")
        if any(not 0.0 < getattr(self, f"apparent_{k}_deg") <= 90.0
               for k in ("head_on", "right_crossing", "right_abeam", "overtaking"))                 or not 0.0 < self.gb_max_turn_deg <= 120.0:
            raise ValueError("collision_avoidance GB/T 46851 alteration angles must be in (0, 90] (max turn <= 120)")
        if any(getattr(self, f.name) < 1.0 for f in fields(self) if f.name.startswith("sda_") and f.name.endswith(
                ("_ahead", "_astern"))) or self.sda_maneuver_margin < 0.0 or self.stand_on_lead_time < 0.0:
            raise ValueError("collision_avoidance SDA situation factors must be >= 1 and margins nonnegative")
        if len(self.sda_length_factors) != len(self.sda_length_breaks_m) + 1                 or any(v < 1.0 for v in self.sda_length_factors) or any(v <= 0.0 for v in self.sda_length_breaks_m):
            raise ValueError("collision_avoidance.sda_length_factors needs one more entry than sda_length_breaks_m, "
                             "all >= 1")
        if not 0.0 < self.dwa_urgent_turn_fraction <= 1.0:
            raise ValueError("collision_avoidance.dwa_urgent_turn_fraction must be in (0, 1]")
        if self.hard_distance >= self.safety_distance:
            raise ValueError("collision_avoidance.hard_distance must be smaller than safety_distance")
        if self.release_factor < self.trigger_factor:
            raise ValueError("collision_avoidance.release_factor must not be smaller than trigger_factor")
        if self.horizon / self.rollout_step > 2000 or self.rollout_step > self.horizon:
            raise ValueError("collision_avoidance rollout needs 1 to 2000 steps")
        for key, (lower, upper) in _ANGLE_LIMITS.items():
            if not lower < getattr(self, key) <= upper:
                raise ValueError(f"collision_avoidance.{key} must be in ({lower:g}, {upper:g}]")
        if any(not -180.0 <= v <= 180.0 or v == 0.0 for v in self.course_offsets_deg):
            raise ValueError("collision_avoidance.course_offsets_deg must be nonzero and within [-180, 180]")
        if any(not 0.0 < v <= 1.0 for v in self.speed_factors):
            raise ValueError("collision_avoidance.speed_factors must be in (0, 1]")
        if any(v <= 0.0 for v in self.hold_times):
            raise ValueError("collision_avoidance.hold_times must be positive")
        if len(self.course_offsets_deg) * len(self.speed_factors) * len(self.hold_times) > 2000:
            raise ValueError("collision_avoidance candidate set is too large")

    # 规划用的期望中心距离：两船外接圆半径 + 要求净距 + 跟踪余量，并随预测时间放大；碰撞中心距离同理。
    def safe_radius(self, own_radius, target_radius, time=0.0):
        return (own_radius + target_radius + self.safety_distance + self.tracking_margin
                + self.uncertainty_growth * time)

    def hard_radius(self, own_radius, target_radius):
        return own_radius + target_radius + self.hard_distance

    # 按本船计划航速（米/秒）放大后的参数：要求净距、跟踪余量、避让段最短长度取固定值与“航速 × 时间”中较大的，
    # 推演步长取固定值与 max_step_distance / 航速 中较小的（高速时每步不跨过太远，不漏掉最近点）。航速不放大时返回自身。
    def scaled(self, speed):
        speed = float(speed) if math.isfinite(speed) and speed > 0 else 0.0
        values = dict(safety_distance=max(self.safety_distance, self.safety_time * speed),
                      tracking_margin=max(self.tracking_margin, self.tracking_time * speed),
                      min_leg_length=max(self.min_leg_length, self.min_leg_time * speed),
                      rollout_step=min(self.rollout_step, self.max_step_distance / speed) if speed > 0
                      else self.rollout_step)
        if all(getattr(self, key) == value for key, value in values.items()):
            return self
        return replace(self, **values)

    # 要求净距本身对应的中心距离（不含跟踪余量和不确定度放大），规则 8(d) 的验收界限。
    def required_radius(self, own_radius, target_radius):
        return own_radius + target_radius + self.safety_distance

    # GB/T 46851 附录 C 扇区的安全会遇距离局面系数；ahead 为本船从目标船首前驶过。
    def sector_factor(self, sector, ahead=False):
        if sector in ("right_crossing", "right_abeam", "left_crossing", "left_abeam"):
            return getattr(self, f"sda_{sector}_{'ahead' if ahead else 'astern'}")
        return 1.0

    # 目标船长系数（船长米；按外接圆直径估时传 2 × 半径）。
    def length_factor(self, length):
        for limit, factor in zip(self.sda_length_breaks_m, self.sda_length_factors):
            if length <= limit:
                return factor
        return self.sda_length_factors[-1]

    # 安全会遇距离（米，两船外接圆净距；本配置已按航速放大时随航速放大）。
    def sda(self, sector, length, ahead=False):
        return self.safety_distance * self.sector_factor(sector, ahead) * self.length_factor(length)

    # 首次行动的改向下限（度）：附录 A 表 A.1 的常用改向角与 apparent_course_deg 中较大的（验收线；规划另加 apparent_margin_deg）。
    def initial_turn(self, sector):
        table = {"head_on": self.apparent_head_on_deg, "right_crossing": self.apparent_right_crossing_deg,
                 "right_abeam": self.apparent_right_abeam_deg, "overtaking": self.apparent_overtaking_deg}
        return max(table.get(sector, self.apparent_course_deg), self.apparent_course_deg)

    # 附录 A 的初始改向角 ACi（度，碰撞危险临界距离用）：表 A.1 的值，其余局面按 apparent_course_deg。
    def table_turn(self, sector):
        table = {"head_on": self.apparent_head_on_deg, "right_crossing": self.apparent_right_crossing_deg,
                 "right_abeam": self.apparent_right_abeam_deg, "overtaking": self.apparent_overtaking_deg}
        return table.get(sector, self.apparent_course_deg)
