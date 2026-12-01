# 动态目标避碰纯算法包：参数、目标多模式预测与概率风险、会遇局面与规则（COLREGs）、速度障碍预筛、候选机动推演与选择、
# 三自由度可达性校核、独立安全复核、代价地图中运动目标的抹除。
"""Dynamic-target collision avoidance, independent of ROS."""
from .config import DEFAULTS, AvoidanceConfig
from .encounters import Encounter, classify, update_encounters
from .geometry import Polyline, simplify
from .mask import mask_moving_targets
from .prediction import Prediction, predict_modes
from .reachability import PlanarModel
from .review import GateResult, Review, review_trajectory
from .risk import RiskState
from .tactical import Decision, Execution, Kinematics, Maneuver, Memory, advance, decide
from .targets import Target, cpa, predict, select_targets

__all__ = [
    "DEFAULTS", "AvoidanceConfig", "Encounter", "classify", "update_encounters", "Polyline", "simplify",
    "mask_moving_targets", "Prediction", "predict_modes", "PlanarModel", "GateResult", "Review",
    "review_trajectory", "RiskState", "Decision", "Execution", "Kinematics", "Maneuver", "Memory", "advance",
    "decide", "Target", "cpa", "predict", "select_targets",
]
