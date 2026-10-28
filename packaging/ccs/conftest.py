# CCS 交付包的源码测试导入根目录（导出时放到包根目录）：测试无需先构建、安装这些 Python 功能包。
"""Source-tree test imports for the CCS package, including Ubuntu 22.04's older pytest release."""
import os
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parent
for relative in ('src/core/shared/common', 'src/core/decision_module/path_planner',
                 'src/core/decision_module/path_processor', 'src/core/decision_module/trajectory_planner',
                 'src/core/decision_module/collision_avoidance', 'src/core/perception_module/perception',
                 'src/core/shared/usv_navigation', 'src/core/decision_module/usv_decision',
                 'src/core/perception_module/usv_perception', 'src/core/communication_module/usv_ccs_bridge'):
    sys.path.insert(0, str(ROOT / relative))

# 测试默认不读取任何用户场景配置，按默认船型断言的测试才不受本机 ~/.rmp_user_config.yaml 影响。
os.environ["USV_USER_CONFIG"] = os.devnull
