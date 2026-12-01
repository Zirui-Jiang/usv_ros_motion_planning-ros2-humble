"""0014 推进设备权限切换命令（算法协议 1123 新增，算法接收）的解析与切换规则；与 ROS 无关。"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional, Tuple

from .route_task import _load_task
from .single_leg import _required, _require_exact_integer

# 驾驶模式配置：0 无人（WR）、1 有人时按驾驶模式配置；0xFF 表示不改驾驶模式、按待切换模式（switchMode）切换控制权。
USE_SWITCH_MODE = 0xFF
DRIVE_MODES = (0, 1, USE_SWITCH_MODE)
# 控制权编码，与 0612 的 currentPermission 相同。被夺权节点只有 1～6，待切换模式多一个 7 控制释放。
AUTONOMOUS = 6
RELEASED = 7
PERMISSION_NAMES = {1: "驾驶台", 2: "紧急遥控器", 3: "集成显控台", 4: "便携式控制设备", 5: "艇端显控模块",
                    6: "自主", 7: "控制释放"}


# 一条 0014：platform 执行平台编码（没带为 None）；drive_mode 驾驶模式配置（0、1 或 0xFF）；
# deprived 被夺权节点（1～6，没带为 None）；switch_mode 待切换模式（1～7，没带为 None）。
@dataclass(frozen=True)
class PermissionCommand:
    """One propulsion-permission switch command."""

    platform: Optional[int]
    drive_mode: int
    deprived: Optional[int]
    switch_mode: Optional[int]


# 0014 解析：driveMode 必填（0、1、255）；driveMode 为 255 时 switchMode 必填。被夺权节点的键文档拼成 permissonNode，
# 拼对的 permissionNode 也收。字段不合法抛 ValueError。
def parse_permission(text: str) -> PermissionCommand:
    """Parse one 0014 propulsion-permission switch command."""
    if not isinstance(text, str):
        raise ValueError("0014 command must be JSON text")
    content, _, _ = _load_task(text, "0014")
    platform = content.get("platform")
    if platform is not None:
        _require_exact_integer("platform", platform)
    drive_mode = _required(content, "driveMode")
    _require_exact_integer("driveMode", drive_mode)
    if drive_mode not in DRIVE_MODES:
        raise ValueError("driveMode must be 0 (unmanned), 1 (manned) or 255 (use switchMode)")
    deprived = content.get("permissonNode", content.get("permissionNode"))
    if deprived is not None:
        _require_exact_integer("permissonNode", deprived)
        if not 1 <= deprived <= 6:
            raise ValueError("permissonNode must be in [1, 6]")
    switch_mode = content.get("switchMode")
    if switch_mode is not None:
        _require_exact_integer("switchMode", switch_mode)
        if switch_mode not in PERMISSION_NAMES:
            raise ValueError("switchMode must be in [1, 7]")
    elif drive_mode == USE_SWITCH_MODE:
        raise ValueError("switchMode is required when driveMode is 255")
    return PermissionCommand(platform=platform, drive_mode=drive_mode, deprived=deprived, switch_mode=switch_mode)


# 按一条 0014 算出新的 (驾驶模式, 控制权)。规则（协议只给了字段，这是本适配器的理解）：driveMode 0、1 改驾驶模式，255 不改；
# 控制权带了 switchMode 就切到它；没带 switchMode 而被夺权的正是当前控制权所在节点时记为 7 控制释放；其余不变。
def apply_permission(command: PermissionCommand, drive_mode: int, permission: int) -> Tuple[int, int]:
    new_drive = drive_mode if command.drive_mode == USE_SWITCH_MODE else command.drive_mode
    if command.switch_mode is not None:
        return new_drive, command.switch_mode
    if command.deprived is not None and command.deprived == permission:
        return new_drive, RELEASED
    return new_drive, permission


# 控制权编码的中文名（日志、原因里用）；不认识的原样给出编号。
def permission_name(permission: int) -> str:
    return PERMISSION_NAMES.get(permission, str(permission))
