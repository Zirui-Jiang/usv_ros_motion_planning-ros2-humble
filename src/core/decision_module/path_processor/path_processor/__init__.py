# path_processor Python 包入口：提供带碰撞判定的直连剪枝。
"""Optional path simplification, independent of ROS.

Ported from Yang Haodong's C++ path processors.
"""

from .shortcut import ShortcutPathProcessor, shortcut_path

__all__ = ["ShortcutPathProcessor", "shortcut_path"]
