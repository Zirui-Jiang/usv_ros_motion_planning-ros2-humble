# 0014 推进设备权限切换（1123 版）：解析、校验，以及按报文算出新的驾驶模式和控制权。
import json

import pytest

from usv_ladds_bridge.permission_task import (AUTONOMOUS, RELEASED, USE_SWITCH_MODE, PermissionCommand,
                                              apply_permission, parse_permission, permission_name)


def _text(wrapped=True, **content):
    return json.dumps({"head": {"sendPlatform": 1000}, "content": content} if wrapped else content)


# 文档拼成 permissonNode，拼对的 permissionNode 也收；head 可有可无。
def test_parse_fields():
    command = parse_permission(_text(platform=1001, driveMode=255, permissonNode=6, switchMode=3))
    assert command == PermissionCommand(platform=1001, drive_mode=USE_SWITCH_MODE, deprived=6, switch_mode=3)
    bare = parse_permission(_text(False, driveMode=1, permissionNode=6))
    assert bare == PermissionCommand(platform=None, drive_mode=1, deprived=6, switch_mode=None)


@pytest.mark.parametrize("content, message", [
    (dict(), "driveMode"),
    (dict(driveMode=2), "driveMode must be"),
    (dict(driveMode=True), "driveMode must be an integer"),
    (dict(driveMode=255), "switchMode is required"),
    (dict(driveMode=255, switchMode=8), "switchMode must be"),
    (dict(driveMode=0, permissonNode=7), "permissonNode must be"),
    (dict(driveMode=0, platform="1001"), "platform must be an integer"),
])
def test_invalid_commands(content, message):
    with pytest.raises(ValueError, match=message):
        parse_permission(_text(**content))
    with pytest.raises(ValueError):
        parse_permission("{")


# 255 不改驾驶模式、切到待切换模式；0、1 改驾驶模式，带了待切换模式照样切过去；
# 没带待切换模式而被夺权的正是当前控制权所在节点时记为控制释放，其余不变。
@pytest.mark.parametrize("command, expected", [
    (PermissionCommand(None, USE_SWITCH_MODE, 6, 3), (0, 3)),
    (PermissionCommand(None, USE_SWITCH_MODE, None, AUTONOMOUS), (0, AUTONOMOUS)),
    (PermissionCommand(None, 1, None, 1), (1, 1)),
    (PermissionCommand(None, 1, 6, None), (1, RELEASED)),
    (PermissionCommand(None, 1, 3, None), (1, AUTONOMOUS)),
    (PermissionCommand(None, 0, None, None), (0, AUTONOMOUS)),
])
def test_switch_rules(command, expected):
    assert apply_permission(command, 0, AUTONOMOUS) == expected


def test_permission_names():
    assert permission_name(AUTONOMOUS) == "自主" and permission_name(RELEASED) == "控制释放"
    assert permission_name(42) == "42"
