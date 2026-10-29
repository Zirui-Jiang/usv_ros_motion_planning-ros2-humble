"""Allow this source-tree package to be tested before installation."""

from pathlib import Path
import sys

import pytest


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE_ROOT))


# 问题报文日志写在 ROS 日志目录；测试改到临时目录，不往 ~/.ros/log 里写。
@pytest.fixture(autouse=True)
def ros_log_dir(tmp_path, monkeypatch):
    directory = tmp_path / "ros_log"
    directory.mkdir()
    monkeypatch.setenv("ROS_LOG_DIR", str(directory))
    return directory
