"""Allow this source-tree package to be tested before installation."""

from pathlib import Path
import sys

import pytest


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE_ROOT))


# 桥只剩 native 后端，配置解析必须拿到 SDK 路径；测试里客户端都是假的，给一个不会被加载的路径即可。
@pytest.fixture(autouse=True)
def _ladds_library_path(monkeypatch):
    """Provide a placeholder SDK path; tests inject fake clients and never load it."""
    monkeypatch.setenv("LADDS_LIBRARY_PATH", "/nonexistent/test/libLaDDS.so")
