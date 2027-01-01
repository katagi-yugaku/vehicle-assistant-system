"""Test setup for scenarios/zsn2027.

Run from the repository root:

    PYTHONDONTWRITEBYTECODE=1 scenarios/IJDRR/ishinomaki/.venv/bin/python -m pytest -p no:cacheprovider scenarios/zsn2027/tests

Only scenarios/zsn2027/code is put on sys.path (never the repository root), so the
repository's evacsim package cannot be imported by accident.
Set ZSN_SKIP_SLOW=1 to skip the tests that start SUMO.
"""

from __future__ import annotations

import os
import sys
from pathlib import Path

import pytest

ZSN_DIR = Path(__file__).resolve().parent.parent
CODE_DIR = ZSN_DIR / "code"
REPO_DIR = ZSN_DIR.parent.parent

os.environ.setdefault("SUMO_HOME", str(REPO_DIR / "sumo"))
sys.path[:] = [p for p in sys.path if Path(p or ".").resolve() != REPO_DIR]
if str(CODE_DIR) not in sys.path:
    sys.path.insert(0, str(CODE_DIR))
_tools = str(Path(os.environ["SUMO_HOME"]) / "tools")
if _tools not in sys.path:
    sys.path.append(_tools)

BASE_CONFIG = ZSN_DIR / "configs" / "base.toml"
LEGACY_CONFIG = ZSN_DIR / "configs" / "base_20270101-1400_v5keys.toml"   # 20270101-1400 と同じ動作

slow = pytest.mark.skipif(os.environ.get("ZSN_SKIP_SLOW") == "1", reason="ZSN_SKIP_SLOW=1")


@pytest.fixture
def base_config_path() -> Path:
    return BASE_CONFIG
