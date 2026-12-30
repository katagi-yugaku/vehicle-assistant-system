"""実行環境: SUMO の場所の決め方（手元 / Docker image）と、git がない環境での commit の記録。"""

from __future__ import annotations

import importlib.util
from pathlib import Path

from conftest import CODE_DIR


def _entry():
    spec = importlib.util.spec_from_file_location("zsn_entry", CODE_DIR / "run_zsn2027.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_sumo_home_priority(tmp_path):
    entry = _entry()
    repo = tmp_path / "repo"
    assert entry.resolve_sumo_home(["--sumo-home", "/x"], {"SUMO_HOME": "/y"}, repo) == "/x"
    # Docker image: repository の sumo/ はなく、SUMO_HOME=/opt/sumo-1.20.0
    assert entry.resolve_sumo_home([], {"SUMO_HOME": "/opt/sumo-1.20.0"}, repo) == "/opt/sumo-1.20.0"
    # 手元: repository の sumo/ を優先する（$SUMO_HOME が homebrew を指していても）
    (repo / "sumo" / "bin").mkdir(parents=True)
    (repo / "sumo" / "bin" / "sumo").write_text("")
    assert entry.resolve_sumo_home([], {"SUMO_HOME": "/opt/homebrew/opt/sumo/share/sumo"}, repo) == str(repo / "sumo")


def test_git_commit_from_environment(monkeypatch):
    from zsn2027sim import provenance

    monkeypatch.setattr(provenance, "_git", lambda *a: None)          # git がない（Docker image）
    monkeypatch.setenv("ZSN_GIT_COMMIT", "abc1234")
    monkeypatch.setenv("ZSN_GIT_STATUS", "?? scenarios/zsn2027/x\n")
    info = provenance.git_info()
    assert info["commit"] == "abc1234" and info["source"].startswith("environment")
    assert info["zsn2027_dir_dirty"] is True


def test_docker_script_mounts_zsn2027_only():
    script = (CODE_DIR.parent / "tools" / "docker_run.sh").read_text()
    assert '-v "$REPO_ROOT/scenarios/zsn2027:/workspace/scenarios/zsn2027"' in script
    assert "ZSN_GIT_COMMIT" in script and '--user "$(id -u):$(id -g)"' in script
