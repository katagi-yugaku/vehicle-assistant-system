"""SUMO の接続方式: libsumo（headless の既定）と TraCI（GUI で使う）が同じ結果を出す。ZSN_SKIP_SLOW=1 で skip。

本番は libsumo、動作確認は --gui（TraCI ＋ sumo-gui）で行うため、両者の結果が一致することを保証する。
"""

from __future__ import annotations

import json
import os
import re
import subprocess
import sys

from conftest import BASE_CONFIG, CODE_DIR, REPO_DIR, slow

ENTRY = CODE_DIR / "run_zsn2027.py"


def _run(out_dir, backend):
    cmd = [sys.executable, "-B", str(ENTRY), "--config", str(BASE_CONFIG), "--seed", "4",
           "--set", "simulation.end_time=900.0", "--backend", backend, "--output-dir", str(out_dir)]
    env = dict(os.environ, PYTHONDONTWRITEBYTECODE="1")
    result = subprocess.run(cmd, cwd=REPO_DIR, env=env, capture_output=True, text=True)
    assert result.returncode == 0, result.stderr[-4000:]
    return out_dir


@slow
def test_libsumo_and_traci_give_identical_results(tmp_path):
    lib = _run(tmp_path / "libsumo", "libsumo")
    tra = _run(tmp_path / "traci", "traci")
    assert json.loads((lib / "run_config.json").read_text())["sumo_backend"] == "libsumo"
    assert json.loads((tra / "run_config.json").read_text())["sumo_backend"] == "traci"
    for name in ("summary.json", "arrivals.csv", "agents.csv", "route_changes.csv"):
        assert (lib / name).read_bytes() == (tra / name).read_bytes(), name

    def body(p):
        return re.sub(r"<!--.*?-->", "", p.read_text(encoding="utf-8"), flags=re.S).strip()
    assert body(lib / "tripinfo.xml") == body(tra / "tripinfo.xml")


def test_gui_requires_traci_backend():
    cmd = [sys.executable, "-B", str(ENTRY), "--config", str(BASE_CONFIG), "--seed", "1",
           "--gui", "--backend", "libsumo", "--output-dir", "/nonexistent"]
    result = subprocess.run(cmd, cwd=REPO_DIR, capture_output=True, text=True)
    assert result.returncode != 0
    assert "--gui requires --backend traci" in result.stderr
