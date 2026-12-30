"""Phase 3: SUMO を起動する test（移植確認、通信方式 none）。ZSN_SKIP_SLOW=1 で skip。"""

from __future__ import annotations

import json
import os
import subprocess
import sys

from conftest import BASE_CONFIG, CODE_DIR, REPO_DIR, ZSN_DIR, slow

PROBE = ZSN_DIR / "tools" / "probe_candidates.py"
ENTRY = CODE_DIR / "run_zsn2027.py"


def _env():
    return dict(os.environ, SUMO_HOME=str(REPO_DIR / "sumo"), PYTHONHASHSEED="0", PYTHONDONTWRITEBYTECODE="1")


@slow
def test_candidates_on_the_dicomo2026_map(tmp_path):
    """移植確認: ZSN2027 の地図で、X1・Y1・X2・Y2 の手前から前方の代替経路が候補に挙がる。
    （表がない時刻でも候補の形を確かめるため require_table_for_candidates=false で実行する）"""
    cmd = [sys.executable, "-B", str(PROBE), "--config", str(BASE_CONFIG), "--seed", "1", "--until", "400",
           "--output-dir", str(tmp_path), "--set", "route_evaluation.require_table_for_candidates=false"]
    result = subprocess.run(cmd, cwd=REPO_DIR, env=_env(), capture_output=True, text=True)
    assert result.returncode == 0, result.stderr[-4000:]
    by_edge = json.loads((tmp_path / "candidates.json").read_text())["by_edge"]
    assert "E100" in by_edge["E100"]["forward_divergence"]   # X1（E101 / E110）
    assert "E103" in by_edge["E101"]["forward_divergence"]   # Y1（E104 / E108）
    assert "E121" in by_edge["E120"]["forward_divergence"]   # X2（E122 / -E116）
    assert "E127" in by_edge["E122"]["forward_divergence"]   # Y2（E128 / -E144）
    # U ターンの候補は避難地手前の道路だけ
    allowed = {"E104", "E105", "E106", "E128", "E129", "E130"}
    assert all(v["uturn"] == 0 for e, v in by_edge.items() if e not in allowed)
    assert all(by_edge[e]["uturn"] > 0 for e in allowed if e in by_edge)
    # D17: 同じ避難地への別経路も候補に入る
    assert by_edge["E100"]["same_destination_forward"] > 0


@slow
def test_mode_none_has_no_communication_and_no_information(tmp_path):
    cmd = [sys.executable, "-B", str(ENTRY), "--config", str(BASE_CONFIG), "--seed", "3",
           "--set", 'condition.communication_mode="none"', "--set", "simulation.end_time=600.0",
           "--output-dir", str(tmp_path)]
    result = subprocess.run(cmd, cwd=REPO_DIR, env=_env(), capture_output=True, text=True)
    assert result.returncode == 0, result.stderr[-4000:]
    summary = json.loads((tmp_path / "summary.json").read_text())
    assert summary["communication_mode"] == "none"
    assert summary["comm_enabled_initial"] == 0
    assert summary["communication"] == {}
    assert summary["information_acquired"] == {}
