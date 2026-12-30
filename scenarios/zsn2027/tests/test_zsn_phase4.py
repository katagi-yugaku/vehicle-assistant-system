"""Phase 4: 出力・集計・検証（A13, A14, D8, D13-2）。"""

from __future__ import annotations

import csv
import json
import math
import os
import subprocess
import sys

import numpy as np
import pytest

from conftest import BASE_CONFIG, CODE_DIR, REPO_DIR, ZSN_DIR, slow

sys.path.insert(0, str(ZSN_DIR / "tools"))
import aggregate  # noqa: E402
import verify_runs  # noqa: E402


def test_t_quantiles_and_ci():
    assert aggregate.t975(2) == pytest.approx(4.303)
    assert aggregate.t975(49) == pytest.approx(2.0108, abs=0.002)     # 50 run
    assert aggregate.t975(10_000) == 1.96
    n, mean, sd, lo, hi = aggregate.mean_ci([1.0, 2.0, 3.0])
    assert (n, mean, sd) == (3, 2.0, 1.0)
    assert hi - mean == pytest.approx(4.303 / math.sqrt(3))


def test_cdf_per_run_counts_unarrived_in_denominator():
    # A13: 出発 500・到着 900 → 所要時間 400。4 人中 1 人は未到着
    cdf = aggregate.cdf_on_grid([400.0, 100.0, 1000.0, None], total=4)
    t = aggregate.GRID
    assert cdf[np.searchsorted(t, 90.0)] == 0.0
    assert cdf[np.searchsorted(t, 400.0)] == 0.5
    assert cdf[-1] == 0.75                                           # 未到着がいるので 1 に届かない


def test_truncated_moments():
    m, sd = verify_runs.truncated_moments(200.0, 150.0, 0.0)
    assert 226.0 < m < 229.0 and sd < 150.0
    assert verify_runs.truncated_moments(700.0, 150.0, None) == (700.0, 150.0)


@slow
def test_vehicle_output_and_a14(tmp_path):
    cmd = [sys.executable, "-B", str(CODE_DIR / "run_zsn2027.py"), "--config", str(BASE_CONFIG), "--seed", "9",
           "--set", "simulation.end_time=1500.0", "--output-dir", str(tmp_path)]
    result = subprocess.run(cmd, cwd=REPO_DIR, env=dict(os.environ, PYTHONDONTWRITEBYTECODE="1"),
                            capture_output=True, text=True)
    assert result.returncode == 0, result.stderr[-3000:]
    rows = list(csv.DictReader((tmp_path / "vehicles.csv").open()))
    assert len(rows) == 400
    for r in rows:
        if r["arrival_time"]:
            # A13: 所要時間 = 到着 − 実際の出発（シミュレーション時刻ではない）
            assert float(r["travel_time"]) == pytest.approx(float(r["arrival_time"]) - float(r["actual_depart"]))
            assert float(r["actual_depart"]) >= float(r["scheduled_depart"])
        if not r["first_congestion_time"]:
            assert r["congestion_duration"] == ""                       # A14: 渋滞に遭っていない運転者は平均から除く
    s = json.loads((tmp_path / "summary.json").read_text())
    cd = s["congestion_duration"]
    durations = [float(r["congestion_duration"]) for r in rows if r["congestion_duration"]]
    assert cd["encountered_and_arrived"] == len(durations)
    assert cd["mean_s"] == pytest.approx(np.mean(durations))
    assert "stopped_vehicles" in s and s["stopped_vehicles"]["threshold_s"] == 300.0
    run_config = json.loads((tmp_path / "run_config.json").read_text())
    assert run_config["config"]["simulation"]["time_to_teleport"] == -1.0        # D8
    ts = list(csv.DictReader((tmp_path / "information_timeseries.csv").open()))
    assert ts and float(ts[0]["time"]) == 10.0 and "tsunami_fraction" in ts[0]
    receipts = list(csv.DictReader((tmp_path / "information_receipts.csv").open()))
    assert all(r["origin_type"] != "legacy" for r in receipts)          # 初期化の仮の値は数えない
