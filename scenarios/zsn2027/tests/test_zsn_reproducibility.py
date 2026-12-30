"""B1・B5: 同じ条件・同じ seed で2回実行すると出力が一致する（SUMO を起動する）。

時間短縮のため end_time=600 s で実行する（3500 s の一致は Phase 1 報告で別に確認した）。
"""

from __future__ import annotations

import json
import subprocess
import sys
from pathlib import Path

from conftest import BASE_CONFIG, CODE_DIR, REPO_DIR, ZSN_DIR, slow

ENTRY = CODE_DIR / "run_zsn2027.py"
CHECK = ZSN_DIR / "tools" / "check_reproducibility.py"


def _run(out_dir: Path, seed: int, *extra: str) -> Path:
    cmd = [sys.executable, "-B", str(ENTRY), "--config", str(BASE_CONFIG), "--seed", str(seed),
           "--set", "simulation.end_time=600.0", "--output-dir", str(out_dir), *extra]
    result = subprocess.run(cmd, cwd=REPO_DIR, capture_output=True, text=True)
    assert result.returncode == 0, result.stdout[-2000:] + result.stderr[-4000:]
    return out_dir


@slow
def test_same_seed_gives_identical_output(tmp_path):
    a = _run(tmp_path / "a", 7)
    b = _run(tmp_path / "b", 7)
    check = subprocess.run([sys.executable, str(CHECK), str(a), str(b)], capture_output=True, text=True)
    assert check.returncode == 0, check.stdout + check.stderr

    run_config = json.loads((a / "run_config.json").read_text())
    assert run_config["seed"] == 7
    assert "--seed" in run_config["sumo_command"]
    assert run_config["environment"]["pythonhashseed"] == "0"
    assert run_config["environment"]["sumo_version"].startswith("Eclipse SUMO sumo Version")
    assert run_config["config"]["simulation"]["end_time"] == 600.0
    assert set(run_config["input_files"]) == {"config", "sumocfg", "net", "routes", "start_end",
                                              "additional:ishinomaki_two_shelter.add.xml", "additional:tls_jip.add.xml"}

    summary = json.loads((a / "summary.json").read_text())
    # B5: 未到着の運転者数を必ず出す。生成 = 到着 + 未到着
    assert summary["generated_drivers"] == 400
    assert summary["arrived_drivers"] + summary["unarrived_drivers"] == 400
    assert summary["loaded_modules"]["evacsim_modules"] == []
    # B2/B3: 走行中の車両の最大速度・車長が表2どおり
    for row in summary["observed_vehicle_types"]:
        assert row["type_id"] == "zsn_car" and row["max_speed"] == 9.0 and row["length"] == 4.47


@slow
def test_different_seed_changes_driver_draws(tmp_path):
    a = _run(tmp_path / "s1", 1)
    b = _run(tmp_path / "s2", 2)
    assert (a / "agents.csv").read_bytes() != (b / "agents.csv").read_bytes()
