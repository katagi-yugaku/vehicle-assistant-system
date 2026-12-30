"""Phase 5: 計算機への投入（tools/run_experiment.py）。投入はしない（--print-only と --local だけ）。"""

from __future__ import annotations

import json
import os
import subprocess
import sys
from pathlib import Path

from conftest import REPO_DIR, ZSN_DIR, slow

sys.path.insert(0, str(ZSN_DIR / "tools"))
import run_experiment as rx  # noqa: E402


def test_main_experiment_has_2100_tasks():
    spec = rx.load_spec(ZSN_DIR / "experiments" / "main.toml")
    conditions = rx.expand_conditions(spec)
    assert len(conditions) == 42
    tasks = rx.make_tasks(spec)
    assert len(tasks) == 2100 and [t["index"] for t in tasks] == list(range(1, 2101))
    names = {c for c, _ in conditions}
    assert "tls_dtn_R0.5" in names and "notls_none_R1.0_U800" in names
    sets = dict(conditions)
    assert sets["notls_v2v_R1.0_U200"] == ["simulation.tls_all_off=true", 'condition.communication_mode="v2v_only"',
                                          "condition.active_rate=1.0", "attributes.active.U.mean=200.0",
                                          "attributes.cautious.U.mean=200.0"]
    assert sets["tls_none_R0.1"] == ['condition.communication_mode="none"', "condition.active_rate=0.1"]
    assert {t["seed"] for t in tasks} == set(range(1, 51))


def test_filters():
    spec = rx.load_spec(ZSN_DIR / "experiments" / "main.toml")
    tasks = rx.make_tasks(spec, rx.parse_seeds("1-2"), ["tls_dtn_R0.5", "notls_dtn_R0.5"])
    assert [(t["condition"], t["seed"]) for t in tasks] == [("tls_dtn_R0.5", 1), ("tls_dtn_R0.5", 2),
                                                            ("notls_dtn_R0.5", 1), ("notls_dtn_R0.5", 2)]


def test_print_only_splits_arrays_and_freezes(tmp_path):
    env = dict(os.environ, ZSN_USE_CURRENT_PYTHON="1", SUMO_HOME=str(REPO_DIR / "sumo"))
    result = subprocess.run([sys.executable, str(ZSN_DIR / "tools" / "run_experiment.py"),
                             str(ZSN_DIR / "experiments" / "main.toml"), "--print-only", "--runs-root", str(tmp_path),
                             "--name", "t"], capture_output=True, text=True, env=env)
    assert result.returncode == 0, result.stdout + result.stderr
    assert "--array=1-1000%32" in result.stdout and "--array=1-100%32" in result.stdout
    assert result.stdout.count("sbatch --parsable") == 4          # 配列 3 本（1000・1000・100）＋集計
    run_root = next(tmp_path.iterdir())
    frozen = run_root / "frozen" / "scenarios" / "zsn2027"
    for part in ("code", "configs", "data", "tools", "experiments"):
        assert (frozen / part).is_dir()
    assert not (frozen / "results").exists() and not list(frozen.rglob("__pycache__"))
    manifest = json.loads((run_root / "manifest.json").read_text())
    assert manifest["tasks"] == 2100 and len(manifest["conditions"]) == 42
    assert len((run_root / "tasks.tsv").read_text().splitlines()) == 2101


@slow
def test_local_run_end_to_end(tmp_path):
    env = dict(os.environ, ZSN_USE_CURRENT_PYTHON="1", SUMO_HOME=str(REPO_DIR / "sumo"))
    result = subprocess.run([sys.executable, str(ZSN_DIR / "tools" / "run_experiment.py"),
                             str(ZSN_DIR / "experiments" / "smoke.toml"), "--local", "--jobs", "2", "--dry-run-mail",
                             "--runs-root", str(tmp_path), "--name", "t", "--seeds", "901",
                             "--conditions", "tls_none_R0.5,notls_dtn_R0.5"], capture_output=True, text=True, env=env)
    assert result.returncode == 0, result.stdout[-3000:] + result.stderr[-3000:]
    run_root = next(tmp_path.iterdir())
    status = json.loads((run_root / "final" / "status.json").read_text())
    assert status == {"verdict": "SUCCESS", "ok": 2, "tasks": 2, "verification_fail": 0}
    assert "[mail] 送信をスキップ(--dry-run)" in result.stdout
    rc = json.loads((run_root / "out" / "notls_dtn_R0.5" / "seed_901" / "run_config.json").read_text())
    assert rc["config"]["simulation"]["tls_all_off"] is True and rc["git"]["source"] == "environment (ZSN_GIT_COMMIT)"
