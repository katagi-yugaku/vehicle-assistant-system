"""Phase 5: 計算機への投入（tools/run_experiment.py）。投入はしない（--print-only と --local だけ）。"""

from __future__ import annotations

import json
import os
import subprocess
import sys
from pathlib import Path

import pytest

from conftest import REPO_DIR, ZSN_DIR, slow
from zsn2027sim.config import load_config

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


def _docker_args(**kw):
    import argparse
    base = dict(partition="ubuntu", exclude="elgar", sbatch_extra=[], name="t", max_parallel=32, mem="2G",
                time="00:30:00", container=None, docker="zsn2027-sumo:1.20.0", docker_tar="/share/zsn.tar",
                docker_run_arg=[], docker_fingerprint="sumo1.20.0-abc", dry_run_mail=False)
    base.update(kw)
    return argparse.Namespace(**base)


def test_docker_scripts_mount_repo_and_check_fingerprint(tmp_path):
    run_root = tmp_path / "run"
    run_root.mkdir()
    cmds = rx.write_slurm(run_root, [{"index": i} for i in (1, 2, 3)], _docker_args())
    assert all("--exclude=elgar" in c for c in cmds)
    task = (run_root / "slurm" / "array_1.sh").read_text()
    final = (run_root / "slurm" / "finalize.sh").read_text()
    for script in (task, final):
        assert 'export PATH="$PATH:/snap/bin"' in script                         # snap 版の docker
        assert "cat zsn2027-sumo:1.20.0 /opt/zsn2027-image.fingerprint" in script
        assert '[ "$have" != sumo1.20.0-abc ]' in script and "exit 3" in script
        assert "docker load -i /share/zsn.tar" in script and "flock" in script
        assert f"-v {REPO_DIR}:{REPO_DIR}" in script and f"-v {tmp_path}:{tmp_path}" in script
        assert "--user $(id -u):$(id -g)" in script and "SUMO_HOME" not in script
        assert "image inspect --format" not in script                             # image ID は比べない
    run_line = task.strip().splitlines()[-1]
    assert run_line.startswith("docker run --rm --init") and "--network none" in run_line
    assert "--cpus 1 --memory 2G" in run_line and "--hostname $(hostname)" in run_line
    assert run_line.endswith(f"zsn2027-sumo:1.20.0 python3 {run_root}/frozen/scenarios/zsn2027/tools/run_task.py "
                             f"{run_root} $((SLURM_ARRAY_TASK_ID + 0))")
    final_line = final.strip().splitlines()[-1]
    assert "--network none" not in final_line and "EVAC_MAIL_CONFIG=/evac-mail/gmail.ini" in final_line
    assert "finalize_experiment.py" in final_line


def test_docker_requires_tar_and_fingerprint(tmp_path):
    with __import__("pytest").raises(SystemExit, match="--docker-tar"):
        rx.main([str(ZSN_DIR / "experiments" / "smoke.toml"), "--docker", "img", "--print-only",
                 "--runs-root", str(tmp_path)])
    tar = tmp_path / "img.tar"
    tar.write_bytes(b"")
    with __import__("pytest").raises(SystemExit, match="fingerprint"):
        rx.read_docker_fingerprint(str(tar))
    (tmp_path / "img.tar.fingerprint").write_text("sumo1.20.0-0123\n")
    assert rx.read_docker_fingerprint(str(tar)) == "sumo1.20.0-0123"
    env = dict(os.environ, ZSN_USE_CURRENT_PYTHON="1")
    result = subprocess.run([sys.executable, str(ZSN_DIR / "tools" / "run_experiment.py"),
                             str(ZSN_DIR / "experiments" / "smoke.toml"), "--docker", "zsn2027-sumo:1.20.0",
                             "--docker-tar", str(tar), "--exclude", "elgar", "--print-only",
                             "--runs-root", str(tmp_path / "runs"), "--name", "t"], capture_output=True, text=True, env=env)
    assert result.returncode == 0, result.stdout + result.stderr                # login node で docker を呼ばない
    assert "指紋 sumo1.20.0-0123" in result.stdout and "--exclude=elgar" in result.stdout
    manifest = json.loads(next((tmp_path / "runs").iterdir()).joinpath("manifest.json").read_text())
    assert manifest["args"]["docker_fingerprint"] == "sumo1.20.0-0123"


def test_docker_prefix_extra_args():
    run_root = REPO_DIR / "scenarios" / "zsn2027" / "runs" / "never_created"
    prefix = rx.docker_prefix(_docker_args(docker_run_arg=["--userns=keep-id"]), run_root, network=False)
    assert prefix.count(" -v ") == 1 and prefix.endswith("--userns=keep-id zsn2027-sumo:1.20.0")


def test_git_calls_do_not_use_dash_c():
    """計算機の git は古く、-C（1.8.5 以降）がない。git は cwd で呼ぶ。"""
    import re
    for path in [*(ZSN_DIR / "code").rglob("*.py"), *(ZSN_DIR / "tools").rglob("*.py"), *(ZSN_DIR / "tools").glob("*.sh")]:
        text = path.read_text(encoding="utf-8")
        assert not re.search(r'"git",\s*"-C"|git -C ', text), path
    assert rx.git("rev-parse", "HEAD")                                          # cwd で取れる


def test_sensitivity_experiment_has_32_conditions():
    """感度分析（2027-01-01 決定）: 通信方式 3 × 12 の値 − none で通信の値を変える 4 = 32 条件 × 50 seed。"""
    spec = rx.load_spec(ZSN_DIR / "experiments" / "sensitivity.toml")
    conditions = dict(rx.expand_conditions(spec))
    assert len(conditions) == 32 and len(rx.make_tasks(spec)) == 1600
    assert not any(n.startswith("none_range") or n.startswith("none_interval") for n in conditions)
    assert "dtn_range100" in conditions and "none_block0" in conditions
    assert conditions["v2v_va_p400"] == ['condition.communication_mode="v2v_only"', "condition.active_rate=0.5",
                                         "attributes.active.theta_va.mean=5400.0",
                                         "attributes.cautious.theta_va.mean=5900.0"]
    assert all("simulation.tls_all_off=true" not in sets for sets in conditions.values())   # 基準は信号あり


def test_sensitivity_v2_experiment_has_141_conditions():
    """感度分析 v2（2027-01-01）: 41 種 × 3 ＋ 通信・候補の 10 種 × 2 − none の θ_rc 2 = 141 条件 × 50 seed。"""
    spec = rx.load_spec(ZSN_DIR / "experiments" / "sensitivity_v2.toml")
    conditions = dict(rx.expand_conditions(spec))
    assert len(conditions) == 141 and len(rx.make_tasks(spec)) == 7050
    assert "dtn_allowfull" in conditions and "none_allowfull" not in conditions


@pytest.mark.parametrize("name,count,seeds", [("main_v5", 26, (51, 100)), ("heatmap_v5", 147, (51, 100)),
                                              ("sensitivity_v5", 30, (51, 100)), ("pilot_demand_v5", 3, (1001, 1050))])
def test_v5_experiments_change_only_the_intended_keys(name, count, seeds):
    """条件数・seed と、各条件の設定が base.toml から --set に書いた key だけ変わっていること。"""
    spec = rx.load_spec(ZSN_DIR / "experiments" / f"{name}.toml")
    conditions = rx.expand_conditions(spec)
    assert len(conditions) == count and len(rx.make_tasks(spec)) == count * 50
    assert {t["seed"] for t in rx.make_tasks(spec)} == set(range(seeds[0], seeds[1] + 1))

    def flat(value, prefix=""):
        if isinstance(value, dict):
            return {k: v for key, sub in value.items() for k, v in flat(sub, f"{prefix}{key}.").items()}
        return {prefix[:-1]: value}

    base = flat(load_config(ZSN_DIR / spec["experiment"]["config"]))
    seen = set()
    for condition, sets in conditions:
        cfg = flat(load_config(ZSN_DIR / spec["experiment"]["config"], sets))
        changed = {k for k in base if cfg[k] != base[k]}
        assert set(cfg) == set(base) and changed <= {s.split("=", 1)[0] for s in sets}, condition
        seen.add(tuple(sorted((k, str(cfg[k])) for k in cfg)))
    assert len(seen) == count                                          # 同じ設定の条件がない


def test_exclude_unknown_condition_is_error():
    spec = rx.load_spec(ZSN_DIR / "experiments" / "sensitivity.toml")
    spec["experiment"]["exclude"] = ["none_range999"]
    with __import__("pytest").raises(SystemExit, match="exclude"):
        rx.expand_conditions(spec)
