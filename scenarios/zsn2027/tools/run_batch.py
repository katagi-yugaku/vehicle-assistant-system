"""Run one condition of ZSN2027 for a range of seeds, in parallel (local Python or the Docker image).

    python scenarios/zsn2027/tools/run_batch.py --name calib/no_action --seeds 1001-1050 --jobs 8 \
        --set 'condition.communication_mode="none"' --set condition.active_rate=0.5

Each run goes to <results-root>/<name>/seed_<seed>/ with its stdout/stderr in run.log (dedicated per-run
logs; nothing is written to the shared logs/ directory). Runs whose summary.json already exists are
skipped unless --force, so an interrupted batch can be resumed with the same command.
--docker runs every seed through tools/docker_run.sh (the lab server).
"""

from __future__ import annotations

import argparse
import concurrent.futures as cf
import os
import subprocess
import sys
import time
from pathlib import Path

ZSN_DIR = Path(__file__).resolve().parent.parent
REPO_DIR = ZSN_DIR.parent.parent
ENTRY = ZSN_DIR / "code" / "run_zsn2027.py"
DOCKER = ZSN_DIR / "tools" / "docker_run.sh"


def parse_seeds(text: str) -> list[int]:
    seeds = []
    for part in text.split(","):
        if "-" in part:
            a, b = part.split("-")
            seeds += list(range(int(a), int(b) + 1))
        else:
            seeds.append(int(part))
    return seeds


def run_one(seed: int, args) -> tuple[int, int, float]:
    run_dir = Path(args.results_root) / args.name / f"seed_{seed}"
    if (run_dir / "summary.json").exists() and not args.force:
        return seed, 0, 0.0
    run_dir.mkdir(parents=True, exist_ok=True)
    rel_out = os.path.relpath(run_dir, REPO_DIR)
    run_args = ["--config", args.config, "--seed", str(seed), "--output-dir", rel_out, "--overwrite"]
    for item in args.set:
        run_args += ["--set", item]
    cmd = ([str(DOCKER), *run_args] if args.docker
           else [sys.executable, "-B", str(ENTRY), *run_args])
    start = time.time()
    with (run_dir / "run.log").open("w", encoding="utf-8") as log:
        code = subprocess.call(cmd, cwd=REPO_DIR, stdout=log, stderr=subprocess.STDOUT)
    return seed, code, time.time() - start


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--name", required=True, help="results sub-directory, e.g. main/dtn_R0.5")
    parser.add_argument("--seeds", required=True, help="e.g. 1-50 or 1001-1050 or 1,2,5")
    parser.add_argument("--config", default="scenarios/zsn2027/configs/base.toml")
    parser.add_argument("--set", action="append", default=[], metavar="KEY=VALUE")
    parser.add_argument("--jobs", type=int, default=max(1, (os.cpu_count() or 2) - 1))
    parser.add_argument("--results-root", default=str(ZSN_DIR / "results"))
    parser.add_argument("--docker", action="store_true", help="run through tools/docker_run.sh")
    parser.add_argument("--force", action="store_true", help="rerun seeds that already have summary.json")
    args = parser.parse_args(argv)
    seeds = parse_seeds(args.seeds)
    failed = []
    with cf.ThreadPoolExecutor(max_workers=args.jobs) as pool:
        for seed, code, elapsed in pool.map(lambda s: run_one(s, args), seeds):
            status = "skip" if elapsed == 0 and code == 0 else ("ok" if code == 0 else f"FAIL({code})")
            print(f"[{args.name}] seed {seed}: {status} {elapsed:.1f}s", flush=True)
            if code != 0:
                failed.append(seed)
    if failed:
        print(f"[{args.name}] failed seeds: {failed}")
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
