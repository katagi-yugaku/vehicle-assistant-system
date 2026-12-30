#!/usr/bin/env python3
"""ZSN2027 の実験の進み具合を表示する。

    python3 scenarios/zsn2027/tools/experiment_status.py scenarios/zsn2027/runs/<実験ID>
"""
from __future__ import annotations

import csv
import sys
from collections import Counter
from pathlib import Path


def main(argv=None) -> int:
    run_root = Path((sys.argv[1:] if argv is None else argv)[0]).resolve()
    rows = list(csv.DictReader((run_root / "tasks.tsv").open(encoding="utf-8"), delimiter="\t"))
    counts, by_cond = Counter(), {}
    for r in rows:
        out = run_root / "out" / r["condition"] / f"seed_{r['seed']}"
        st = (out / "status.txt").read_text().split()[0] if (out / "status.txt").exists() else (
            "RUNNING" if (out / "run.log").exists() else "PENDING")
        counts[st] += 1
        by_cond.setdefault(r["condition"], Counter())[st] += 1
    print(f"{run_root.name}: {len(rows)} タスク  " + "  ".join(f"{k} {v}" for k, v in sorted(counts.items())))
    for cond, c in sorted(by_cond.items()):
        if c.get("FAILED"):
            print(f"  {cond}: " + "  ".join(f"{k} {v}" for k, v in sorted(c.items())))
    final = run_root / "final" / "status.json"
    print("集計: " + (final.read_text().strip() if final.exists() else "まだ"))
    return 0


if __name__ == "__main__":
    sys.exit(main())
