#!/usr/bin/env python3
"""終わっていない回だけを投入し直し、そのあと集計(finalize)を投入する(2026-12-18、hendel 停止の後始末)。

    cd ~/vehicle-assistant-system/scenarios/jip_rev
    python3 tools/redo_missing.py runs/<実験ID> --dry-run          # 何を投入するかだけ表示
    python3 tools/redo_missing.py runs/<実験ID>                    # 投入(既定:basic、hendel を除く、44 並列)

- 「終わっていない回」= status.txt が無い、または status=SUCCESS でない回(tasks.tsv の task_id)。
- 途中で止まった回の run_dir は消さずに runs/_partial/<実験ID>_<時刻>/ へ移す(集計が拾わないよう実験の外へ)。
- 凍結したコード(runs/<実験ID>/frozen)の run_task.sh で、元と同じ設定・同じシードで実行する。
- task_id は 1,000 ごとの配列に分ける(計算機の MaxArraySize = 1001)。EVAC_TASK_OFFSET で元の task_id に戻る。
- 最後に、全配列の終了後に走る finalize を投入する(元の finalize が残っていれば先に scancel すること)。
"""
from __future__ import annotations

import argparse
import csv
import datetime as dt
import json
import os
import shutil
import subprocess
import sys
from pathlib import Path


def missing_tasks(run_root: Path) -> list[dict]:
    with open(run_root / "tasks.tsv") as f:
        rows = list(csv.DictReader(f, delimiter="\t"))
    out = []
    for t in rows:
        st = Path(t["run_dir"]) / "status.txt"
        if not (st.exists() and "status=SUCCESS" in st.read_text(errors="ignore")):
            out.append(t)
    return out


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("run_root")
    ap.add_argument("--partition", default="basic")
    ap.add_argument("--exclude", default="hendel", help="除くノード(空文字で除かない)")
    ap.add_argument("--max-parallel", type=int, default=44)
    ap.add_argument("--mem", default="2G")
    ap.add_argument("--time", default="02:00:00")
    ap.add_argument("--no-finalize", action="store_true", help="集計ジョブを投入しない")
    ap.add_argument("--dry-run", action="store_true")
    a = ap.parse_args()

    run_root = Path(a.run_root).resolve()
    manifest = json.loads((run_root / "manifest.json").read_text())
    name = manifest.get("name", run_root.name)
    planned = int(manifest.get("planned_runs", 0))
    run_task = run_root / "frozen" / "tools" / "slurm" / "run_task.sh"
    finalize = run_root / "frozen" / "tools" / "finalize_experiment.sh"
    jip_rev = run_root.parent.parent            # .../scenarios/jip_rev(元の投入と同じ EVAC_JIP_REV)
    py = os.environ.get("EVAC_PYTHON", "python3")
    for p in (run_task, finalize):
        if not p.exists():
            sys.exit(f"ERROR: {p} がありません")

    todo = missing_tasks(run_root)
    print(f"{run_root.name}: 予定 {planned} 回、終わっていない回 {len(todo)}")
    for t in todo:
        state = "途中で停止" if Path(t["run_dir"]).exists() else "未着手"
        print(f"  task {t['task_id']:>5}  {t['layout']} {t['condition']} {t['variant']} seed {t['seed']}  ({state})")

    # 同じ実験のジョブが残っていないか
    try:
        q = subprocess.run(["squeue", "-h", "-u", os.environ.get("USER", ""), "-o", "%i %j %T"],
                           capture_output=True, text=True, timeout=30).stdout
        left = [l for l in q.splitlines() if f"va_{name}" in l]
        if left:
            print("\n注意:同じ実験のジョブが残っています。元の finalize などは先に scancel してください:")
            print("  " + "\n  ".join(left))
    except Exception as e:      # squeue が使えなくても続ける
        print(f"(squeue を確認できませんでした: {e})")

    if not todo:
        print("投入するものはありません。")
        if not a.no_finalize and not a.dry_run:
            print("集計だけ回す場合:")
            print(f"  sbatch --partition={a.partition} --mem=4G --time={a.time} "
                  f"--export=ALL,EVAC_PYTHON={py},EVAC_JIP_REV={jip_rev} {finalize} {run_root}")
        return 0

    groups: dict[int, list[int]] = {}
    for t in todo:
        tid = int(t["task_id"])
        off = ((tid - 1) // 1000) * 1000
        groups.setdefault(off, []).append(tid - off)

    stamp = dt.datetime.now().strftime("%Y%m%d-%H%M%S")
    common = [f"--partition={a.partition}", "--cpus-per-task=1"]
    if a.exclude:
        common.append(f"--exclude={a.exclude}")
    cmds = []
    for off, idx in sorted(groups.items()):
        arr = ",".join(map(str, sorted(idx)))
        cmds.append(["sbatch", "--parsable", f"--job-name=va_{name}_redo{off // 1000 + 1}",
                     *common, f"--array={arr}%{a.max_parallel}", f"--mem={a.mem}", f"--time={a.time}",
                     f"--output={run_root}/slurm/redo_%A_%a.out", f"--error={run_root}/slurm/redo_%A_%a.out",
                     f"--export=ALL,EVAC_PYTHON={py},EVAC_TASK_OFFSET={off}",
                     str(run_task), str(run_root)])
    fin_cmd = ["sbatch", "--parsable", f"--job-name=va_{name}_finalize", *common,
               "--dependency=afterany:{JOBS}", "--mem=4G", f"--time={a.time}",
               f"--output={run_root}/slurm/finalize_%j.out", f"--error={run_root}/slurm/finalize_%j.out",
               f"--export=ALL,EVAC_PYTHON={py},EVAC_JIP_REV={jip_rev}", str(finalize), str(run_root)]

    print("\n投入するコマンド:")
    for c in cmds:
        print("  " + " ".join(c))
    if not a.no_finalize:
        print("  " + " ".join(fin_cmd))
    if a.dry_run:
        print("\n[dry-run] 投入していません。")
        return 0

    # 途中で止まった回の残りを退避
    moved = 0
    pdir = run_root.parent / "_partial" / f"{run_root.name}_{stamp}"
    for t in todo:
        d = Path(t["run_dir"])
        if d.exists():
            dest = pdir / d.relative_to(run_root)
            dest.parent.mkdir(parents=True, exist_ok=True)
            shutil.move(str(d), str(dest))
            moved += 1
    if moved:
        print(f"\n途中で止まった {moved} 回の残りを {pdir} へ移しました。")

    jobs = []
    for c in cmds:
        jid = subprocess.check_output(c, text=True).strip().split(";")[0]
        jobs.append(jid)
        print(f"submitted {jid}")
    if not a.no_finalize:
        fin_cmd = [x.replace("{JOBS}", ":".join(jobs)) for x in fin_cmd]
        fid = subprocess.check_output(fin_cmd, text=True).strip().split(";")[0]
        jobs.append(fid)
        print(f"finalize {fid}(上の配列の終了後に実行)")
    print(f"\n状況: tools/experiment_status.sh {run_root}")
    print(f"取消: scancel {' '.join(jobs)}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
