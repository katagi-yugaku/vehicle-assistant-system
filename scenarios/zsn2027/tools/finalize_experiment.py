#!/usr/bin/env python3
"""ZSN2027 の実験が終わったあとの集計・検証・メール（run_experiment.py の集計ジョブ、または --local から呼ばれる）。

    python3 runs/<実験ID>/frozen/scenarios/zsn2027/tools/finalize_experiment.py runs/<実験ID> [--dry-run-mail]

1. タスクの結果（status.txt）を数える。失敗したタスクは run.log の末尾を本文に入れる
2. 条件ごとに tools/aggregate.py で集計する（所要時間の CDF と 95% 信頼区間、指標ごとの平均と CI）
3. tools/verify_runs.py で検証する（運転者の保存、通信なしで通信 0、収容率、属性の抽選、車種）
4. final/summary.md を書き、tools/notify_mail.py でメールを送る（件名 [zsn2027] <実験ID> SUCCESS / INCOMPLETE / FAILED）
   メールの設定は計算機の ~/.config/evac-mail/gmail.ini（JIP 改訂版と同じ。リポジトリには入れない）
メールの送信に失敗しても、集計の結果は final/ に残る。
"""
from __future__ import annotations

import argparse
import csv
import json
import subprocess
import sys
from collections import defaultdict
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import action_distribution  # noqa: E402
import aggregate  # noqa: E402
import verify_runs  # noqa: E402

KEY_METRICS = [
    ("evacuation", "travel_time_from_schedule_mean_s", "所要時間の平均（出発予定から）[s]", 0),
    ("evacuation", "travel_time_mean_s", "所要時間の平均（実際の出発から）[s]", 0),
    ("behavior", "congestion_reentry_encountered_drivers", "渋滞に遭った人", 1),
    ("behavior", "congestion_reentry_drivers", "行動せずに渋滞を抜けて、また入った人", 1),
    ("evacuation", "unarrived_drivers", "未到着", 2),
    ("behavior", "vehicle_abandonment_rate", "乗り捨ての割合", 3),
    ("behavior", "wrong_way", "逆走", 1),
    ("behavior", "wrong_way_dismount", "降車", 1),
    ("behavior", "route_change_by_motivation", "経路変更", 1),
    ("communication", "drivers_acquired_shelter_full", "満杯情報の取得", 1),
    ("check", "collisions", "衝突", 2),
    ("check", "drivers_stopped_over_threshold", "300 s 以上の停止", 2),
]


GROUP_LABELS = (("A_direct", "A に直接"), ("A_to_B", "A から B"), ("A_return", "A に戻った"), ("B_initial", "最初から B"))
INFO_TIMES = (600.0, 900.0, 1200.0, 1500.0, 1800.0, 2400.0, 3000.0, 3600.0)


def _cell(m, digits) -> str:
    if not m or m["mean"] in ("", "nan"):
        return ""
    mean, lo, hi = (float(m[k]) if m[k] not in ("", "nan") else float("nan") for k in ("mean", "ci_low", "ci_high"))
    return f"{mean:.{digits}f}" + (f"（{lo:.{digits}f}〜{hi:.{digits}f}）" if lo == lo else "")


def v5_sections(final: Path, metrics: dict) -> list[str]:
    """メールの本文に足す表: グループ別の所要時間、システムの有無別、情報伝達の時系列、経路変更の棄却。"""
    lines = []
    def table(title, prefix, labels):
        rows = [title, "", "| 条件 | " + " | ".join(f"{label}: 人数・所要時間 [s]・未到着" for _, label in labels) + " |",
                "|---|" + "---|" * len(labels)]
        for cond in sorted(metrics):
            cells = []
            for name, _ in labels:
                get = lambda key: metrics[cond].get(("evacuation", f"{key}[{prefix}:{name}]"))   # noqa: B023
                cells.append(f"{_cell(get('drivers'), 0)}・{_cell(get('travel_time_from_schedule_mean_s'), 0)}・{_cell(get('unarrived_drivers'), 2)}")
            rows.append(f"| {cond} | " + " | ".join(cells) + " |")
        return ["", *rows]
    if any(k[1].endswith("]") for m in metrics.values() for k in m):
        lines += table("## 行き先のグループ別（所要時間は出発予定から）", "group", GROUP_LABELS)
        lines += table("## システムの有無別（所要時間は出発予定から）", "system", (("with_system", "あり"), ("without_system", "なし")))
    path = final / "information_over_time.csv"
    if path.exists():
        rows = [r for r in csv.DictReader(path.open(encoding="utf-8")) if float(r["time"]) in INFO_TIMES]
        by_key = defaultdict(dict)
        for r in rows:
            by_key[(r["group"], r["information"], r["metric"])][float(r["time"])] = r
        for metric, title, digits in (("max_distance_m", "最大伝搬距離 [m]", 0), ("holder_fraction", "受信割合（道路上の全車両に対して）", 3)):
            lines += ["", f"## 情報伝達: {title}（平均と 95% CI。全時刻は information_over_time.csv）", "",
                      "| 条件 | 情報 | " + " | ".join(f"{t:.0f} s" for t in INFO_TIMES) + " |", "|---|---|" + "---|" * len(INFO_TIMES)]
            for (cond, info, kind), values in sorted(by_key.items()):
                if kind == metric:
                    lines.append(f"| {cond} | {info} | " + " | ".join(_cell(values.get(t), digits) for t in INFO_TIMES) + " |")
    path = final / "route_change_rejected_by_edge.csv"
    if path.exists():
        lines += ["", "## 決意による経路変更の棄却（道路別、1 run の平均）", "", "| 条件 | 道路 | 回数 | 人数 |", "|---|---|---|---|"]
        lines += [f"| {r['group']} | {r['edge']} | {float(r['rejected_count_mean']):.1f} | {float(r['rejected_drivers_mean']):.1f} |"
                  for r in csv.DictReader(path.open(encoding="utf-8"))]
    return lines


def tail(path: Path, n: int = 15) -> str:
    try:
        return "\n".join(path.read_text(encoding="utf-8", errors="replace").splitlines()[-n:])
    except OSError:
        return "(run.log なし)"


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("run_root")
    ap.add_argument("--dry-run-mail", action="store_true")
    args = ap.parse_args(argv)
    run_root = Path(args.run_root).resolve()
    manifest = json.loads((run_root / "manifest.json").read_text(encoding="utf-8"))
    final = run_root / "final"
    final.mkdir(exist_ok=True)

    rows = list(csv.DictReader((run_root / "tasks.tsv").open(encoding="utf-8"), delimiter="\t"))
    status = defaultdict(list)
    groups = defaultdict(list)
    elapsed = []
    for r in rows:
        out = run_root / "out" / r["condition"] / f"seed_{r['seed']}"
        st = (out / "status.txt").read_text().split()[0] if (out / "status.txt").exists() else "MISSING"
        if st == "OK" and (out / "summary.json").exists():
            status["OK"].append(r)
            groups[r["condition"]].append(out)
            try:
                elapsed.append(float((out / "status.txt").read_text().split("elapsed_s=")[1].split()[0]))
            except (IndexError, ValueError):
                pass
        else:
            status["FAILED" if st == "FAILED" else "MISSING"].append(r)
    n_ok, n_all = len(status["OK"]), len(rows)
    verdict = "SUCCESS" if n_ok == n_all else ("FAILED" if n_ok == 0 else "INCOMPLETE")

    lines = [f"# ZSN2027 実験 {manifest['run_id']}: {verdict}", "",
             f"- タスク: {n_ok} / {n_all} 成功（失敗 {len(status['FAILED'])}、結果なし {len(status['MISSING'])}）",
             f"- 凍結したコード: {manifest['frozen']['source']}、commit {manifest['frozen']['commit']}"
             + ("（commit していない変更あり）" if manifest["frozen"].get("dirty") else ""),
             f"- 実験定義: {manifest['spec']}、条件 {len(manifest['conditions'])}"]
    if elapsed:
        lines.append(f"- 1 run の時間: 平均 {sum(elapsed) / len(elapsed):.1f} s、最大 {max(elapsed):.1f} s")

    fails = 0
    if groups:
        aggregate.aggregate(dict(sorted(groups.items())), final)
        action_distribution.write_tables(dict(sorted(groups.items())), final)
        results = verify_runs.verify([d for ds in groups.values() for d in ds])
        fails = sum(1 for _, b, _ in results if b == "FAIL")
        vlines = ["# 検証", "", "| 項目 | 判定 | 内容 |", "|---|---|---|"]
        vlines += [f"| {a} | {b} | {c} |" for a, b, c in results] + ["", f"FAIL: {fails}"]
        (final / "verification.md").write_text("\n".join(vlines) + "\n", encoding="utf-8")
        lines.append(f"- 検証（tools/verify_runs.py）: FAIL {fails}" + ("" if fails == 0 else " ← final/verification.md を確認"))
        metrics = defaultdict(dict)
        for m in csv.DictReader((final / "metrics.csv").open(encoding="utf-8")):
            metrics[m["group"]][(m["category"], m["metric"])] = m
        lines += ["", "## 条件ごとの主な指標（run 間の平均。括弧は 95% 信頼区間）", "",
                  "| 条件 | run | " + " | ".join(label for _, _, label, _ in KEY_METRICS) + " |",
                  "|---|---|" + "---|" * len(KEY_METRICS)]
        for cond in sorted(metrics):
            cells = []
            for cat, key, _, digits in KEY_METRICS:
                cells.append(_cell(metrics[cond].get((cat, key)), digits))
            runs = next(iter(metrics[cond].values()))["runs"]
            lines.append(f"| {cond} | {runs} | " + " | ".join(cells) + " |")
        lines += v5_sections(final, metrics)
        lines += ["", "通信性能（情報の取得）と避難性能（所要時間・未到着）は別の指標。行動の数だけで良し悪しを判断しない。"]
    for kind in ("FAILED", "MISSING"):
        for r in status[kind][:5]:
            out = run_root / "out" / r["condition"] / f"seed_{r['seed']}"
            lines += ["", f"## {kind}: タスク {r['index']}（{r['condition']}、seed {r['seed']}）", "```",
                      tail(out / "run.log"), "```"]
    lines += ["", f"置き場所: {run_root}（final/ に metrics.csv・cdf_travel_time.csv・verification.md）"]
    summary = final / "summary.md"
    summary.write_text("\n".join(lines) + "\n", encoding="utf-8")
    (final / "status.json").write_text(json.dumps({"verdict": verdict, "ok": n_ok, "tasks": n_all,
                                                   "verification_fail": fails}, indent=2), encoding="utf-8")
    print(summary.read_text(encoding="utf-8"))

    attach = [final / n for n in ("summary.md", "metrics.csv", "conditions.json", "verification.md",
                                       "information_over_time.csv", "route_change_rejected_by_edge.csv",
                                       "actions_over_time.csv", "actions_by_place.csv", "actions_per_run.csv")]
    cmd = [sys.executable, str(HERE / "notify_mail.py"),
           "--subject", f"[zsn2027] {manifest['run_id']} {verdict}" + (f" (検証 FAIL {fails})" if fails else ""),
           "--body-file", str(summary), "--attach", *[str(p) for p in attach if p.exists()]]
    if args.dry_run_mail:
        cmd.append("--dry-run")
    subprocess.run(cmd, check=False)
    return 0


if __name__ == "__main__":
    sys.exit(main())
