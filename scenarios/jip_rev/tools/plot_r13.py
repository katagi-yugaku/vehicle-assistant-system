#!/usr/bin/env python3
"""
analyze_r13.py の r13_summary.csv から図と要約を作る(R1-3)。

    python3 tools/plot_r13.py results/<実験ID>/r13

出力:
  figs/r13_groups.png   群ごとの到着時刻の差(DTN − V2V only、シード平均と 95% CI)。横軸 μθ、線 = P
  r13_brief.md          群ごとに「CI が 0 より上(DTN の方が遅い)」「0 より下」「0 をまたぐ」の条件数と、
                        群の 1 回あたり台数・差の範囲
"""
from __future__ import annotations

import csv
import re
import sys
from collections import defaultdict
from pathlib import Path

GROUPS = ["carrier", "relay", "changed", "not_changed", "no_info"]
LABEL = {"carrier": "Carried (store-carry-forward)", "relay": "Relayed fresh table", "changed": "Received, changed route",
         "not_changed": "Received, kept route", "no_info": "Never received"}


def num(x):
    try:
        v = float(x)
    except (TypeError, ValueError):
        return None
    return None if v != v else v          # nan → None


def main() -> int:
    d = Path(sys.argv[1])
    rows = list(csv.DictReader(open(d / "r13_summary.csv")))
    by = defaultdict(list)
    for r in rows:
        by[r["group"]].append(r)

    lines = ["# R1-3 群別の要約(DTN − V2V only の到着時刻の差、シードを単位にした 95% CI)", "",
             "| 群 | 1 回あたり台数(範囲) | 差の平均の範囲 [s] | CI が 0 より上(DTN で遅い) | 0 より下(DTN で早い) | 0 をまたぐ | 対象条件 |",
             "|---|---|---|---|---|---|---|"]
    for g in GROUPS:
        rs = [r for r in by.get(g, []) if num(r["d_cmp_lo"]) is not None]
        if not rs:
            lines.append(f"| {g} | 0 | - | - | - | - | 0 |")
            continue
        per = [num(r["per_run"]) for r in rs]
        mean = [num(r["d_cmp_mean"]) for r in rs]
        up = sum(num(r["d_cmp_lo"]) > 0 for r in rs)
        down = sum(num(r["d_cmp_hi"]) < 0 for r in rs)
        lines.append(f"| {g} | {min(per):.1f}〜{max(per):.1f} | {min(mean):+.1f}〜{max(mean):+.1f} | {up} | {down} | "
                     f"{len(rs) - up - down} | {len(rs)} |")
    lines += ["", "- 群は DTN の実行で決めている。「運んだから遅れた」という因果までは言えない(同じ車の V2V only の回と比べた差)。",
              "- 25 条件 × 5 群の多重比較に注意。本文では代表条件、全体は上の条件数でまとめる。"]
    (d / "r13_brief.md").write_text("\n".join(lines) + "\n")

    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        return 0
    (d / "figs").mkdir(exist_ok=True)
    fig, axes = plt.subplots(1, len(GROUPS), figsize=(3.2 * len(GROUPS), 3.2), sharey=True)
    for ax, g in zip(axes, GROUPS):
        lines_by_p = defaultdict(list)
        for r in by.get(g, []):
            m = re.match(r"mu(\d+)_p(\d+)", r["cond"])
            if not m or num(r["d_cmp_mean"]) is None:
                continue
            lines_by_p[int(m.group(2)) / 100].append((int(m.group(1)), num(r["d_cmp_mean"]),
                                                     num(r["d_cmp_lo"]), num(r["d_cmp_hi"])))
        for p in sorted(lines_by_p):
            pts = sorted(lines_by_p[p])
            xs = [x + (p - 0.2) * 20 for x, *_ in pts]           # 重なりを避けて少しずらす
            ys = [y for _, y, _, _ in pts]
            err = [[y - lo for _, y, lo, _ in pts], [hi - y for _, y, _, hi in pts]]
            ax.errorbar(xs, ys, yerr=err, marker="o", ms=3, capsize=2, lw=1, label=f"P={p}")
        ax.axhline(0, color="gray", lw=0.8)
        ax.set_title(LABEL[g], fontsize=8)
        ax.set_xlabel("μθ [s]")
        ax.grid(alpha=0.3)
    axes[0].set_ylabel("Arrival time: DTN − V2V only [s]")
    axes[-1].legend(fontsize=6)
    fig.tight_layout()
    fig.savefig(d / "figs" / "r13_groups.png", dpi=120)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
