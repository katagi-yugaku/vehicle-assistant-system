#!/usr/bin/env python3
"""
区間ごとの台数・速度の時系列(M1「渋滞が 1 経路にとどまるか、移るか」、R2-3「いつ・どこで混んだか」)。

raw.json の sections(log_sections = true で runner が section_interval 秒ごとに書く
{時刻: {edge: [台数, 平均速度]}})を、区間のまとまりごとに集計する。

    python3 tools/analyze_sections.py runs/<実験ID> [--layout 1-1-2] [--conditions a,b] [--out DIR]

区間(1-1-2):
  pre_x   E0 E1 E20                     出発地 → X
  A1      E43 E25 E26 E7 E42 E41        X → Y(経路 A)
  A2      E14 E15 E150 E16              Y → 入口(経路 A)
  B1      E22 … E18                     X → Z(経路 B)
  B2      E19 … E13                     Z → 入口(経路 B)
  return  "-" で始まる edge             U ターンして X へ戻る道
1-1-4 はこれに YZ(E38 E39 E40、逆向きも)を加える(-E38〜-E40 は return ではなく YZ)。

出力(--out、既定 results/<実験ID>/sections):
  sections_runs.csv    回 × 時刻 × 区間:台数、台数で重みづけした平均速度
  sections_mean.csv    条件 × 版 × 時刻 × 区間:台数のシード平均と 95% CI、平均速度、経路 B の割合
  sections_peaks.csv   条件 × 版 × 区間:ピーク台数(シード平均の最大)とその時刻、渋滞(平均速度 < 3 m/s)の続いた時間
  sections.md          要約の表
  figs/sections_<条件>.png        区間ごとの台数の推移(実線 DTN、点線 V2V only、灰色 通信なし)
  figs/sections_grid_bshare.png   全条件の「経路 B にいる車の割合」の推移
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import re
import statistics
from collections import defaultdict
from pathlib import Path

ROUTE_A1 = ["E43", "E25", "E26", "E7", "E42", "E41"]
ROUTE_A2 = ["E14", "E15", "E150", "E16"]
ROUTE_B1 = ["E22", "E21", "E23", "E29", "E8", "E30", "E31", "E9", "E17", "E32", "E18"]
ROUTE_B2 = ["E19", "E33", "E34", "E35", "E36", "E6", "E10", "E11", "E2", "E3", "E5", "E12", "E13"]
YZ = ["E38", "E39", "E40", "-E38", "-E39", "-E40"]
GROUPS = ["pre_x", "A1", "A2", "B1", "B2", "YZ", "return", "other"]
JAM_SPEED = 3.0          # m/s 未満を「渋滞」とみなす(自由流 9 m/s の 1/3)
VARIANT_STYLE = {"v2v_dtn": "-", "v2v_only": ":", "none": "--"}
VARIANT_LABEL = {"v2v_dtn": "Vehicular DTN", "v2v_only": "V2V only", "none": "No communication"}


def group_of(edge: str, layout: str) -> str:
    if edge in ("E0", "E1", "E20"):
        return "pre_x"
    if edge in ROUTE_A1:
        return "A1"
    if edge in ROUTE_A2:
        return "A2"
    if edge in ROUTE_B1:
        return "B1"
    if edge in ROUTE_B2:
        return "B2"
    if layout == "1-1-4" and edge in YZ:
        return "YZ"
    if edge.startswith("-"):
        return "return"
    return "other"


def find_runs(root: Path, layout: str) -> list[dict]:
    tasks = root / "tasks.tsv"
    if tasks.is_file():
        with open(tasks) as f:
            rows = list(csv.DictReader(f, delimiter="\t"))
        out = []
        for r in rows:
            d = Path(r["run_dir"])
            if not d.is_dir():                       # 実験ディレクトリを移した場合
                d = root / r["layout"] / r["condition"] / r["variant"] / Path(r["run_dir"]).name
            if r["layout"] == layout and (d / "raw.json").is_file():
                out.append({"condition": r["condition"], "variant": r["variant"], "seed": r["seed"], "dir": d})
        return out
    return [{"condition": p.parent.parent.name, "variant": p.parent.name, "seed": p.name, "dir": p}
            for p in sorted(q.parent for q in (root / layout).rglob("raw.json"))]


def ci95(xs):
    if len(xs) < 2:
        return None
    return 1.96 * statistics.stdev(xs) / math.sqrt(len(xs))


def parse_cond(c: str):
    m = re.match(r"mu(\d+)_p(\d+)", c)
    return (int(m.group(1)), int(m.group(2)) / 100) if m else (None, None)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("--layout", default="1-1-2")
    ap.add_argument("--conditions", help="カンマ区切り。既定はすべて")
    ap.add_argument("--extra-run", action="append", default=[],
                    help="同じ条件名の別実験(例: 通信なし E6n-v3)。版を加えて一緒に描く。繰り返し可")
    ap.add_argument("--out")
    a = ap.parse_args()

    root = Path(a.run)
    out = Path(a.out) if a.out else Path("results") / root.name / "sections"
    (out / "figs").mkdir(parents=True, exist_ok=True)
    runs = find_runs(root, a.layout)
    conds_main = sorted({r["condition"] for r in runs})
    for extra in a.extra_run:
        runs += [r for r in find_runs(Path(extra), a.layout) if r["condition"] in conds_main]
    if a.conditions:
        want = set(a.conditions.split(","))
        runs = [r for r in runs if r["condition"] in want]
    if not runs:
        print("sections: 対象の回がありません")
        return 0

    # 回ごと:時刻 → 区間 → [台数, 台数×速度]
    per_run = {}
    interval = None
    with open(out / "sections_runs.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["condition", "variant", "seed", "t", "group", "n_vehicles", "mean_speed"])
        for r in runs:
            raw = json.loads((r["dir"] / "raw.json").read_text())
            sec = raw.get("sections") or {}
            if not sec:
                continue
            interval = interval or raw.get("section_interval")
            series = {}
            for t, edges in sec.items():
                agg = defaultdict(lambda: [0, 0.0])
                for edge, (n, v) in edges.items():
                    g = group_of(edge, a.layout)
                    agg[g][0] += n
                    agg[g][1] += n * v
                series[int(t)] = agg
                for g, (n, nv) in sorted(agg.items()):
                    w.writerow([r["condition"], r["variant"], r["seed"], int(t), g, n, round(nv / n, 3) if n else ""])
            per_run[(r["condition"], r["variant"], r["seed"])] = series
    if not per_run:
        print("sections: raw.json に sections がありません(log_sections = true の実験ですか)")
        return 0

    # 条件 × 版 × 時刻 × 区間 のシード平均(記録のない時刻 = 0 台)
    keys = defaultdict(list)
    for (c, v, s) in per_run:
        keys[(c, v)].append(s)
    mean_rows, peaks, curves = [], [], {}
    for (c, v), seeds in sorted(keys.items()):
        times = sorted({t for s in seeds for t in per_run[(c, v, s)]})
        cur = {g: [] for g in GROUPS + ["B_share"]}
        jam_time = defaultdict(float)
        for t in times:
            sums = {}
            for g in GROUPS:
                ns = [per_run[(c, v, s)].get(t, {}).get(g, [0, 0.0])[0] for s in seeds]
                nv = sum(per_run[(c, v, s)].get(t, {}).get(g, [0, 0.0])[1] for s in seeds)
                m = statistics.fmean(ns)
                h = ci95(ns)
                spd = nv / sum(ns) if sum(ns) else None
                sums[g] = m
                cur[g].append((t, m))
                if spd is not None and spd < JAM_SPEED and m >= 1:
                    jam_time[g] += interval or 30
                mean_rows.append([c, v, len(seeds), t, g, round(m, 2), round(h, 2) if h is not None else "",
                                  round(spd, 3) if spd is not None else ""])
            on_routes = sums["A1"] + sums["A2"] + sums["B1"] + sums["B2"]
            share = (sums["B1"] + sums["B2"]) / on_routes if on_routes >= 1 else None
            cur["B_share"].append((t, share))
            mean_rows.append([c, v, len(seeds), t, "B_share", round(share, 4) if share is not None else "", "", ""])
        curves[(c, v)] = cur
        for g in GROUPS:
            pts = [(t, m) for t, m in cur[g] if m is not None]
            if not pts or max(m for _, m in pts) == 0:
                continue
            tp, mp = max(pts, key=lambda x: x[1])
            peaks.append([c, v, len(seeds), g, round(mp, 1), tp, round(jam_time[g])])
        bs = [(t, x) for t, x in cur["B_share"] if x is not None and 1200 <= t <= 2400]
        peaks.append([c, v, len(seeds), "B_share_1200-2400", round(statistics.fmean(x for _, x in bs), 3) if bs else "", "", ""])

    with open(out / "sections_mean.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["condition", "variant", "seeds", "t", "group", "n_mean", "n_ci95", "mean_speed"])
        w.writerows(mean_rows)
    with open(out / "sections_peaks.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["condition", "variant", "seeds", "group", "peak_n", "peak_t", "jam_seconds"])
        w.writerows(peaks)

    # 要約(条件 × 版:A・B のピーク台数と時刻、渋滞の続いた時間、1200〜2400 s の経路 B の割合)
    pk = {(p[0], p[1], p[3]): p for p in peaks}
    lines = [f"# 区間ごとの台数({root.name}、{a.layout})", "",
             f"区間の台数はシード平均。渋滞 = 台数で重みづけした平均速度 < {JAM_SPEED} m/s の時間(区間内に平均 1 台以上)。",
             "B 割合 = 経路上(A1+A2+B1+B2)の車のうち経路 B(B1+B2)にいる割合の、1,200〜2,400 s の平均。", "",
             "| 条件 | 版 | A1 ピーク(台 @ s) | A1 渋滞 s | A2 ピーク | B1 ピーク | B1 渋滞 s | B2 ピーク | B2 渋滞 s | 戻り道 ピーク | 分岐前 ピーク | 分岐前 渋滞 s | B 割合 |",
             "|---|---|---|---|---|---|---|---|---|---|---|---|---|"]

    def cell(c, v, g, what):
        p = pk.get((c, v, g))
        if not p:
            return "0"
        return f"{p[4]} @ {p[5]}" if what == "peak" else str(p[6])

    for (c, v) in sorted(curves):
        lines.append(f"| {c} | {v} | {cell(c, v, 'A1', 'peak')} | {cell(c, v, 'A1', 'jam')} | {cell(c, v, 'A2', 'peak')} | "
                     f"{cell(c, v, 'B1', 'peak')} | {cell(c, v, 'B1', 'jam')} | {cell(c, v, 'B2', 'peak')} | {cell(c, v, 'B2', 'jam')} | "
                     f"{cell(c, v, 'return', 'peak')} | {cell(c, v, 'pre_x', 'peak')} | {cell(c, v, 'pre_x', 'jam')} | "
                     f"{pk.get((c, v, 'B_share_1200-2400'), [''] * 5)[4]} |")
    (out / "sections.md").write_text("\n".join(lines) + "\n")

    # 図
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("sections: matplotlib がないので図は作りません")
        return 0
    colors = {"pre_x": "black", "A1": "tab:blue", "A2": "tab:cyan", "B1": "tab:red", "B2": "tab:orange",
              "YZ": "tab:purple", "return": "tab:green"}
    conds = sorted({c for c, _ in curves})
    for c in conds:
        fig, ax = plt.subplots(figsize=(8, 4))
        for v in sorted({v for cc, v in curves if cc == c}):
            for g, col in colors.items():
                pts = curves[(c, v)][g]
                if pts and max(m for _, m in pts) > 0:
                    ax.plot([t for t, _ in pts], [m for _, m in pts], VARIANT_STYLE.get(v, "-"), color=col,
                            lw=1.2, label=f"{g} ({VARIANT_LABEL.get(v, v)})")
        ax.set_xlabel("Time [s]")
        ax.set_ylabel("Vehicles on section (seed mean)")
        ax.set_title(f"{a.layout} {c}: vehicles by section")
        ax.grid(alpha=0.3)
        ax.legend(fontsize=6, ncol=2)
        fig.tight_layout()
        fig.savefig(out / "figs" / f"sections_{c}.png", dpi=110)
        plt.close(fig)

    mus = sorted({parse_cond(c)[0] for c in conds if parse_cond(c)[0] is not None})
    ps = sorted({parse_cond(c)[1] for c in conds if parse_cond(c)[1] is not None}, reverse=True)
    if mus and ps:
        fig, axes = plt.subplots(len(ps), len(mus), figsize=(2.6 * len(mus), 1.9 * len(ps)), sharex=True, sharey=True,
                                 squeeze=False)
        for i, p in enumerate(ps):
            for j, mu in enumerate(mus):
                ax = axes[i][j]
                c = f"mu{mu:03d}_p{int(round(p * 100)):03d}"
                for v in sorted({v for cc, v in curves if cc == c}):
                    pts = [(t, x) for t, x in curves[(c, v)]["B_share"] if x is not None]
                    ax.plot([t for t, _ in pts], [x for _, x in pts], VARIANT_STYLE.get(v, "-"), lw=1,
                            label=VARIANT_LABEL.get(v, v))
                ax.set_title(f"μθ={mu}, P={p}", fontsize=7)
                ax.grid(alpha=0.3)
                ax.tick_params(labelsize=6)
        handles, labels = [], []
        for row in axes:
            for ax in row:
                for h, l in zip(*ax.get_legend_handles_labels()):
                    if l not in labels:
                        handles.append(h)
                        labels.append(l)
        if handles:
            fig.legend(handles, labels, fontsize=7, loc="upper right")
        if hasattr(fig, "supxlabel"):                 # matplotlib 3.4 以降
            fig.supxlabel("Time [s]", fontsize=8)
            fig.supylabel("Share of vehicles on route B", fontsize=8)
        else:
            axes[-1][0].set_xlabel("Time [s]", fontsize=7)
            axes[-1][0].set_ylabel("Share on route B", fontsize=7)
        fig.tight_layout()
        fig.savefig(out / "figs" / "sections_grid_bshare.png", dpi=110)
        plt.close(fig)
    print(f"出力: {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
