#!/usr/bin/env python3
"""行動（経路変更・強制 U ターン・乗り捨て・逆走）の、時間ごと・場所ごと・run ごとの分布を表と図にする。

    python scenarios/zsn2027/tools/action_distribution.py --out DIR --group "none=RUN_DIR の glob" [--group "dtn=..."]

表（この script と、計算機の集計 finalize_experiment.py が書く。matplotlib はいらない）:
  actions_over_time.csv  100 s ごとの件数（1 run の平均と 95% CI）
  actions_by_place.csv   場所ごとの件数（同上）。U ターンは、決めた場所（U ターンの前の道路）で数える
  actions_per_run.csv    run ごとの件数と、最初の避難地（A）が満車になった時刻
図（--out を指定して直接動かしたとき。matplotlib が必要）: actions_<条件>.png
行動の件数は避難性能ではない。件数だけで良し悪しを判断しない。
"""
from __future__ import annotations

import argparse
import csv
import glob
import json
import statistics
import sys
from collections import Counter
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from aggregate import mean_ci  # noqa: E402

BIN_S = 100.0
ACTIONS = (("route_change", "経路変更（自分の意思）"), ("forced_uturn", "強制 U ターン（満車）"),
           ("abandonment", "乗り捨て"), ("wrong_way", "逆走"))
PLACES = (                                                     # 出発地から避難地への順
    ("A 側: 出発地〜Y1", ("-E1", "E100", "E101", "E102", "E103")),
    ("A の手前 (E104–E106)", ("E104", "E105", "E106")),
    ("A の入口直前 (E107)", ("E107",)),
    ("A から戻る道", ("-E104", "-E105", "-E106", "-E107")),
    ("A と B をつなぐ道", tuple(s + e for s in ("", "-") for e in ("E108", "E109", "E140", "E141", "E142", "E143", "E144"))),
    ("B 側: 出発地〜Y2", ("E1", "E120", "E121", "E122", "E123", "E124", "E125", "E126", "E127")),
    ("B の手前 (E128–E129)", ("E128", "E129")),
    ("B の入口直前 (E130)", ("E130",)),
    ("B から戻る道", ("-E128", "-E129", "-E130")),
)
OTHER = "そのほか"
PLACE_OF = {edge: name for name, edges in PLACES for edge in edges}


def _rows(path: Path) -> list[dict]:
    if not path.exists():
        return []
    with path.open(encoding="utf-8") as handle:
        return list(csv.DictReader(handle))


def _opposite(edge: str) -> str:
    return edge[1:] if edge.startswith("-") else "-" + edge


def run_events(run_dir: Path) -> list[tuple]:
    """1 run の行動 [(行動, 時刻, 道路)]。"""
    events = []
    for r in _rows(run_dir / "route_changes.csv"):
        if r["success"] == "True":
            edge = _opposite(r["from_edge_id"]) if r["change_type"] == "uturn" else r["from_edge_id"]
            events.append(("forced_uturn" if r["reason"] == "shelter_full" else "route_change", float(r["execution_time"]), edge))
    events += [("abandonment", float(r["abandoned_time"]), r["edge"]) for r in _rows(run_dir / "abandonment.csv")]
    if not (run_dir / "wrong_way.csv").exists():
        raise SystemExit(f"{run_dir}: wrong_way.csv がない（2027-01-02 より前のコードの run）")
    events += [("wrong_way", float(r["time"]), r["edge"]) for r in _rows(run_dir / "wrong_way.csv")]
    return events


def full_time(run_dir: Path) -> float | None:
    """最初の避難地（A）に、容量と同じ台数の車が着いた時刻。満車にならなければ None。"""
    shelters = json.loads((run_dir / "run_config.json").read_text(encoding="utf-8"))["config"]["shelters"]
    first = next(iter(shelters))
    arrivals = sorted(float(r["arrival_time"]) for r in _rows(run_dir / "vehicles.csv")
                      if r["arrival_shelter"] == first and r["arrival_mode"] == "vehicle")
    capacity = int(shelters[first]["capacity"])
    return arrivals[capacity - 1] if len(arrivals) >= capacity else None


def analyse(run_dirs: list[Path]) -> dict:
    runs = [{"dir": d, "events": run_events(d), "full": full_time(d)} for d in run_dirs]
    last = max((t for r in runs for _, t, _ in r["events"]), default=0.0)
    bins = range(int(last // BIN_S) + 1)
    places = [name for name, _ in PLACES] + [OTHER]
    over_time, by_place = {}, {}
    for action, _ in ACTIONS:
        when = [Counter(int(t // BIN_S) for a, t, _ in r["events"] if a == action) for r in runs]
        where = [Counter(PLACE_OF.get(e, OTHER) for a, _, e in r["events"] if a == action) for r in runs]
        over_time[action] = [mean_ci([c[b] for c in when]) for b in bins]
        by_place[action] = [(p, mean_ci([c[p] for c in where])) for p in places]
    return {"runs": runs, "over_time": over_time, "by_place": by_place}


def _write(path: Path, rows: list[dict]) -> None:
    if not rows:
        return
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def write_tables(groups: dict[str, list[Path]], out: Path) -> dict:
    out.mkdir(parents=True, exist_ok=True)
    results = {label: analyse(dirs) for label, dirs in groups.items() if dirs}
    times, places, per_run = [], [], []
    for label, x in results.items():
        for action, _ in ACTIONS:
            times += [{"group": label, "action": action, "time_from": b * BIN_S, "time_to": (b + 1) * BIN_S, "runs": n,
                       "mean": m, "ci_low": lo, "ci_high": hi} for b, (n, m, _, lo, hi) in enumerate(x["over_time"][action])]
            places += [{"group": label, "action": action, "place": p, "runs": n, "mean": m, "ci_low": lo, "ci_high": hi}
                       for p, (n, m, _, lo, hi) in x["by_place"][action]]
        for r in x["runs"]:
            count = Counter(a for a, _, _ in r["events"])
            per_run.append({"group": label, "run": r["dir"].name, **{a: count[a] for a, _ in ACTIONS},
                            "first_shelter_full_time": "" if r["full"] is None else r["full"]})
    _write(out / "actions_over_time.csv", times)
    _write(out / "actions_by_place.csv", places)
    _write(out / "actions_per_run.csv", per_run)
    return results


def plot(label: str, x: dict, path: Path) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    known = {f.name for f in font_manager.fontManager.ttflist}
    font = next((f for f in ("Hiragino Sans", "Noto Sans CJK JP", "Yu Gothic", "Meiryo", "IPAexGothic") if f in known), None)
    ink, muted, grid = "#191919", "#666666", "#e4e4e4"
    color = {"route_change": "#257de0", "forced_uturn": "#8a8a8a", "abandonment": "#f47230", "wrong_way": "#00b894"}
    style = {"axes.edgecolor": grid, "axes.labelcolor": muted, "xtick.color": muted, "ytick.color": muted, "text.color": ink,
             "axes.unicode_minus": False, "font.size": 9, "axes.spines.top": False, "axes.spines.right": False}
    if font:
        style["font.family"] = font
    runs, n = x["runs"], len(x["runs"])
    full = [r["full"] for r in runs if r["full"] is not None]
    places = [name for name, _ in PLACES] + [OTHER]
    places = [p for p in places if any(dict(x["by_place"][a])[p][1] > 0 for a, _ in ACTIONS)]
    with plt.rc_context(style):
        fig, axes = plt.subplots(len(ACTIONS), 3, figsize=(14, 10.5), sharex="col", gridspec_kw={"width_ratios": [2.3, 1.5, 1.0]})
        top_place = max(dict(x["by_place"][a])[p][1] for a, _ in ACTIONS for p in places) or 1.0
        top_run = max(sum(a == act for a, _, _ in r["events"]) for act, _ in ACTIONS for r in runs) or 1
        for i, (action, name) in enumerate(ACTIONS):
            left, middle, right = axes[i]
            means = [m for _, m, _, _, _ in x["over_time"][action]]
            left.bar([(b + 0.5) * BIN_S for b in range(len(means))], means, width=BIN_S * 0.86, color=color[action], zorder=2)
            left.set_ylim(0, max(max(means, default=0) * 1.18, 1.0))
            left.set_title(f"{name}　1 run 平均 {sum(means):.1f} 件", loc="left", fontsize=10.5, color=ink)
            left.grid(axis="y", color=grid, lw=0.8)
            if full:
                t = statistics.median(full)
                left.axvline(t, color=muted, lw=1.5, ls=(0, (4, 2.7)), zorder=1)
                if i == 0:
                    left.annotate(f"A の満車 {t:.0f} s（中央値、{len(full)}/{n} run）", (t, 1), xycoords=("data", "axes fraction"),
                                  xytext=(-5, -3), textcoords="offset points", ha="right", va="top", color=muted, fontsize=8.5)
            values = [dict(x["by_place"][action])[p][1] for p in places]
            middle.barh(range(len(places)), values, height=0.62, color=color[action], zorder=2)
            middle.set_yticks(range(len(places)), places)
            middle.set_ylim(len(places) - 0.5, -0.5)
            middle.set_xlim(0, top_place * 1.15)
            middle.tick_params(axis="y", length=0, labelsize=8.5)
            middle.grid(axis="x", color=grid, lw=0.8)
            for k, v in enumerate(values):
                if v >= 0.05:
                    middle.annotate(f"{v:.1f}", (v, k), xytext=(3, 0), textcoords="offset points", va="center", color=muted, fontsize=8)
            counts = sorted(sum(a == action for a, _, _ in r["events"]) for r in runs)
            stack = Counter()
            for c in counts:                                  # 近い値は縦に積む
                key = round(c / top_run * 14)
                right.plot(c, stack[key], "o", ms=8, color=color[action], mec="white", mew=1.5, zorder=2, clip_on=False)
                stack[key] += 1
            right.set_ylim(-0.6, max(n * 0.55, 5))
            right.set_xlim(-top_run * 0.03, top_run * 1.05)
            right.set_yticks([])
            right.spines["left"].set_visible(False)
            right.set_title(f"{counts[0]}〜{counts[-1]} 件（中央値 {statistics.median(counts):.0f}）", loc="left", fontsize=9, color=muted)
        axes[-1][0].set_xlabel("時刻 [s]（100 s ごと。縦軸は 1 run あたりの件数）")
        axes[-1][1].set_xlabel("場所ごとの件数（1 run の平均）")
        axes[-1][2].set_xlabel("run ごとの件数（点 1 つ = 1 run）")
        fig.suptitle(f"行動の分布: {label}（{n} run）", x=0.01, ha="left", fontsize=13, color=ink)
        fig.tight_layout(rect=(0, 0, 1, 0.975), h_pad=1.4, w_pad=1.6)
        fig.savefig(path, dpi=150, facecolor="white")
        plt.close(fig)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--out", required=True)
    parser.add_argument("--group", action="append", required=True, metavar="LABEL=GLOB")
    args = parser.parse_args(argv)
    groups = {}
    for item in args.group:
        label, pattern = item.split("=", 1)
        groups[label] = sorted(Path(p) for p in glob.glob(pattern) if (Path(p) / "summary.json").exists())
        if not groups[label]:
            raise SystemExit(f"{label}: run がない（{pattern}）")
    out = Path(args.out)
    for label, x in write_tables(groups, out).items():
        plot(label, x, out / f"actions_{label}.png")
        print(out / f"actions_{label}.png")
    return 0


if __name__ == "__main__":
    sys.exit(main())
