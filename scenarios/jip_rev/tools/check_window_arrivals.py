#!/usr/bin/env python3
"""時間窓 W の中に、各経路の車が実際に到着しているかを確かめる(v3g、M2・R2-1)。

    python3 tools/check_window_arrivals.py runs/<実験ID> [--step 10] [--out DIR]
    python3 tools/check_window_arrivals.py path/to/raw.json ...      (raw.json を直接指定してもよい)

避難所の表(evacuation_time.windowed_route_average)と同じ定義で数える:
  - 経路の鍵 = 到着時の traci.vehicle.getRoute(到着した SUMO 車両の経路)
  - 窓 = 到着時刻が (t − W, t] の車。W・最低台数は raw.json の flags(avg_window_s・avg_window_min_samples)
  - 窓の中が最低台数未満なら、表は直近の最低台数分まで遡る(古い値になる)
判断が引くのは E0 から始まる鍵だけ(routing.ORIGIN_EDGE_ID)。それ以外の鍵(前方変更・U ターンで
経路を作り直した車)は「表には載るが判断では引かれない」ものとして別に数える。

出力(回ごと・経路ごと):
  n_arr         到着台数
  first / last  最初・最後の到着時刻 [s]
  max_gap       連続する到着の間隔の最大 [s](> W なら窓が空になる時間がある)
  cov_min       最初の到着から最後の到着までのうち、窓の中に最低台数以上の到着がある時間の割合
  cov_1         同じく、窓の中に 1 台以上ある時間の割合
  stale_max     窓が最低台数未満で遡ったとき、使う記録の最新の到着の古さの最大 [s]
"""
from __future__ import annotations

import argparse
import csv
import json
import statistics
import sys
from collections import defaultdict
from pathlib import Path

ORIGIN = "E0"
# 経路の名前(rou.xml の 4 本)。道路の列で照合する
NAMED = {
    ("E0", "E1", "E20", "E43", "E25", "E26", "E7", "E42", "E41", "E14", "E15", "E150", "E16"): "E0_E16_0 (X-Y-入口1)",
    ("E0", "E1", "E20", "E22", "E21", "E23", "E29", "E8", "E30", "E31", "E9", "E17", "E32", "E18", "E19", "E33",
     "E34", "E35", "E36", "E6", "E10", "E11", "E2", "E3", "E5", "E12", "E13"): "E0_E13_0 (X-Z-入口2)",
    ("E0", "E1", "E20", "E43", "E25", "E26", "E7", "E42", "E41", "-E40", "-E39", "-E38", "E19", "E33", "E34",
     "E35", "E36", "E6", "E10", "E11", "E2", "E3", "E5", "E12", "E13"): "E0_E13_1 (X-Y-YZ-Z-入口2)",
    ("E0", "E1", "E20", "E22", "E21", "E23", "E29", "E8", "E30", "E31", "E9", "E17", "E32", "E18", "E38", "E39",
     "E40", "E14", "E15", "E150", "E16"): "E0_E16_1 (X-Z-YZ-Y-入口1)",
}


def label(route: tuple[str, ...]) -> str:
    if route in NAMED:
        return NAMED[route]
    if route and route[0] == ORIGIN:
        return f"E0 その他 ->{route[-1]}"
    return f"判断で引かれない鍵 {route[0] if route else '?'}->{route[-1] if route else '?'}"


def find_raws(paths: list[str]) -> list[Path]:
    out: list[Path] = []
    for p in map(Path, paths):
        if p.is_file():
            out.append(p)
        else:
            out.extend(sorted(p.rglob("raw.json")))
    return out


def run_key(raw_path: Path, d: dict) -> tuple[str, str, str, str]:
    parts = raw_path.parent.parts
    # runs/<ID>/<layout>/<cond>/<variant>/rNNN/raw.json
    if len(parts) >= 4 and parts[-1].startswith("r"):
        return (str(d.get("layout") or parts[-4]), parts[-3], parts[-2], parts[-1])
    return (str(d.get("layout")), "", raw_path.parent.name, str(d.get("seed")))


def analyse(raw_path: Path, step: float) -> list[dict]:
    d = json.loads(raw_path.read_text())
    flags = d.get("flags") or {}
    W = float(flags.get("avg_window_s") or 300.0)
    nmin = int(flags.get("avg_window_min_samples") or 3)
    by_route: dict[tuple, list[float]] = defaultdict(list)
    for v in (d.get("vehicles") or {}).values():
        if v.get("arrival_time") is None:
            continue
        by_route[tuple(v.get("arrival_route") or ())].append(float(v["arrival_time"]))
    lay, cond, var, seed = run_key(raw_path, d)
    rows = []
    for route, times in by_route.items():
        times.sort()
        first, last = times[0], times[-1]
        gaps = [b - a for a, b in zip(times, times[1:])]
        n_t = n_min = n_1 = 0
        stale_max = 0.0
        t = first
        while t <= last + 1e-9:
            inw = [a for a in times if t - W < a <= t + 1e-9]
            n_t += 1
            if len(inw) >= nmin:
                n_min += 1
            else:
                upto = [a for a in times if a <= t + 1e-9][-nmin:]
                stale_max = max(stale_max, t - max(upto))
            if inw:
                n_1 += 1
            t += step
        rows.append({
            "layout": lay, "condition": cond, "variant": var, "seed": seed,
            "route": label(route), "n_arr": len(times),
            "first": round(first, 1), "last": round(last, 1),
            "max_gap": round(max(gaps), 1) if gaps else None,
            "cov_min": round(n_min / n_t, 3) if n_t else None,
            "cov_1": round(n_1 / n_t, 3) if n_t else None,
            "stale_max": round(stale_max, 1),
            "W": W, "min_samples": nmin,
        })
    return rows


def med(xs):
    xs = [x for x in xs if isinstance(x, (int, float))]
    return round(statistics.median(xs), 3) if xs else None


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("paths", nargs="+")
    ap.add_argument("--step", type=float, default=10.0)
    ap.add_argument("--out", default=None, help="CSV の出力先ディレクトリ(既定:最初の引数がディレクトリならその下の analysis/)")
    a = ap.parse_args()
    raws = find_raws(a.paths)
    if not raws:
        sys.exit("raw.json が見つかりません")
    rows = [r for p in raws for r in analyse(p, a.step)]
    first = Path(a.paths[0])
    out_dir = Path(a.out) if a.out else (first / "analysis" if first.is_dir() else first.parent)
    out_dir.mkdir(parents=True, exist_ok=True)
    with open(out_dir / "window_arrivals_runs.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)

    groups: dict[tuple, list[dict]] = defaultdict(list)
    for r in rows:
        groups[(r["layout"], r["condition"], r["variant"], r["route"])].append(r)
    print(f"# 時間窓内の到着(W = {rows[0]['W']:.0f} s、最低 {rows[0]['min_samples']} 台、{len(raws)} 回)\n")
    print("シードの中央値。cov_min = 最初〜最後の到着のうち窓に最低台数以上ある時間の割合、"
          "cov_1 = 1 台以上ある割合、max_gap = 到着間隔の最大、stale_max = 遡ったときの古さの最大\n")
    print("| 構成 | 条件 | 版 | 経路 | 回数 | 到着台数 | 最初の到着 | max_gap | cov_min | cov_1 | stale_max |")
    print("|---|---|---|---|---|---|---|---|---|---|---|")
    for (lay, cond, var, route), rs in sorted(groups.items()):
        print(f"| {lay} | {cond} | {var} | {route} | {len(rs)} | {med([r['n_arr'] for r in rs])} | "
              f"{med([r['first'] for r in rs])} | {med([r['max_gap'] for r in rs])} | "
              f"{med([r['cov_min'] for r in rs])} | {med([r['cov_1'] for r in rs])} | "
              f"{med([r['stale_max'] for r in rs])} |")
    print(f"\nCSV: {out_dir / 'window_arrivals_runs.csv'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
