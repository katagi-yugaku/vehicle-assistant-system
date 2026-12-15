#!/usr/bin/env python3
"""
DTN − V2V only の到着時刻の差を、出発順(10 分割)ごとに出す。差がどの車に出ているかを見る。

    python3 tools/diff_by_depart.py runs/<実験ID> [--conditions mu100_p010,mu250_p010] [--bins 10]

同じシード・同じ論理車両 ID で差を取り、シードごとに区間の平均 → 50 シードの平均と 95% CI。
出力は標準出力の表(区間ごとの出発時刻の範囲、V2V only の平均旅行時間、差の平均 [95% CI])。
"""
from __future__ import annotations

import argparse
import json
import math
import statistics
from collections import defaultdict
from pathlib import Path

T95 = {49: 2.010}


def load(path: Path) -> dict:
    v = json.loads(path.read_text()).get("vehicles") or {}
    return {k: (x.get("depart_time"), x.get("arrival_time")) for k, x in v.items()}


def ci(xs):
    m = statistics.fmean(xs)
    if len(xs) < 2:
        return m, float("nan")
    t = T95.get(len(xs) - 1, 1.96)
    return m, t * statistics.stdev(xs) / math.sqrt(len(xs))


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("--layout", default="1-1-2")
    ap.add_argument("--conditions", default="mu050_p010,mu100_p010,mu150_p010,mu200_p010,mu250_p010")
    ap.add_argument("--bins", type=int, default=10)
    a = ap.parse_args()
    root = Path(a.run) / a.layout
    for cond in a.conditions.split(","):
        per_bin_diff = defaultdict(list)
        per_bin_tt = defaultdict(list)
        per_bin_dep = defaultdict(list)
        for rd in sorted((root / cond / "v2v_dtn").glob("r*")):
            ro = root / cond / "v2v_only" / rd.name
            if not (rd / "raw.json").is_file() or not (ro / "raw.json").is_file():
                continue
            d, o = load(rd / "raw.json"), load(ro / "raw.json")
            ids = sorted((k for k in d if k in o and d[k][0] is not None and d[k][1] is not None and o[k][1] is not None),
                         key=lambda k: o[k][0])
            n = len(ids)
            sums, tts, cnt = defaultdict(float), defaultdict(float), defaultdict(int)
            for i, k in enumerate(ids):
                b = min(i * a.bins // n, a.bins - 1)
                sums[b] += d[k][1] - o[k][1]
                tts[b] += o[k][1] - o[k][0]
                cnt[b] += 1
                per_bin_dep[b].append(o[k][0])
            for b in cnt:
                per_bin_diff[b].append(sums[b] / cnt[b])
                per_bin_tt[b].append(tts[b] / cnt[b])
        if not per_bin_diff:
            print(f"{cond}: 回が見つかりません")
            continue
        print(f"\n## {cond}(シード {len(per_bin_diff[0])})")
        print("| 出発順 | 出発時刻 [s] | V2V only の旅行時間 [s] | DTN − V2V only の到着差 [s] |")
        print("|---|---|---|---|")
        for b in range(a.bins):
            m, h = ci(per_bin_diff[b])
            dep = per_bin_dep[b]
            print(f"| {b * 100 // a.bins}–{(b + 1) * 100 // a.bins}% | {min(dep):.0f}–{max(dep):.0f} | "
                  f"{statistics.fmean(per_bin_tt[b]):.0f} | {m:+.1f} [{m - h:+.1f}, {m + h:+.1f}] |")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
