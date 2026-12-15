#!/usr/bin/env python3
"""
分岐前の受け取りが「判断が分かれる前」に決まっているかを時刻で確かめる(check_prex_delivery.py の続き)。

    python3 tools/check_prex_timing.py runs/<実験ID> [--layout 1-1-2] [--ref mu150_p010] [--out DIR]

回ごとに出すもの:
  t_first_change   その回で最初に経路変更が成功した時刻
  t_div            同じシード・同じ版の全条件の t_first_change の最小値(= 条件の間で動きが分かれ始める時刻)
  t_diff_all       information.jsonl.gz のラウンドの記録(全車の位置・情報)が基準条件(--ref)と最初に違った時刻
  t_diff_prex      分岐前(E0/E1/E20)にいる車の記録だけで比べて最初に違った時刻
  n_target / n_got / n_miss       対象 / X までに受け取った / 受け取れなかった台数(check_prex_delivery.py と同じ定義)
  got_before_div   受け取った車のうち t_div より前に受け取った台数
  miss_left_before_div / miss_left_after_div   受け取れなかった車のうち、t_div より前 / 後に分岐前を出た台数
  miss_lag_median  受け取れなかった車の(分岐前を出た時刻 − t_div)の中央値。正なら分かれた後に X を通っている
  miss_left_after_diff_prex       受け取れなかった車のうち、t_diff_prex より後に分岐前を出た台数
出力: prex_timing_runs.csv、prex_timing.md
"""
from __future__ import annotations

import argparse
import csv
import gzip
import hashlib
import json
import statistics
import sys
from collections import defaultdict
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from check_prex_delivery import PRE_X, find_runs, logical_ids  # noqa: E402


def row_key(r: list) -> str:
    return json.dumps(r, separators=(",", ":"))


def scan(run_dir: Path) -> dict:
    raw = json.loads((run_dir / "raw.json").read_text())
    imap = logical_ids(raw)
    changes = [e.get("execution_time") or e.get("decision_time") for e in raw.get("route_change_events") or []
               if e.get("success")]
    t_first_change = min(changes) if changes else None

    t_avail = None
    first_prex, last_prex, left_prex, got = {}, {}, {}, {}
    h_all, h_prex = {}, {}
    with gzip.open(run_dir / "information.jsonl.gz", "rt") as f:
        for line in f:
            rec = json.loads(line)
            t = rec["t"]
            rows = rec["v"]
            srt = sorted(rows, key=lambda r: str(r[0]))
            h_all[t] = hashlib.sha1("|".join(row_key(r) for r in srt).encode()).hexdigest()
            h_prex[t] = hashlib.sha1("|".join(row_key(r) for r in srt if r[1] in PRE_X).encode()).hexdigest()
            if t_avail is None and any(r[8] and r[7] >= 2 for r in rows):
                t_avail = t
            for sid, edge, lp, x, y, comm, info_t, n, direct, comp in rows:
                lid = imap.get(sid, sid)
                if edge in PRE_X:
                    first_prex.setdefault(lid, t)
                    last_prex[lid] = t
                    if comm and n >= 2 and lid not in got:
                        got[lid] = t
                elif lid in last_prex and lid not in left_prex:
                    left_prex[lid] = t

    res = {"t_first_change": t_first_change, "t_avail": t_avail, "h_all": h_all, "h_prex": h_prex}
    if t_avail is None:
        res.update(target=[], got={}, left={})
        return res
    target = [lid for lid in first_prex
              if not (left_prex.get(lid) is not None and left_prex[lid] <= max(first_prex[lid], t_avail))]
    recv = {lid: got[lid] for lid in target
            if lid in got and (left_prex.get(lid) is None or got[lid] <= left_prex[lid])}
    res.update(target=target, got=recv, left={lid: left_prex.get(lid) for lid in target})
    return res


def first_diff(a: dict, b: dict):
    for t in sorted(set(a) | set(b)):
        if a.get(t) != b.get(t):
            return t
    return None


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("--layout", default="1-1-2")
    ap.add_argument("--ref", default="mu150_p010", help="比べる基準の条件")
    ap.add_argument("--out")
    a = ap.parse_args()
    root = Path(a.run)
    out = Path(a.out) if a.out else Path("results") / root.name / "prex"
    out.mkdir(parents=True, exist_ok=True)

    runs = find_runs(root, a.layout)
    scanned = {}
    for i, r in enumerate(runs, 1):
        scanned[(r["condition"], r["variant"], str(r["seed"]))] = scan(r["dir"])
        if i % 100 == 0:
            print(f"  {i}/{len(runs)}", flush=True)

    tdiv = defaultdict(lambda: None)
    for (c, v, s), d in scanned.items():
        t = d["t_first_change"]
        if t is not None and (tdiv[(v, s)] is None or t < tdiv[(v, s)]):
            tdiv[(v, s)] = t

    rows = []
    for (c, v, s), d in sorted(scanned.items()):
        ref = scanned.get((a.ref, v, s))
        t_div = tdiv[(v, s)]
        t_da = first_diff(d["h_all"], ref["h_all"]) if ref is not None and c != a.ref else ""
        t_dp = first_diff(d["h_prex"], ref["h_prex"]) if ref is not None and c != a.ref else ""
        miss = [lid for lid in d["target"] if lid not in d["got"]]
        left_m = [d["left"][lid] for lid in miss if d["left"][lid] is not None]
        lags = [x - t_div for x in left_m] if t_div is not None else []
        rows.append({
            "condition": c, "variant": v, "seed": s,
            "t_avail": d["t_avail"], "t_first_change": d["t_first_change"], "t_div": t_div,
            "t_diff_all": "none" if t_da is None else t_da, "t_diff_prex": "none" if t_dp is None else t_dp,
            "n_target": len(d["target"]), "n_got": len(d["got"]), "n_miss": len(miss),
            "got_before_div": sum(1 for x in d["got"].values() if t_div is not None and x < t_div),
            "miss_left_before_div": sum(1 for x in left_m if t_div is not None and x < t_div),
            "miss_left_after_div": sum(1 for x in left_m if t_div is not None and x >= t_div),
            "miss_never_left": len(miss) - len(left_m),
            "miss_lag_median": round(statistics.median(lags), 1) if lags else "",
            "miss_left_after_diff_prex": (sum(1 for x in left_m if isinstance(t_dp, (int, float)) and x >= t_dp)
                                          if c != a.ref else ""),
        })
    fields = list(rows[0]) if rows else ["condition"]
    with open(out / "prex_timing_runs.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        w.writerows(rows)

    def m(xs):
        xs = [x for x in xs if isinstance(x, (int, float))]
        return round(statistics.fmean(xs), 1) if xs else "–"

    lines = [f"# 分岐前の受け取りと分かれ目の時刻({root.name}、{a.layout}、基準 {a.ref})", "",
             "| 条件 | 版 | 回数 | 分かれ目 t_div | 記録が基準と違い始める(全体 / 分岐前) | 記録が全く同じ回 | 受け取った | うち分かれ目より前 | 受け取れず | うち分かれ目より後に X | (X − 分かれ目)の中央値 | 分岐前の記録が違った後に X |",
             "|---|---|---|---|---|---|---|---|---|---|---|---|"]
    by = defaultdict(list)
    for r in rows:
        by[(r["condition"], r["variant"])].append(r)
    for (c, v), rs in sorted(by.items(), key=lambda kv: (kv[0][1], kv[0][0])):
        same = "基準" if c == a.ref else f"{sum(1 for r in rs if r['t_diff_all'] == 'none')}/{len(rs)}"
        lines.append(
            f"| {c} | {v} | {len(rs)} | {m(r['t_div'] for r in rs)} | {m(r['t_diff_all'] for r in rs)} / "
            f"{m(r['t_diff_prex'] for r in rs)} | {same} | {m(r['n_got'] for r in rs)} | {m(r['got_before_div'] for r in rs)} | "
            f"{m(r['n_miss'] for r in rs)} | {m(r['miss_left_after_div'] for r in rs)} | {m(r['miss_lag_median'] for r in rs)} | "
            f"{m(r['miss_left_after_diff_prex'] for r in rs)} |")
    lines += ["",
              "読み方:",
              "- 「記録が全く同じ回」が多い(μθ が違うのに位置まで同じ) → 記録か集計の不具合。",
              "- 「うち分かれ目より前」≈「受け取った」かつ「うち分かれ目より後に X」≈ 0 → 仮説どおり(判断が分かれる前に決まっている)。",
              "- 「うち分かれ目より後に X」が大きい → 分かれた後に X を通る車の受け取りが全条件で同じことになり、不自然。",
              "- 「分岐前の記録が違った後に X」が大きいのに受け取りが同じ → 分岐前の車の並びは変わっているのに受け取りが変わらない。不具合を強く疑う。"]
    (out / "prex_timing.md").write_text("\n".join(lines) + "\n")
    print(f"出力: {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
