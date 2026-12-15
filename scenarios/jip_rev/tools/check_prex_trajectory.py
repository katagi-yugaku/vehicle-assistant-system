#!/usr/bin/env python3
"""
同じシードの 2 回(例:DTN の μθ=50 と 250)で、分岐前の車の動きと受け取りを車ごとに比べる。

    python3 tools/check_prex_trajectory.py <回のディレクトリ A> <回のディレクトリ B> [--out DIR]

位置は information.jsonl.gz(10 s ごと)の edge と lane_pos(0.1 m で丸め)で比べる。
車ごとに出すもの(A の対象車 = A で情報が出た後も分岐前にいた車):
  left_A / left_B    分岐前を出た時刻(X を通った時刻)
  got_A / got_B      X までに受け取った時刻(なければ空)
  t_pos_div          A と B で位置が最初に違った時刻
  t_comp_div         A と B で同じ連結成分にいる車(論理 ID の集合)が最初に違った時刻
出力: prex_traj_vehicles.csv、prex_traj.md
"""
from __future__ import annotations

import argparse
import csv
import gzip
import json
import sys
from collections import defaultdict
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from check_prex_delivery import PRE_X, logical_ids  # noqa: E402


def load(run_dir: Path) -> dict:
    raw = json.loads((run_dir / "raw.json").read_text())
    imap = logical_ids(raw)
    changes = [e.get("execution_time") or e.get("decision_time") for e in raw.get("route_change_events") or []
               if e.get("success")]
    pos, comp_members = defaultdict(dict), defaultdict(dict)
    first_prex, last_prex, left, got = {}, {}, {}, {}
    t_avail = None
    with gzip.open(run_dir / "information.jsonl.gz", "rt") as f:
        for line in f:
            rec = json.loads(line)
            t = rec["t"]
            rows = rec["v"]
            if t_avail is None and any(r[8] and r[7] >= 2 for r in rows):
                t_avail = t
            members = defaultdict(set)
            for r in rows:
                if r[9] is not None:
                    members[r[9]].add(imap.get(r[0], r[0]))
            for sid, edge, lp, x, y, comm, info_t, n, direct, comp in rows:
                lid = imap.get(sid, sid)
                pos[lid][t] = (edge, round(lp, 1))
                comp_members[lid][t] = frozenset(members[comp]) if comp is not None else frozenset()
                if edge in PRE_X:
                    first_prex.setdefault(lid, t)
                    last_prex[lid] = t
                    if comm and n >= 2 and lid not in got:
                        got[lid] = t
                elif lid in last_prex and lid not in left:
                    left[lid] = t
    target = []
    if t_avail is not None:
        target = [lid for lid in first_prex
                  if not (left.get(lid) is not None and left[lid] <= max(first_prex[lid], t_avail))]
    recv = {lid: got[lid] for lid in target if lid in got and (left.get(lid) is None or got[lid] <= left[lid])}
    return {"first_change": min(changes) if changes else None, "t_avail": t_avail, "pos": pos,
            "comp": comp_members, "left": left, "got": recv, "target": target}


def first_diff(a: dict, b: dict):
    for t in sorted(set(a) | set(b)):
        if a.get(t) != b.get(t):
            return t
    return None


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("run_a")
    ap.add_argument("run_b")
    ap.add_argument("--out", default="results/prex_traj")
    a = ap.parse_args()
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    A, B = load(Path(a.run_a)), load(Path(a.run_b))

    rows = []
    for lid in sorted(A["target"]):
        rows.append({
            "vehicle": lid,
            "left_A": A["left"].get(lid), "left_B": B["left"].get(lid),
            "got_A": A["got"].get(lid, ""), "got_B": B["got"].get(lid, ""),
            "t_pos_div": first_diff(A["pos"].get(lid, {}), B["pos"].get(lid, {})),
            "t_comp_div": first_diff(A["comp"].get(lid, {}), B["comp"].get(lid, {})),
        })
    with open(out / "prex_traj_vehicles.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]) if rows else ["vehicle"])
        w.writeheader()
        w.writerows(rows)

    def before_left(r, key):
        return r[key] is not None and r["left_A"] is not None and r[key] < r["left_A"]

    recv = [r for r in rows if r["got_A"] != ""]
    miss = [r for r in rows if r["got_A"] == ""]
    same_recv = sum(1 for r in rows if (r["got_A"] == "") == (r["got_B"] == ""))
    lines = [f"# 分岐前の車の動きと受け取りの比較", "",
             f"- A: {a.run_a}", f"- B: {a.run_b}", "",
             f"| 項目 | A | B |", "|---|---|---|",
             f"| 最初の経路変更 [s] | {A['first_change']} | {B['first_change']} |",
             f"| 表が出た時刻 t_avail [s] | {A['t_avail']} | {B['t_avail']} |",
             f"| 対象 / 受け取った | {len(A['target'])} / {len(A['got'])} | {len(B['target'])} / {len(B['got'])} |", "",
             f"- 受け取った・受け取れないが A と B で一致した車: {same_recv}/{len(rows)}",
             f"- 受け取れなかった車 {len(miss)} 台のうち、X を通る前に位置が A と B で違った: "
             f"{sum(before_left(r, 't_pos_div') for r in miss)} 台、同じ成分の車が違った: {sum(before_left(r, 't_comp_div') for r in miss)} 台",
             f"- 受け取った車 {len(recv)} 台のうち、受け取る前に位置が違った: "
             f"{sum(1 for r in recv if r['t_pos_div'] is not None and r['t_pos_div'] < r['got_A'])} 台", "",
             "読み方:受け取れなかった車の多くで X の前に位置や成分が違っているのに、受け取り(集合)が A と B で完全に一致し、"
             "しかも 25 条件すべてで一致している → 動きと受け取りがつながっていない。記録か集計を調べる。"]
    (out / "prex_traj.md").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
