#!/usr/bin/env python3
"""
分岐前(E0/E1/E20)で情報を受け取った車の確認。E6h-v3 で DTN の「X までに受け取れず」(192.9 台)と
「分岐前で表あり」(100.1 台)が 25 条件すべてで同じだった理由を、回ごとに調べる。

    python3 tools/check_prex_delivery.py runs/<実験ID> [--layout 1-1-2] [--out DIR]

回ごとに出すもの(analyze_information.py とほぼ同じ定義。対象は E0 に入った車ではなく分岐前の区間に現れた車):
  t_avail        避難所が最初に 2 経路分の表を出した時刻
  n_target       t_avail の後も分岐前にいた車(= 受け取る機会のあった車)
  n_got          X を過ぎる前に 2 経路分の表を受け取った車
  got_direct     そのうち、受け取ったラウンドで自分が避難所から直接受け取った車
  got_fresh      同じ成分に避難所から直接受け取った車がいた(そのラウンドの新しい表が届いた)車
  got_stored     それ以外(過去のラウンドの表を、運んできた車から受け取った = 蓄積運搬)
  first_change_t その回で最初に経路変更が成功した時刻(以降、方式・条件で車の動きが分かれる)
  got_before_change  first_change_t より前に受け取った車の数
  receivers_hash 受け取った車(論理 ID)の集合の指紋
条件をまたいだ比較(シード × 版ごと):
  25 条件で receivers_hash がすべて同じシードの数、t_avail・n_target がすべて同じシードの数
出力: prex_runs.csv、prex_by_seed.csv、prex.md
"""
from __future__ import annotations

import argparse
import csv
import gzip
import hashlib
import json
import statistics
from collections import defaultdict
from pathlib import Path

PRE_X = {"E0", "E1", "E20"}


def find_runs(root: Path, layout: str) -> list[dict]:
    tasks = root / "tasks.tsv"
    out = []
    if tasks.is_file():
        with open(tasks) as f:
            for r in csv.DictReader(f, delimiter="\t"):
                d = Path(r["run_dir"])
                if not d.is_dir():
                    d = root / r["layout"] / r["condition"] / r["variant"] / Path(r["run_dir"]).name
                if r["layout"] == layout and (d / "information.jsonl.gz").is_file():
                    out.append({"condition": r["condition"], "variant": r["variant"], "seed": r["seed"], "dir": d})
        return out
    return [{"condition": p.parent.parent.name, "variant": p.parent.name, "seed": p.name, "dir": p}
            for p in sorted(q.parent for q in (root / layout).rglob("information.jsonl.gz"))]


def logical_ids(raw: dict) -> dict:
    """sumo id → 論理 ID(U ターンで作り直した車も元の論理 ID にまとめる)。"""
    m = {}
    for lid, v in (raw.get("vehicles") or {}).items():
        m[lid] = lid
        for k in ("sumo_id", "arrival_sumo_id"):
            if v.get(k):
                m[v[k]] = lid
    for e in raw.get("route_change_events") or []:
        lid = e.get("logical_vehicle_id")
        for k in ("sumo_vehicle_id_before", "sumo_vehicle_id_after"):
            if lid and e.get(k):
                m[e[k]] = lid
    return m


def analyze(run_dir: Path) -> dict:
    raw = json.loads((run_dir / "raw.json").read_text())
    imap = logical_ids(raw)
    changes = [e.get("execution_time") or e.get("decision_time") for e in raw.get("route_change_events") or []
               if e.get("success")]
    first_change = min(changes) if changes else None

    t_avail = None
    first_prex, left_prex, got = {}, {}, {}
    last_prex = {}
    with gzip.open(run_dir / "information.jsonl.gz", "rt") as f:
        for line in f:
            rec = json.loads(line)
            t = rec["t"]
            rows = rec["v"]
            direct_comps = {r[9] for r in rows if r[8] and r[7] >= 2 and r[9] is not None}
            if t_avail is None and any(r[8] and r[7] >= 2 for r in rows):
                t_avail = t
            for sid, edge, lp, x, y, comm, info_t, n, direct, comp in rows:
                lid = imap.get(sid, sid)
                if edge in PRE_X:
                    first_prex.setdefault(lid, t)
                    last_prex[lid] = t
                    if comm and n >= 2 and lid not in got:
                        how = "direct" if direct else ("fresh" if comp is not None and comp in direct_comps else "stored")
                        got[lid] = (t, how, info_t)
                elif lid in last_prex and lid not in left_prex:
                    left_prex[lid] = t
    if t_avail is None:
        return {"t_avail": None}
    target = [lid for lid in first_prex
              if not (left_prex.get(lid) is not None and left_prex[lid] <= max(first_prex[lid], t_avail))]
    receivers = sorted(lid for lid in target
                       if lid in got and (left_prex.get(lid) is None or got[lid][0] <= left_prex[lid]))
    hows = defaultdict(int)
    for lid in receivers:
        hows[got[lid][1]] += 1
    got_t = [got[lid][0] for lid in receivers]
    ages = [got[lid][0] - got[lid][2] for lid in receivers if got[lid][2] is not None]
    return {
        "t_avail": t_avail,
        "n_target": len(target),
        "n_got": len(receivers),
        "got_direct": hows["direct"], "got_fresh": hows["fresh"], "got_stored": hows["stored"],
        "first_got_t": min(got_t) if got_t else None,
        "last_got_t": max(got_t) if got_t else None,
        "age_at_receipt_median": round(statistics.median(ages), 1) if ages else None,
        "first_change_t": first_change,
        "got_before_change": sum(1 for x in got_t if first_change is not None and x < first_change),
        "receivers_hash": hashlib.sha1(",".join(receivers).encode()).hexdigest()[:12],
    }


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("--layout", default="1-1-2")
    ap.add_argument("--out")
    a = ap.parse_args()
    root = Path(a.run)
    out = Path(a.out) if a.out else Path("results") / root.name / "prex"
    out.mkdir(parents=True, exist_ok=True)

    fields = ["t_avail", "n_target", "n_got", "got_direct", "got_fresh", "got_stored", "first_got_t", "last_got_t",
              "age_at_receipt_median", "first_change_t", "got_before_change", "receivers_hash"]
    rows = []
    for r in find_runs(root, a.layout):
        res = analyze(r["dir"])
        rows.append({"condition": r["condition"], "variant": r["variant"], "seed": r["seed"], **res})
    with open(out / "prex_runs.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=["condition", "variant", "seed"] + fields, extrasaction="ignore")
        w.writeheader()
        w.writerows(rows)

    # シード × 版:条件をまたいで同じか
    by_sv = defaultdict(list)
    for r in rows:
        by_sv[(r["variant"], r["seed"])].append(r)
    seed_rows = []
    for (v, s), rs in sorted(by_sv.items()):
        seed_rows.append({
            "variant": v, "seed": s, "conditions": len(rs),
            "distinct_receiver_sets": len({r.get("receivers_hash") for r in rs}),
            "distinct_t_avail": len({r.get("t_avail") for r in rs}),
            "distinct_n_target": len({r.get("n_target") for r in rs}),
            "n_got_min": min((r.get("n_got") or 0) for r in rs), "n_got_max": max((r.get("n_got") or 0) for r in rs),
        })
    with open(out / "prex_by_seed.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(seed_rows[0]) if seed_rows else ["variant"])
        w.writeheader()
        w.writerows(seed_rows)

    def m(xs):
        xs = [x for x in xs if x is not None]
        return round(statistics.fmean(xs), 1) if xs else ""

    lines = [f"# 分岐前で情報を受け取った車の確認({root.name}、{a.layout})", "",
             "## 条件 × 版(回の平均)", "",
             "| 条件 | 版 | 回数 | t_avail | 対象 | 受け取った | 直接 | 同じ成分で新しい表 | 蓄積運搬 | 受け取りの最初 / 最後 [s] | 受け取り時の表の古さ(中央値) | 最初の経路変更 [s] | 変更前に受け取った |",
             "|---|---|---|---|---|---|---|---|---|---|---|---|---|"]
    by_cv = defaultdict(list)
    for r in rows:
        by_cv[(r["condition"], r["variant"])].append(r)
    for (c, v), rs in sorted(by_cv.items()):
        lines.append(f"| {c} | {v} | {len(rs)} | {m(r.get('t_avail') for r in rs)} | {m(r.get('n_target') for r in rs)} | "
                     f"{m(r.get('n_got') for r in rs)} | {m(r.get('got_direct') for r in rs)} | {m(r.get('got_fresh') for r in rs)} | "
                     f"{m(r.get('got_stored') for r in rs)} | {m(r.get('first_got_t') for r in rs)} / {m(r.get('last_got_t') for r in rs)} | "
                     f"{m(r.get('age_at_receipt_median') for r in rs)} | {m(r.get('first_change_t') for r in rs)} | "
                     f"{m(r.get('got_before_change') for r in rs)} |")
    lines += ["", "## 条件をまたいだ一致(シード × 版)", "",
              "| 版 | シード数 | 受け取った車の集合が全条件で同じ | t_avail が全条件で同じ | 対象台数が全条件で同じ | 受け取り台数の条件間の幅(平均) |",
              "|---|---|---|---|---|---|"]
    for v in sorted({sr["variant"] for sr in seed_rows}):
        srs = [sr for sr in seed_rows if sr["variant"] == v]
        lines.append(f"| {v} | {len(srs)} | {sum(sr['distinct_receiver_sets'] == 1 for sr in srs)} | "
                     f"{sum(sr['distinct_t_avail'] == 1 for sr in srs)} | {sum(sr['distinct_n_target'] == 1 for sr in srs)} | "
                     f"{m(sr['n_got_max'] - sr['n_got_min'] for sr in srs)} |")
    lines += ["", "- 受け取った車の集合が全条件で同じなら、分岐前の受け取りは θ・P による判断が始まる前の(全条件で同じ)車の動きだけで決まっている。",
              "- 「変更前に受け取った」が受け取った台数とほぼ同じなら、その解釈を裏づける。"]
    (out / "prex.md").write_text("\n".join(lines) + "\n")
    print(f"出力: {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
