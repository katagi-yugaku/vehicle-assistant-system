#!/usr/bin/env python3
"""R1-3: individual vs system-level effect of information dissemination.

For each condition and seed, vehicles in the "group" run (default: v2v_dtn) are
classified from information.jsonl.gz and raw.json, and each vehicle's arrival
time is compared with the same logical vehicle (same seed) in other runs:
  delta_v2v  = arrival(group variant) - arrival(v2v_only)
  delta_base = arrival(group variant) - arrival(no communication)   [optional]

Groups (exclusive, in this priority):
  carrier      : held a table from an earlier round and, in some round, was in a
                 connected component where another vehicle received that table
                 (store-carry-forward delivery)
  relay        : not a carrier; received a table directly from the shelter in a
                 round where another vehicle in its component received it
  changed      : received a table, not carrier/relay, changed its route
  not_changed  : received a table, not carrier/relay, did not change its route
  no_info      : never held a table with >= 2 routes

Usage:
  python3 tools/analyze_r13.py runs/<E6h-v3> [--layout 1-1-2]
      [--base-run runs/<E6n-v3> --base-variant <variant name>]
      [--out results/<E6h-v3>/r13]
"""
import argparse
import csv
import gzip
import json
import math
import statistics
from collections import defaultdict
from pathlib import Path

GROUPS = ["carrier", "relay", "changed", "not_changed", "no_info"]


def load_raw(path):
    with open(path) as fh:
        return json.load(fh)


def id_map(vehicles):
    """sumo id -> logical id (U-turn regeneration gives new sumo ids)."""
    m = {}
    for lid, v in vehicles.items():
        m[lid] = lid
        for key in ("sumo_id", "arrival_sumo_id"):
            sid = v.get(key)
            if sid:
                m[sid] = lid
        for key in ("sumo_ids", "sumo_id_history"):
            for sid in v.get(key) or []:
                m[sid] = lid
    return m


def classify(run_dir):
    raw = load_raw(run_dir / "raw.json")
    vehicles = raw["vehicles"]
    imap = id_map(vehicles)
    carried = defaultdict(int)
    relayed = defaultdict(int)
    received = set()
    unmapped = set()
    prev = {}
    with gzip.open(run_dir / "information.jsonl.gz", "rt") as fh:
        for line in fh:
            rec = json.loads(line)
            post, direct, members = {}, {}, defaultdict(list)
            for row in rec["v"]:
                sid, info_t, n_routes, is_direct, comp = row[0], row[6], row[7], row[8], row[9]
                lid = imap.get(sid)
                if lid is None:
                    unmapped.add(sid)
                    lid = sid
                t = info_t if (info_t is not None and n_routes >= 2) else None
                post[lid] = t
                direct[lid] = bool(is_direct)
                if t is not None:
                    received.add(lid)
                if comp is not None:
                    members[comp].append(lid)
            for comp, mem in members.items():
                if len(mem) < 2:
                    continue
                times = [post[l] for l in mem if post[l] is not None]
                if not times:
                    continue
                delivered = max(times)
                receivers = [l for l in mem
                             if post[l] == delivered and not direct[l]
                             and (prev.get(l) is None or prev[l] < delivered)]
                if not receivers:
                    continue
                for l in mem:
                    if l in receivers:
                        continue
                    if direct[l] and post[l] == delivered:
                        relayed[l] += 1
                    elif prev.get(l) == delivered:
                        carried[l] += 1
            prev.update(post)
    changes = (raw.get("route_change_policy") or {}).get("changes_per_vehicle") or {}
    groups = {}
    for lid in vehicles:
        if carried[lid] > 0:
            g = "carrier"
        elif relayed[lid] > 0:
            g = "relay"
        elif lid in received:
            g = "changed" if changes.get(lid, 0) > 0 else "not_changed"
        else:
            g = "no_info"
        groups[lid] = g
    return raw, groups, carried, relayed, changes, unmapped


def pct(xs, q):
    xs = sorted(xs)
    if not xs:
        return float("nan")
    k = (len(xs) - 1) * q
    lo, hi = math.floor(k), math.ceil(k)
    return xs[lo] + (xs[hi] - xs[lo]) * (k - lo)


def seed_ci(per_seed_means):
    vals = [v for v in per_seed_means if not math.isnan(v)]
    if len(vals) < 2:
        return float("nan"), float("nan"), float("nan")
    m = statistics.mean(vals)
    h = 1.96 * statistics.stdev(vals) / math.sqrt(len(vals))
    return m, m - h, m + h


def find_variant_dir(cond_dir, name):
    if name:
        return cond_dir / name
    subs = [p for p in cond_dir.iterdir() if p.is_dir()]
    if len(subs) != 1:
        raise SystemExit(f"--base-variant を指定してください: {[p.name for p in subs]}")
    return subs[0]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("--layout", default="1-1-2")
    ap.add_argument("--group-variant", default="v2v_dtn")
    ap.add_argument("--compare-variant", default="v2v_only")
    ap.add_argument("--base-run")
    ap.add_argument("--base-variant")
    ap.add_argument("--conditions", help="comma separated, default: all")
    ap.add_argument("--out")
    a = ap.parse_args()

    run = Path(a.run)
    out = Path(a.out) if a.out else Path("results") / run.name / "r13"
    out.mkdir(parents=True, exist_ok=True)
    conds = sorted(p.name for p in (run / a.layout).iterdir() if p.is_dir())
    if a.conditions:
        want = set(a.conditions.split(","))
        conds = [c for c in conds if c in want]

    vrows = []
    summary = []
    warn_depart = 0
    for cond in conds:
        gdir = run / a.layout / cond / a.group_variant
        cdir = run / a.layout / cond / a.compare_variant
        bdir = None
        if a.base_run:
            bcond = Path(a.base_run) / a.layout / cond
            if bcond.is_dir():
                bdir = find_variant_dir(bcond, a.base_variant)
        per = {g: {"dv": [], "db": [], "arr": [], "seed_dv": [], "seed_db": []} for g in GROUPS}
        n_seeds = 0
        for sdir in sorted(gdir.glob("r[0-9]*")):
            if not (sdir / "information.jsonl.gz").exists() or not (cdir / sdir.name / "raw.json").exists():
                continue
            raw, groups, carried, relayed, changes, unmapped = classify(sdir)
            craw = load_raw(cdir / sdir.name / "raw.json")["vehicles"]
            braw = None
            if bdir is not None and (bdir / sdir.name / "raw.json").exists():
                braw = load_raw(bdir / sdir.name / "raw.json")["vehicles"]
            n_seeds += 1
            seed_vals = {g: ([], []) for g in GROUPS}
            for lid, v in raw["vehicles"].items():
                c = craw.get(lid)
                if c is None or v.get("arrival_time") is None or c.get("arrival_time") is None:
                    continue
                if v.get("depart_time") != c.get("depart_time"):
                    warn_depart += 1
                g = groups[lid]
                dv = v["arrival_time"] - c["arrival_time"]
                db = None
                if braw and lid in braw and braw[lid].get("arrival_time") is not None:
                    db = v["arrival_time"] - braw[lid]["arrival_time"]
                per[g]["dv"].append(dv)
                per[g]["arr"].append(v["arrival_time"])
                seed_vals[g][0].append(dv)
                if db is not None:
                    per[g]["db"].append(db)
                    seed_vals[g][1].append(db)
                vrows.append([cond, sdir.name, lid, g, carried[lid], relayed[lid],
                              changes.get(lid, 0), v.get("depart_time"), v["arrival_time"],
                              c["arrival_time"], dv,
                              braw[lid]["arrival_time"] if db is not None else "", "" if db is None else db])
            for g in GROUPS:
                dvs, dbs = seed_vals[g]
                per[g]["seed_dv"].append(statistics.mean(dvs) if dvs else float("nan"))
                per[g]["seed_db"].append(statistics.mean(dbs) if dbs else float("nan"))
            if unmapped:
                print(f"[warn] {cond}/{sdir.name}: 論理IDに結びつかない sumo id {len(unmapped)} 件 (例 {sorted(unmapped)[:3]})")
        for g in GROUPS:
            d = per[g]
            m, lo, hi = seed_ci(d["seed_dv"])
            bm, blo, bhi = seed_ci(d["seed_db"])
            summary.append([cond, g, n_seeds, len(d["dv"]),
                            round(len(d["dv"]) / n_seeds, 1) if n_seeds else 0,
                            round(statistics.mean(d["arr"]), 1) if d["arr"] else "",
                            round(m, 1), round(lo, 1), round(hi, 1),
                            round(statistics.median(d["dv"]), 1) if d["dv"] else "",
                            round(pct(d["dv"], 0.1), 1), round(pct(d["dv"], 0.9), 1),
                            round(bm, 1), round(blo, 1), round(bhi, 1),
                            round(statistics.median(d["db"]), 1) if d["db"] else ""])
        print(f"done {cond} ({n_seeds} seeds)")

    with open(out / "r13_vehicles.csv", "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["cond", "seed", "vehicle", "group", "carried_rounds", "relayed_rounds",
                    "route_changes", "depart", "arr_group", "arr_compare", "delta_compare",
                    "arr_base", "delta_base"])
        w.writerows(vrows)
    head = ["cond", "group", "seeds", "n_vehicles", "per_run",
            "mean_arrival", "d_cmp_mean", "d_cmp_lo", "d_cmp_hi", "d_cmp_median", "d_cmp_p10", "d_cmp_p90",
            "d_base_mean", "d_base_lo", "d_base_hi", "d_base_median"]
    with open(out / "r13_summary.csv", "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(head)
        w.writerows(summary)
    with open(out / "r13_summary.md", "w") as fh:
        fh.write(f"# R1-3 群別の到着時刻の差({a.group_variant} − {a.compare_variant}"
                 + (", − 通信なし" if a.base_run else "") + ")\n\n")
        fh.write("CI は seed ごとの群平均から求めた 95% CI。負 = group 側が早く着く。\n\n")
        fh.write("| " + " | ".join(head) + " |\n|" + "---|" * len(head) + "\n")
        for r in summary:
            fh.write("| " + " | ".join(str(x) for x in r) + " |\n")
    if warn_depart:
        print(f"[warn] 出発時刻が方式間で一致しない車: {warn_depart} 台(対応づけを要確認)")
    print(f"出力: {out}/r13_summary.md, r13_summary.csv, r13_vehicles.csv")


if __name__ == "__main__":
    main()
