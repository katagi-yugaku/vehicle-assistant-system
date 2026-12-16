#!/usr/bin/env python3
"""What drivers compare at the post-X (U-turn) decision: T_cur vs the U-turn estimate.

  python3 tools/postx_breakdown.py runs/<ID> [--conditions mu100_p020,mu250_p020] [--seeds 10] [--layout 1-1-2]

For own (normalcy) post-X decisions (kind == post_x, with candidates) it prints, per
condition x variant and per edge where the decision was made, the medians of:
  remaining distance, speed used for T_cur (and its source), T_cur,
  U-turn estimate (best candidate time), gain = T_cur - estimate, theta,
  and the table values for each route held by the driver.
Output: markdown to stdout and postx_breakdown.csv next to the run dir's results.
"""
import argparse
import csv
import gzip
import json
import statistics
from collections import Counter, defaultdict
from pathlib import Path


def med(xs):
    xs = [x for x in xs if isinstance(x, (int, float))]
    return round(statistics.median(xs), 1) if xs else None


def find_runs(root: Path):
    with open(root / "tasks.tsv") as f:
        return list(csv.DictReader(f, delimiter="\t"))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run_dir")
    ap.add_argument("--conditions", default="mu100_p020,mu250_p020")
    ap.add_argument("--seeds", type=int, default=10, help="use the first N seeds per condition x variant")
    ap.add_argument("--layout", default="1-1-2")
    ap.add_argument("-o", "--out")
    a = ap.parse_args()
    root = Path(a.run_dir)
    conds = a.conditions.split(",")
    tasks = [t for t in find_runs(root)
             if t["condition"] in conds and (not t.get("layout") or t["layout"] == a.layout)]
    picked = defaultdict(list)
    for t in sorted(tasks, key=lambda t: int(''.join(c for c in t["seed"] if c.isdigit()) or 0)):
        k = (t["condition"], t["variant"])
        if len(picked[k]) < a.seeds:
            picked[k].append(t)

    rows = defaultdict(lambda: defaultdict(list))   # (cond, var, edge) -> field -> values
    vsrc = defaultdict(Counter)
    for (cond, var), ts in picked.items():
        for t in ts:
            p = Path(t["run_dir"]) / "decisions.jsonl.gz"
            if not p.is_file():
                continue
            with gzip.open(p, "rt", encoding="utf-8") as f:
                for line in f:
                    d = json.loads(line)
                    if d.get("kind") != "post_x" or not d.get("candidates"):
                        continue
                    for edge in (d.get("edge"), "ALL"):
                        r = rows[(cond, var, edge)]
                        r["remaining"].append(d.get("remaining_distance"))
                        r["v_used"].append(d.get("v_used"))
                        r["v_edge"].append(d.get("v_edge"))
                        r["t_cur"].append(d.get("t_cur"))
                        r["t_alt"].append(d["candidates"][0].get("time"))
                        r["gain"].append(d.get("gain"))
                        r["theta"].append(d.get("theta"))
                        r["t"].append(d.get("time"))
                        for route, v in (d.get("info") or {}).items():
                            r["table_" + ("A" if route.endswith("E16") else "B")].append(v)
                    vsrc[(cond, var)][d.get("v_source")] += 1

    fields = ["remaining", "v_used", "v_edge", "t_cur", "t_alt", "gain", "theta", "table_A", "table_B", "t"]
    out = Path(a.out) if a.out else Path("results") / root.name / "postx_breakdown.csv"
    out.parent.mkdir(parents=True, exist_ok=True)
    with open(out, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["condition", "variant", "edge", "n"] + [f"{x}_median" for x in fields])
        for (cond, var, edge), r in sorted(rows.items()):
            w.writerow([cond, var, edge, len(r["t_cur"])] + [med(r[x]) for x in fields])

    print(f"# post-X decisions: T_cur vs U-turn estimate ({root.name}, first {a.seeds} seeds)\n")
    print("| condition | variant | edge | n | remaining m | v_used m/s | v_edge m/s | T_cur s | U-turn est. s | gain s | theta s | table A s | table B s | time s |")
    print("|---|---|---|---|---|---|---|---|---|---|---|---|---|---|")
    for (cond, var, edge), r in sorted(rows.items(), key=lambda kv: (kv[0][0], kv[0][1], kv[0][2] != "ALL", -len(kv[1]["t_cur"]))):
        if edge != "ALL" and len(r["t_cur"]) < 50:
            continue
        print(f"| {cond} | {var} | {edge} | {len(r['t_cur'])} | " + " | ".join(str(med(r[x])) for x in fields) + " |")
    print("\nspeed source for T_cur:")
    for k, c in sorted(vsrc.items()):
        tot = sum(c.values())
        print(f"- {k[0]} {k[1]}: " + ", ".join(f"{s} {n / tot:.0%}" for s, n in c.most_common()))
    print(f"\ncsv -> {out}")


if __name__ == "__main__":
    main()
