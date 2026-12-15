#!/usr/bin/env python3
"""Where and why drivers change routes, by communication method (2-route, E6h-v3).

Answers: "Does V2V only make more drivers U-turn than Vehicular DTN?" and, if not, why.

  cd ~/vehicle-assistant-system/scenarios/jip_rev
  python3 tools/analyze_uturn_diag.py runs/<実験ID> [-o results/<実験ID>/uturn_diag] [-j 3]
      [--layout 1-1-2] [--variants v2v_only,v2v_dtn]

Inputs (per run, found via runs/<ID>/tasks.tsv like analyze_decisions.py):
  raw.json            route_change_events (success, reason, change_type, from_edge_id)
  decisions.jsonl.gz  pre_x / pre_x_no_info / post_x / majority_draw / post_x_majority
Outputs (in -o):
  per_run.csv               counts per run
  summary_counts.csv        mean and 95% CI half-width per layout x condition x variant
  paired_diff.csv           DTN - V2V only with the same seed (U-turns, pre-X changes, informed-after-X)
  postx_gain.csv            own post-X decisions: gain = T_cur - T_alt vs theta
  fig_route_change_breakdown.png, fig_uturn_paired_diff.png,
  fig_first_informed_after_x.png, fig_postx_gain_minus_theta.png
"""
import argparse
import csv
import gzip
import json
import math
import re
import sys
from collections import Counter, defaultdict
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

PRE_X_EDGES = {"E0", "E1", "E20"}          # PRE_X_SKIP_EDGES with fix_origin_edge (1-1-2 runner)
VARIANT_LABEL = {"v2v_only": "V2V only", "v2v_dtn": "Vehicular DTN"}
COND_RE = re.compile(r"mu0*(\d+)_p0*(\d+)")
CATS = [  # (key, label, colour) — executed (successful) route changes
    ("pre_normalcy", "Before X (shared info)", "#4C78A8"),
    ("uturn_normalcy", "U-turn after X (shared info)", "#E45756"),
    ("uturn_majority", "U-turn after X (conformity)", "#F2A541"),
    ("fwd_post_normalcy", "Forward change after X (shared info)", "#72B7B2"),
    ("fwd_post_majority", "Forward change after X (conformity)", "#9D755D"),
    ("other", "Other", "#BAB0AC"),
]


def find_runs(root: Path) -> list[dict]:
    tasks = root / "tasks.tsv"
    if tasks.is_file():
        with open(tasks) as f:
            rows = list(csv.DictReader(f, delimiter="\t"))
        return [r for r in rows if (Path(r["run_dir"]) / "decisions.jsonl.gz").is_file()]
    return [{"layout": "", "condition": p.parent.parent.name, "variant": p.parent.name, "seed": p.name,
             "run_dir": str(p)} for p in sorted(q.parent for q in root.rglob("decisions.jsonl.gz"))]


def analyze_run(task: dict) -> dict:
    run_dir = Path(task["run_dir"])
    c = Counter()
    raw_path = run_dir / "raw.json"
    if raw_path.is_file():
        raw = json.loads(raw_path.read_text())
        for e in raw.get("route_change_events") or []:
            if not e.get("success"):
                c["failed"] += 1
                continue
            reason = e.get("reason")
            pre = e.get("from_edge_id") in PRE_X_EDGES
            uturn = e.get("change_type") == "uturn"
            if pre and not uturn:
                key = f"pre_{reason}"
            elif uturn and not pre:
                key = f"uturn_{reason}"
            elif not pre:
                key = f"fwd_post_{reason}"
            else:
                key = "other"
            if key not in {k for k, _, _ in CATS}:
                key = "other"
            c[key] += 1
            c["total"] += 1
    else:
        c["no_raw"] = 1

    had_pre_info, no_info_pre, post_decided = set(), set(), set()
    gains = []                       # (gain, theta, approved, first_informed_after_x, is_uturn_candidate)
    with gzip.open(run_dir / "decisions.jsonl.gz", "rt", encoding="utf-8") as f:
        for line in f:
            d = json.loads(line)
            k, v = d.get("kind"), d.get("veh")
            if k == "pre_x":
                had_pre_info.add(v)
            elif k == "pre_x_no_info":
                no_info_pre.add(v)
            elif k in ("post_x", "majority_draw", "post_x_majority"):
                post_decided.add(v)
                if k == "post_x" and d.get("candidates") and d.get("gain") is not None and d.get("theta") is not None:
                    cand = d["candidates"][0].get("type")
                    gains.append((float(d["gain"]), float(d["theta"]), bool(d.get("approved")),
                                  v not in had_pre_info, cand == "uturn"))
                if k == "majority_draw":
                    c["maj_draws"] += 1
                    c["maj_follow"] += int(bool(d.get("follow")))
    c["veh_info_before_x"] = len(had_pre_info)
    c["veh_no_info_before_x"] = len(no_info_pre - had_pre_info)
    c["veh_first_informed_after_x"] = len(post_decided - had_pre_info)
    c["uturn_total"] = c["uturn_normalcy"] + c["uturn_majority"]
    m = COND_RE.search(task["condition"])
    return {"layout": task.get("layout", ""), "condition": task["condition"], "variant": task["variant"],
            "seed": task["seed"], "mu": int(m.group(1)) if m else None,
            "p": int(m.group(2)) / 100 if m else None, "counts": dict(c), "gains": gains}


def mean_ci(xs):
    xs = [x for x in xs if x is not None]
    n = len(xs)
    if n == 0:
        return float("nan"), float("nan"), 0
    m = sum(xs) / n
    if n < 2:
        return m, float("nan"), n
    sd = math.sqrt(sum((x - m) ** 2 for x in xs) / (n - 1))
    return m, 1.96 * sd / math.sqrt(n), n


COLS = [k for k, _, _ in CATS] + ["uturn_total", "total", "failed", "maj_draws", "maj_follow",
                                  "veh_info_before_x", "veh_no_info_before_x", "veh_first_informed_after_x"]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run_dir")
    ap.add_argument("-o", "--out")
    ap.add_argument("-j", "--jobs", type=int, default=3)
    ap.add_argument("--layout", default="1-1-2")
    ap.add_argument("--variants", default="v2v_only,v2v_dtn")
    a = ap.parse_args()
    root = Path(a.run_dir)
    out = Path(a.out) if a.out else Path("results") / root.name / "uturn_diag"
    out.mkdir(parents=True, exist_ok=True)
    variants = a.variants.split(",")
    tasks = [t for t in find_runs(root)
             if t["variant"] in variants and (not t.get("layout") or t["layout"] == a.layout)]
    if not tasks:
        sys.exit("no runs found (check tasks.tsv, --layout and --variants)")
    print(f"{len(tasks)} runs")
    with ProcessPoolExecutor(a.jobs) as ex:
        res = list(ex.map(analyze_run, tasks, chunksize=8))
    if any(r["counts"].get("no_raw") for r in res):
        print("WARNING: some runs have no raw.json; executed counts are 0 there")

    with open(out / "per_run.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["layout", "condition", "variant", "seed", "mu", "p"] + COLS)
        for r in res:
            w.writerow([r["layout"], r["condition"], r["variant"], r["seed"], r["mu"], r["p"]]
                       + [r["counts"].get(k, 0) for k in COLS])

    groups = defaultdict(list)
    for r in res:
        groups[(r["condition"], r["variant"])].append(r)
    with open(out / "summary_counts.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["condition", "variant", "mu", "p", "n_runs"] + [f"{k}_{s}" for k in COLS for s in ("mean", "ci95")])
        for (cond, var), rs in sorted(groups.items()):
            row = [cond, var, rs[0]["mu"], rs[0]["p"], len(rs)]
            for k in COLS:
                m, ci, _ = mean_ci([r["counts"].get(k, 0) for r in rs])
                row += [round(m, 2), round(ci, 2)]
            w.writerow(row)

    by_seed = {(r["condition"], r["variant"], r["seed"]): r for r in res}
    conds = sorted({r["condition"] for r in res}, key=lambda c: (COND_RE.search(c) and
                                                                (int(COND_RE.search(c).group(1)), int(COND_RE.search(c).group(2)))) or (0, 0))
    diff_keys = ["uturn_total", "uturn_normalcy", "uturn_majority", "pre_normalcy", "veh_first_informed_after_x"]
    paired = {}
    with open(out / "paired_diff.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["condition", "n_pairs"] + [f"{k}_DTN_minus_V2V_{s}" for k in diff_keys for s in ("mean", "ci95")])
        for cond in conds:
            row, n = [], 0
            for k in diff_keys:
                d = [by_seed[(cond, "v2v_dtn", s)]["counts"].get(k, 0) - by_seed[(cond, "v2v_only", s)]["counts"].get(k, 0)
                     for (c2, v2, s) in by_seed if c2 == cond and v2 == "v2v_dtn" and (cond, "v2v_only", s) in by_seed]
                m, ci, n = mean_ci(d)
                paired[(cond, k)] = (m, ci)
                row += [round(m, 2), round(ci, 2)]
            w.writerow([cond, n] + row)

    with open(out / "postx_gain.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["condition", "variant", "n_decisions", "gain_median", "gain_q10", "gain_q90",
                    "share_gain_gt_0", "share_gain_gt_theta", "n_first_informed_after_x",
                    "share_gain_gt_theta_first_informed_after_x", "share_uturn_candidate"])
        for (cond, var), rs in sorted(groups.items()):
            g = [x for r in rs for x in r["gains"]]
            if not g:
                continue
            gs = sorted(x[0] for x in g)
            q = lambda t: gs[min(len(gs) - 1, int(t * len(gs)))]
            fa = [x for x in g if x[3]]
            w.writerow([cond, var, len(g), round(q(0.5), 1), round(q(0.1), 1), round(q(0.9), 1),
                        round(sum(x[0] > 0 for x in g) / len(g), 4), round(sum(x[0] > x[1] for x in g) / len(g), 4),
                        len(fa), round(sum(x[0] > x[1] for x in fa) / len(fa), 4) if fa else "",
                        round(sum(x[4] for x in g) / len(g), 4)])

    make_figs(res, groups, paired, conds, variants, out)
    print("done ->", out)


def make_figs(res, groups, paired, conds, variants, out):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"font.size": 8})
    mus = sorted({r["mu"] for r in res if r["mu"] is not None})
    ps = sorted({r["p"] for r in res if r["p"] is not None})
    cond_of = {(r["mu"], r["p"]): r["condition"] for r in res}

    # 1) breakdown of executed route changes
    fig, axes = plt.subplots(1, len(ps), figsize=(2.9 * len(ps), 3.4), sharey=True, squeeze=False)
    for ax, p in zip(axes[0], ps):
        for vi, var in enumerate(variants):
            xs = [i + (vi - 0.5) * 0.4 for i in range(len(mus))]
            bottom = [0.0] * len(mus)
            for key, lab, col in CATS:
                vals = []
                for mu in mus:
                    rs = groups.get((cond_of.get((mu, p)), var), [])
                    vals.append(sum(r["counts"].get(key, 0) for r in rs) / len(rs) if rs else 0.0)
                ax.bar(xs, vals, 0.38, bottom=bottom, color=col, edgecolor="white", linewidth=0.4,
                       hatch="///" if var == "v2v_dtn" else None,
                       label=lab if (p == ps[0] and vi == 0) else None)
                bottom = [b + v for b, v in zip(bottom, vals)]
        ax.set_xticks(range(len(mus)), [str(m) for m in mus])
        ax.set_title(f"$P_{{base\\,follow}}$ = {p:.2f}")
        ax.set_xlabel(r"$\mu_\theta$ [s]")
    axes[0][0].set_ylabel("Route changes per run (executed)")
    fig.legend(loc="upper center", ncol=3, frameon=False, fontsize=7)
    fig.text(0.995, 0.005, "Left bar: V2V only / right bar (hatched): Vehicular DTN", ha="right", fontsize=7)
    fig.tight_layout(rect=(0, 0.03, 1, 0.84))
    fig.savefig(out / "fig_route_change_breakdown.png", dpi=200)
    plt.close(fig)

    # 2) paired difference of U-turns (DTN - V2V only) with 95% CI
    fig, ax = plt.subplots(figsize=(4.6, 3.0))
    for p, mk in zip(ps, "osD^v"):
        ys = [paired.get((cond_of.get((mu, p)), "uturn_total"), (math.nan, math.nan)) for mu in mus]
        ax.errorbar([m + (ps.index(p) - len(ps) / 2) * 3 for m in mus], [y[0] for y in ys],
                    yerr=[0 if math.isnan(y[1]) else y[1] for y in ys], marker=mk, capsize=2, lw=1,
                    label=f"P = {p:.2f}")
    ax.axhline(0, color="k", lw=0.6)
    ax.set_xlabel(r"$\mu_\theta$ [s]")
    ax.set_ylabel("U-turns per run\n(DTN − V2V only, same seed)")
    ax.legend(frameon=False, fontsize=7, ncol=2)
    fig.tight_layout()
    fig.savefig(out / "fig_uturn_paired_diff.png", dpi=200)
    plt.close(fig)

    # 3) vehicles first informed after X
    fig, ax = plt.subplots(figsize=(4.2, 3.0))
    for var, col in zip(variants, ["#E45756", "#4C78A8"]):
        ys, es = [], []
        for mu in mus:
            m, ci, _ = mean_ci([r["counts"].get("veh_first_informed_after_x", 0)
                                for r in res if r["variant"] == var and r["mu"] == mu])
            ys.append(m)
            es.append(0 if math.isnan(ci) else ci)
        ax.errorbar(mus, ys, yerr=es, marker="o", color=col, capsize=2, lw=1.2, label=VARIANT_LABEL.get(var, var))
    ax.set_xlabel(r"$\mu_\theta$ [s] (pooled over $P_{base\,follow}$)")
    ax.set_ylabel("Vehicles first informed after X")
    ax.legend(frameon=False)
    fig.tight_layout()
    fig.savefig(out / "fig_first_informed_after_x.png", dpi=200)
    plt.close(fig)

    # 4) CDF of gain - theta for own post-X decisions
    fig, axes = plt.subplots(1, len(mus), figsize=(2.3 * len(mus), 2.7), sharey=True, squeeze=False)
    for ax, mu in zip(axes[0], mus):
        for var, col in zip(variants, ["#E45756", "#4C78A8"]):
            d = sorted(x[0] - x[1] for r in res if r["variant"] == var and r["mu"] == mu for x in r["gains"])
            if d:
                ax.plot(d, [(i + 1) / len(d) for i in range(len(d))], color=col, lw=1.2,
                        label=f"{VARIANT_LABEL.get(var, var)} (n={len(d)})")
        ax.axvline(0, color="k", lw=0.6, ls=":")
        ax.set_title(rf"$\mu_\theta$ = {mu} s")
        ax.set_xlabel(r"$T_{i,cur}-T_{i,alt}-\theta_i$ [s]")
        ax.legend(frameon=False, fontsize=6)
    axes[0][0].set_ylabel("CDF of post-X decisions")
    fig.tight_layout()
    fig.savefig(out / "fig_postx_gain_minus_theta.png", dpi=200)
    plt.close(fig)


if __name__ == "__main__":
    main()
