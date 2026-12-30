"""Aggregate ZSN2027 runs by condition (A13).

    python scenarios/zsn2027/tools/aggregate.py --out OUT \
        --group "none_R0.5=scenarios/zsn2027/results/main/none_R0.5/seed_*" \
        --group "dtn_R0.5=scenarios/zsn2027/results/main/dtn_R0.5/seed_*"

For each group (one condition, many seeds):
  cdf_travel_time.csv   所要時間（到着 − 実際の出発）の CDF。run ごとに「全運転者のうち所要時間 ≤ t の割合」を求め、
                        run 間で平均し、95% 信頼区間（t 分布）を付ける。未到着の運転者は分母に入る（CDF は 1 に届かない）。
  cdf_arrival_time.csv  比較用: 到着時刻（simulation 時刻）の CDF。DICOMO2026 の図11・図12 の横軸はこちらだった。
  metrics.csv           指標ごとの平均・標準偏差・95% 信頼区間。category で避難性能（evacuation）と
                        通信性能（communication）、行動（behavior）、検査（check）を分ける。
  conditions.json       group ごとの run 数・seed・config の違い（seed 以外の設定が group 内で揃っているかの確認）。
DICOMO2026 の集計（車両 ID ごとに 50 run を平均してから CDF）はしない。
"""

from __future__ import annotations

import argparse
import csv
import glob
import json
import math
import sys
from pathlib import Path

import numpy as np

GRID = np.arange(0.0, 3500.0 + 1e-9, 10.0)
# two-sided 95% t quantiles (df → t)
_T975 = {1: 12.706, 2: 4.303, 3: 3.182, 4: 2.776, 5: 2.571, 6: 2.447, 7: 2.365, 8: 2.306, 9: 2.262,
         10: 2.228, 11: 2.201, 12: 2.179, 13: 2.160, 14: 2.145, 15: 2.131, 16: 2.120, 17: 2.110,
         18: 2.101, 19: 2.093, 20: 2.086, 21: 2.080, 22: 2.074, 23: 2.069, 24: 2.064, 25: 2.060,
         26: 2.056, 27: 2.052, 28: 2.048, 29: 2.045, 30: 2.042, 40: 2.021, 50: 2.009, 60: 2.000,
         80: 1.990, 100: 1.984, 120: 1.980}


def t975(df: int) -> float:
    if df <= 0:
        return float("nan")
    if df in _T975:
        return _T975[df]
    keys = sorted(_T975)
    if df > keys[-1]:
        return 1.960
    lo = max(k for k in keys if k < df)
    hi = min(k for k in keys if k > df)
    return _T975[lo] + (_T975[hi] - _T975[lo]) * (df - lo) / (hi - lo)


def mean_ci(values) -> tuple:
    arr = np.asarray([v for v in values if v is not None and not (isinstance(v, float) and math.isnan(v))], float)
    n = len(arr)
    if n == 0:
        return 0, float("nan"), float("nan"), float("nan"), float("nan")
    mean = float(arr.mean())
    if n == 1:
        return 1, mean, float("nan"), float("nan"), float("nan")
    sd = float(arr.std(ddof=1))
    half = t975(n - 1) * sd / math.sqrt(n)
    return n, mean, sd, mean - half, mean + half


def _num(x):
    return None if x in ("", None) else float(x)


def run_vehicle_table(run_dir: Path) -> list[dict]:
    with (run_dir / "vehicles.csv").open(encoding="utf-8") as handle:
        return list(csv.DictReader(handle))


def cdf_on_grid(values, total: int) -> np.ndarray:
    vals = np.sort(np.asarray([v for v in values if v is not None], float))
    return np.searchsorted(vals, GRID, side="right") / float(total)


EVAC = "evacuation"
COMM = "communication"
BEHAV = "behavior"
CHECK = "check"


def run_metrics(run_dir: Path) -> dict:
    s = json.loads((run_dir / "summary.json").read_text(encoding="utf-8"))
    rows = run_vehicle_table(run_dir)
    travel = [_num(r["travel_time"]) for r in rows if _num(r["travel_time"]) is not None]
    arrivals = [_num(r["arrival_time"]) for r in rows if _num(r["arrival_time"]) is not None]
    n = len(rows)
    info = s.get("information_acquired", {})
    comm = s.get("communication", {})
    m = {
        (EVAC, "arrived_drivers"): s["arrived_drivers"],
        (EVAC, "unarrived_drivers"): s["unarrived_drivers"],
        (EVAC, "arrived_on_foot"): s["arrived_on_foot"],
        (EVAC, "travel_time_mean_s"): float(np.mean(travel)) if travel else None,
        (EVAC, "travel_time_median_s"): float(np.median(travel)) if travel else None,
        (EVAC, "travel_time_p90_s"): float(np.percentile(travel, 90)) if travel else None,
        (EVAC, "last_arrival_time_s"): max(arrivals) if arrivals else None,
        (EVAC, "congestion_duration_mean_s"): s.get("congestion_duration", {}).get("mean_s"),
        (BEHAV, "route_change_by_motivation"): s.get("route_change_by_motivation"),
        (BEHAV, "forced_uturn_shelter_full"): s.get("route_change_forced_shelter_full"),
        (BEHAV, "wrong_way"): s.get("wrong_way_driving_count"),
        (BEHAV, "wrong_way_dismount"): s.get("wrong_way_dismount_count", 0),   # 逆走車線の終端付近での降車（乗り捨てとは別）
        (BEHAV, "vehicle_abandonment"): s.get("vehicle_abandonment_count"),
        (BEHAV, "vehicle_abandonment_rate"): s.get("vehicle_abandonment_count", 0) / n if n else None,
        (COMM, "drivers_acquired_tsunami"): info.get("tsunami", 0),
        (COMM, "drivers_acquired_congestion"): info.get("congestion", 0),
        (COMM, "drivers_acquired_shelter_full"): info.get("shelter_full", 0),
        (COMM, "communication_rounds"): comm.get("rounds", 0),
        (COMM, "v2v_records_applied"): comm.get("applied_records", 0),
        (CHECK, "collisions"): s.get("collisions", {}).get("colliding_vehicles", 0),
        (CHECK, "teleports"): s.get("teleports", 0),
        (CHECK, "drivers_stopped_over_threshold"): s.get("stopped_vehicles", {}).get("drivers_over_threshold", 0),
    }
    return m


def _config_fingerprint(run_dir: Path) -> dict:
    rc = json.loads((run_dir / "run_config.json").read_text(encoding="utf-8"))
    return {"seed": rc["seed"], "config": rc["config"], "code": rc.get("code_tree_sha256"),
            "backend": rc.get("sumo_backend")}


def aggregate(groups: dict[str, list[Path]], out: Path) -> None:
    out.mkdir(parents=True, exist_ok=True)
    cdf_rows_travel, cdf_rows_arrival, metric_rows, conditions = [], [], [], {}
    for label, run_dirs in groups.items():
        if not run_dirs:
            raise SystemExit(f"group {label}: no run directories")
        prints = [_config_fingerprint(d) for d in run_dirs]
        base = prints[0]
        same_config = all(p["config"] == base["config"] for p in prints)
        same_code = all(p["code"] == base["code"] for p in prints)
        seeds = sorted(p["seed"] for p in prints)
        conditions[label] = {"runs": len(run_dirs), "seeds": seeds, "same_config_except_seed": same_config,
                             "same_code": same_code, "condition": base["config"]["condition"],
                             "backend": sorted({p["backend"] for p in prints})}
        travel_cdfs, arrival_cdfs = [], []
        per_run = []
        for d in run_dirs:
            rows = run_vehicle_table(d)
            total = len(rows)
            travel_cdfs.append(cdf_on_grid([_num(r["travel_time"]) for r in rows], total))
            arrival_cdfs.append(cdf_on_grid([_num(r["arrival_time"]) for r in rows], total))
            per_run.append(run_metrics(d))
        for name, cdfs, rows_out in (("travel_time", travel_cdfs, cdf_rows_travel),
                                     ("arrival_time", arrival_cdfs, cdf_rows_arrival)):
            arr = np.vstack(cdfs)
            for i, t in enumerate(GRID):
                n, mean, sd, lo, hi = mean_ci(arr[:, i])
                rows_out.append({"group": label, "t": t, "runs": n, "mean": mean, "ci_low": lo, "ci_high": hi})
        for key in per_run[0]:
            n, mean, sd, lo, hi = mean_ci([m[key] for m in per_run])
            metric_rows.append({"group": label, "category": key[0], "metric": key[1], "runs": n,
                                "mean": mean, "sd": sd, "ci_low": lo, "ci_high": hi})
    for name, rows in (("cdf_travel_time.csv", cdf_rows_travel), ("cdf_arrival_time.csv", cdf_rows_arrival),
                       ("metrics.csv", metric_rows)):
        with (out / name).open("w", newline="", encoding="utf-8") as handle:
            writer = csv.DictWriter(handle, fieldnames=list(rows[0].keys()))
            writer.writeheader()
            writer.writerows(rows)
    (out / "conditions.json").write_text(json.dumps(conditions, indent=2, ensure_ascii=False), encoding="utf-8")


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--out", required=True)
    parser.add_argument("--group", action="append", required=True, metavar="LABEL=GLOB")
    args = parser.parse_args(argv)
    groups = {}
    for item in args.group:
        label, pattern = item.split("=", 1)
        groups[label] = sorted(Path(p) for p in glob.glob(pattern) if (Path(p) / "summary.json").exists())
    aggregate(groups, Path(args.out))
    for label, dirs in groups.items():
        print(f"{label}: {len(dirs)} runs")
    return 0


if __name__ == "__main__":
    sys.exit(main())
