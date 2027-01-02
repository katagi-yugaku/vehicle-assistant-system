"""Aggregate ZSN2027 runs by condition (A13).

    python scenarios/zsn2027/tools/aggregate.py --out OUT \
        --group "none_R0.5=scenarios/zsn2027/results/main/none_R0.5/seed_*" \
        --group "dtn_R0.5=scenarios/zsn2027/results/main/dtn_R0.5/seed_*"

For each group (one condition, many seeds):
  cdf_travel_time.csv   所要時間（到着 − 実際の出発）の CDF。run ごとに「全運転者のうち所要時間 ≤ t の割合」を求め、
                        run 間で平均し、95% 信頼区間（t 分布）を付ける。未到着の運転者は分母に入る（CDF は 1 に届かない）。
  cdf_arrival_time.csv  比較用: 到着時刻（simulation 時刻）の CDF。DICOMO2026 の図11・図12 の横軸はこちらだった。
  cdf_travel_time_from_schedule.csv   出発予定からの所要時間（v5 の主な指標。道路に入れず待つ時間を含む）の CDF
  information_over_time.csv            時刻ごとの最大伝搬距離・受信割合の平均と 95% 信頼区間
  route_change_rejected_by_edge.csv    決意による経路変更が棄却された回数と人数（道路別、1 run の平均）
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

GRID_STEP = 10.0
GRID = np.arange(0.0, 3500.0 + 1e-9, GRID_STEP)   # 終了時刻がこれより長い run では time_grid で延ばす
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


def cdf_on_grid(values, total: int, grid=None) -> np.ndarray:
    vals = np.sort(np.asarray([v for v in values if v is not None], float))
    return np.searchsorted(vals, GRID if grid is None else grid, side="right") / float(total)


def time_grid(end_time: float) -> np.ndarray:
    """CDF の時刻: 0 〜 終了時刻。終了時刻の違う条件を一緒に集計するときは、いちばん長いもの。"""
    return np.arange(0.0, max(float(end_time), float(GRID[-1])) + 0.5 * GRID_STEP, GRID_STEP)


def v5_metrics(s: dict, run_dir: Path) -> dict:
    """SPEC v5 4 節の最後: 出発予定からの所要時間と、グループ別・システムの有無別・車でないと避難できない人別。"""
    v = s.get("v5")
    if v is None:
        return {}
    m = {}
    for split, groups in (("", {"all": v["all"]}), ("group:", v["by_group"]), ("system:", v["by_system"]),
                          ("car_dependent:", v["by_car_dependent"])):
        for name, g in groups.items():
            tag = "" if split == "" else f"[{split}{name}]"
            m[(EVAC, f"travel_time_from_schedule_mean_s{tag}")] = g["travel_time_from_schedule_mean_s"]
            m[(BEHAV, f"actions_per_driver{tag}")] = g["actions_per_driver"]
            if split:
                m[(EVAC, f"drivers{tag}")] = g["drivers"]
                m[(EVAC, f"travel_time_mean_s{tag}")] = g["travel_time_mean_s"]
                m[(EVAC, f"unarrived_drivers{tag}")] = g["unarrived"]
                for key in ("route_changes_motivated", "wrong_way", "abandoned"):
                    m[(BEHAV, f"{key}{tag}")] = g[key]
    for key in ("mean_s", "max_s", "over_60s"):
        m[(EVAC, f"insertion_wait_{key}")] = v["insertion_wait"][key]
    if "congestion_reentry" in v:
        for key in ("encountered_drivers", "drivers", "count", "outside_mean_s", "outside_max_s"):
            m[(BEHAV, f"congestion_reentry_{key}")] = v["congestion_reentry"][key]
    for k, n in v["route_changes_per_driver"].items():
        m[(BEHAV, f"drivers_with_{k}_motivated_changes")] = n
    for k in ("table", "nearest"):
        m[(BEHAV, f"route_changes_by_{k}")] = v["route_changes_by_selection"].get(k, 0)
    for k in ("with_system", "without_system"):
        m[(BEHAV, f"route_changes_{k}")] = v["route_changes_by_system"].get(k, 0)
    m[(BEHAV, "rc_rejected_count")] = v["rc_rejected_total"]["count"]
    m[(BEHAV, "rc_rejected_drivers")] = v["rc_rejected_total"]["drivers"]
    def total(prefix, field):
        return sum(x[field] for k, x in v["uturn_blocked"].items() if k.startswith(prefix))
    for name, prefix in (("motivation", "motivation/"), ("forced", "shelter_full")):
        m[(BEHAV, f"uturn_blocked_{name}_count")] = total(prefix, "count")
    m[(BEHAV, "uturn_wait_total_s")] = v["uturn_wait"]["total_s"]
    for how, x in v["left_car_at_full_shelter"].items():
        m[(BEHAV, f"left_car_{how}_drivers")] = x["drivers"]
    m[(BEHAV, "wrong_way_start_blocked_by_oncoming")] = v["wrong_way_start_blocked_by_oncoming"]["count"]
    m[(BEHAV, "head_on_encounters")] = v["head_on_encounters"]
    if "shoulder" in v:                                    # SPEC v5 6.8 節
        x = v["shoulder"]
        m[(BEHAV, "shoulder_cars")] = x["cars"]
        m[(BEHAV, "shoulder_passes")] = x["passes"]
        m[(BEHAV, "shoulder_pass_blocked_count")] = sum(b["count"] for b in x["blocked"].values())
        m[(BEHAV, "shoulder_pass_wait_total_s")] = x["wait"]["total_s"]
    return m


def _complete(per_run: list[dict]) -> list[dict]:
    """run によって出ない項目（道路別の棄却など）は 0 として数える。"""
    keys = dict.fromkeys(k for m in per_run for k in m)
    return [{k: m.get(k, 0) for k in keys} for m in per_run]


def rejected_by_edge(run_dirs: list[Path]) -> dict:
    """決意による経路変更の棄却: 道路別の 1 run あたりの回数と人数（平均）。"""
    runs = [json.loads((d / "summary.json").read_text(encoding="utf-8")).get("v5", {}).get("rc_rejected_by_edge", {})
            for d in run_dirs]
    return {edge: {k: mean_ci([r.get(edge, {}).get(k, 0) for r in runs]) for k in ("count", "drivers")}
            for edge in sorted({e for r in runs for e in r})}


def information_over_time(run_dirs: list[Path], step: float = 10.0) -> list[dict]:
    """information_timeseries.csv の集計: 時刻ごとの最大伝搬距離と受信割合の、run 間の平均と 95% CI。
    車両が残っていない時刻は割合が決まらないので、その run を平均から除く（runs 列に残る run 数を出す）。"""
    by_time: dict = {}
    for d in run_dirs:
        for row in csv.DictReader((d / "information_timeseries.csv").open(encoding="utf-8")):
            by_time.setdefault(float(row["time"]), []).append(row)
    out = []
    for t in sorted(by_time):
        rows = [r for r in by_time[t] if int(r["vehicles_in_network"]) > 0]
        if not rows:
            continue
        for column in rows[0]:
            if column.endswith("_fraction"):
                name, kind = column[:-len("_fraction")], "holder_fraction"
            elif column.endswith("_max_distance_m"):
                name, kind = column[:-len("_max_distance_m")], "max_distance_m"
            else:
                continue
            n, mean, _, lo, hi = mean_ci([float(r[column]) for r in rows])
            out.append({"time": t, "information": name, "metric": kind, "runs": n, "mean": mean, "ci_low": lo, "ci_high": hi})
    return out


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
        **v5_metrics(s, run_dir),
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
    cdf_rows_schedule, info_rows, edge_rows = [], [], []
    grid = time_grid(max(_config_fingerprint(d)["config"]["simulation"]["end_time"] for ds in groups.values() for d in ds))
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
        travel_cdfs, arrival_cdfs, schedule_cdfs = [], [], []
        per_run = []
        for d in run_dirs:
            rows = run_vehicle_table(d)
            total = len(rows)
            travel_cdfs.append(cdf_on_grid([_num(r["travel_time"]) for r in rows], total, grid))
            arrival_cdfs.append(cdf_on_grid([_num(r["arrival_time"]) for r in rows], total, grid))
            schedule_cdfs.append(cdf_on_grid([None if _num(r["arrival_time"]) is None else
                                              _num(r["arrival_time"]) - _num(r["scheduled_depart"]) for r in rows], total, grid))
            per_run.append(run_metrics(d))
        for name, cdfs, rows_out in (("travel_time", travel_cdfs, cdf_rows_travel),
                                     ("arrival_time", arrival_cdfs, cdf_rows_arrival),
                                     ("travel_time_from_schedule", schedule_cdfs, cdf_rows_schedule)):
            arr = np.vstack(cdfs)
            for i, t in enumerate(grid):
                n, mean, sd, lo, hi = mean_ci(arr[:, i])
                rows_out.append({"group": label, "t": t, "runs": n, "mean": mean, "ci_low": lo, "ci_high": hi})
        info_rows += [{"group": label, **r} for r in information_over_time(run_dirs)]
        edge_rows += [{"group": label, "edge": edge, "rejected_count_mean": x["count"][1], "rejected_drivers_mean": x["drivers"][1]}
                      for edge, x in rejected_by_edge(run_dirs).items()]
        per_run = _complete(per_run)
        for key in per_run[0]:
            n, mean, sd, lo, hi = mean_ci([m[key] for m in per_run])
            metric_rows.append({"group": label, "category": key[0], "metric": key[1], "runs": n,
                                "mean": mean, "sd": sd, "ci_low": lo, "ci_high": hi})
    for name, rows in (("cdf_travel_time.csv", cdf_rows_travel), ("cdf_arrival_time.csv", cdf_rows_arrival),
                       ("cdf_travel_time_from_schedule.csv", cdf_rows_schedule),
                       ("information_over_time.csv", info_rows), ("route_change_rejected_by_edge.csv", edge_rows),
                       ("metrics.csv", metric_rows)):
        if not rows:
            continue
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
