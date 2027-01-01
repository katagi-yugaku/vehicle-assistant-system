"""Phase 4 verification of ZSN2027 runs (依頼の「検証」の項目).

    python scenarios/zsn2027/tools/verify_runs.py --out OUT/verification.md RUN_DIR [RUN_DIR ...]

Checks per run (PASS / FAIL / INFO):
  1. 生成した台数（config の demand.num_vehicles）= 車で到着 + 徒歩で到着 + 未到着（運転者が消えない）。vehicles.csv とも突き合わせる
  2. 通信なしの run: 通信 0 件、通信でしか得られない情報（混雑・満杯）の取得 0 件、
     津波情報は自分で見た運転者だけ（D14 で、見た情報は通信なしでも取得する）
  3. 避難地の収容率は車両の到着数だけで決まる（徒歩は別に数える）
  4. 情報の種類ごとの取得台数と時刻（0% や、全員が同時に取得していないか）
  5. 抽選された θ・w・U・D の平均と標準偏差が config（切断する属性は切断正規分布の理論値）と合う（全 run をまとめて検定）
  5b. システムなしの運転者が、通信で情報を受け取らず、渡さない（SPEC v5 4 節の確認 5）
  6. 走行中の車両の最大速度と車長が表2どおり（9.0 m/s、4.47 m）
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import sys
from collections import defaultdict
from pathlib import Path
from statistics import NormalDist

_N = NormalDist()
ATTRS = {"theta_rc": "theta_rc", "theta_va": "theta_va", "theta_ww": "theta_ww",
         "w_tsu": "w_tsu", "w_jam": "w_jam", "w_full": "w_full", "U": "U", "D": "D"}


def truncated_moments(mean: float, sd: float, lower: float | None) -> tuple[float, float]:
    if lower is None or sd <= 0:
        return mean, sd
    a = (lower - mean) / sd
    z = 1.0 - _N.cdf(a)
    lam = _N.pdf(a) / z
    m = mean + sd * lam
    var = sd * sd * (1.0 + a * lam - lam * lam)
    return m, math.sqrt(max(var, 0.0))


def _read_csv(path: Path) -> list[dict]:
    with path.open(encoding="utf-8") as handle:
        return list(csv.DictReader(handle))


def verify(run_dirs: list[Path]) -> list[tuple[str, str, str]]:
    results = []
    attr_samples = defaultdict(list)
    seeds_sampled = set()   # 同じ seed の運転者の属性は条件によらず同じ（共通乱数）なので 1 回だけ数える
    config = None
    for d in run_dirs:
        s = json.loads((d / "summary.json").read_text(encoding="utf-8"))
        rc = json.loads((d / "run_config.json").read_text(encoding="utf-8"))
        config = config or rc["config"]
        label = f"{d.name} ({s['communication_mode']}, seed {rc['seed']})"
        veh = _read_csv(d / "vehicles.csv")

        # 1
        total = s["arrived_by_vehicle"] + s["arrived_on_foot"] + s["unarrived_drivers"]
        modes = {m: sum(1 for r in veh if r["arrival_mode"] == m) for m in ("vehicle", "foot", "none")}
        ok = (total == s["generated_drivers"] == rc["config"]["demand"]["num_vehicles"] == len(veh)
              and modes["vehicle"] == s["arrived_by_vehicle"] and modes["foot"] == s["arrived_on_foot"]
              and modes["none"] == s["unarrived_drivers"])
        results.append(("1 運転者の保存", "PASS" if ok else "FAIL",
                        f"{label}: 生成 {s['generated_drivers']} = 車 {s['arrived_by_vehicle']} + 徒歩 {s['arrived_on_foot']} "
                        f"+ 未到着 {s['unarrived_drivers']}（vehicles.csv: {modes}）"))

        # 2
        info = s.get("information_acquired", {})
        if s["communication_mode"] == "none":
            receipts = _read_csv(d / "information_receipts.csv")
            tsu = [r for r in receipts if r["kind"] == "tsunami_precursor"]
            self_only = all(r["origin_type"] == "vehicle_sensor" and r["relay_hops"] == "0" for r in tsu)
            ok = (s.get("communication", {}) == {} and info.get("congestion", 0) == 0 and info.get("shelter_full", 0) == 0
                  and s.get("comm_enabled_initial") == 0 and self_only
                  and not any(r["kind"] != "tsunami_precursor" for r in receipts))
            results.append(("2 通信なし", "PASS" if ok else "FAIL",
                            f"{label}: 通信 {s.get('communication', {})}、通信可の車両 {s.get('comm_enabled_initial')}、"
                            f"取得（津波/混雑/満杯）{info.get('tsunami', 0)}/{info.get('congestion', 0)}/{info.get('shelter_full', 0)}、"
                            f"津波は全員が自分で視認: {self_only}"))

        # 5b: システムなしの運転者（浸透率 < 1）は、自分で見た津波の情報だけを持ち、ほかの人の情報源にもならない
        receipts = _read_csv(d / "information_receipts.csv")
        if receipts and "origin_id" in receipts[0]:
            off = {r["driver_id"] for r in veh if r["comm_enabled"] == "False"}
            driver_of = lambda sumo_id: sumo_id.split("_")[3] if sumo_id.count("_") >= 3 else sumo_id   # noqa: E731
            own = lambda r: r["origin_type"] == "vehicle_sensor" and driver_of(r["origin_id"]) == r["driver_id"]   # noqa: E731
            got = [r for r in receipts if r["driver_id"] in off and not own(r)]
            gave = [r for r in receipts if r["origin_type"] == "vehicle_sensor" and not own(r) and driver_of(r["origin_id"]) in off]
            results.append(("5b システムなしは通信しない", "FAIL" if got or gave else "PASS",
                            f"{label}: システムなし {len(off)} 人、受け取った {len(got)} 件、渡した {len(gave)} 件"))

        # 3
        cap = {sid: sh["capacity"] for sid, sh in rc["config"]["shelters"].items()}
        ok = True
        details = []
        for sid, vehicles in s["shelter_arrivals_vehicle"].items():
            expected = min(vehicles / cap[sid], 1.0)
            rate = s["shelter_congestion_rate_end"][sid]
            ok &= abs(rate - expected) < 1e-9 and vehicles <= cap[sid]
            details.append(f"{sid}: 車 {vehicles}/{cap[sid]}、徒歩 {s['shelter_arrivals_foot'][sid]}、収容率 {rate:.3f}")
        results.append(("3 収容率は車両だけ", "PASS" if ok else "FAIL", f"{label}: " + "、".join(details)))

        # 4
        parts = []
        flag = "INFO"
        for name, col in (("津波", "tsunami_info_time"), ("混雑", "congestion_info_time"), ("満杯", "shelter_full_info_time")):
            times = sorted(float(r[col]) for r in veh if r[col])
            if not times:
                parts.append(f"{name} 0 人")
                continue
            median = times[len(times) // 2]
            parts.append(f"{name} {len(times)} 人（{times[0]:.0f}〜{times[-1]:.0f} s、中央 {median:.0f} s）")
            if len(times) == len(veh) and times[0] == times[-1]:
                flag = "FAIL"
        results.append(("4 情報の取得", flag, f"{label}: " + "、".join(parts)))

        # 5 (collect)
        key = (rc["seed"], rc["config"]["condition"]["active_rate"])
        rows_agents = [] if key in seeds_sampled else _read_csv(d / "agents.csv")
        seeds_sampled.add(key)
        for r in rows_agents:
            for attr in ATTRS:
                attr_samples[(r["driver_type"], attr)].append(float(r[attr]))

        # 6
        types = s.get("observed_vehicle_types", [])
        ok = bool(types) and all(t["max_speed"] == 9.0 and t["length"] == 4.47 and t["type_id"] == "zsn_car" for t in types)
        results.append(("6 vType", "PASS" if ok else "FAIL",
                        f"{label}: " + "、".join(f"{t['type_id']} {t['max_speed']} m/s・{t['length']} m × {t['vehicles']} 台" for t in types)))

    # 5 (test, all runs pooled)
    trunc = config["attributes_truncation"]
    for (dtype, attr), values in sorted(attr_samples.items()):
        spec = config["attributes"][dtype][attr]
        lower = trunc["lower"] if attr in trunc["applies_to"] else None
        exp_mean, exp_sd = truncated_moments(float(spec["mean"]), float(spec["sd"]), lower)
        n = len(values)
        mean = sum(values) / n
        sd = math.sqrt(sum((v - mean) ** 2 for v in values) / (n - 1)) if n > 1 else float("nan")
        z = abs(mean - exp_mean) / (exp_sd / math.sqrt(n)) if exp_sd > 0 else 0.0
        sd_ratio = sd / exp_sd if exp_sd > 0 else 1.0
        # n が小さい（積極的な運転者は R により数十人）ので、平均は 4σ/√n、標準偏差は ±25% を許容
        ok = z < 4.0 and (n < 30 or 0.75 < sd_ratio < 1.25) and min(values) >= (lower if lower is not None else -math.inf)
        results.append(("5 属性の抽選", "PASS" if ok else "FAIL",
                        f"{dtype}.{attr}: n={n}、平均 {mean:.1f}（期待 {exp_mean:.1f}、z={z:.2f}）、"
                        f"標準偏差 {sd:.1f}（期待 {exp_sd:.1f}）" + ("、0 で切断" if lower is not None else "")))
    return results


def main(argv=None) -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", required=True)
    parser.add_argument("runs", nargs="+")
    args = parser.parse_args(argv)
    results = verify([Path(r) for r in args.runs])
    lines = ["# ZSN2027 検証結果", "", f"run: {len(args.runs)}", "", "| 項目 | 判定 | 内容 |", "|---|---|---|"]
    lines += [f"| {a} | {b} | {c} |" for a, b, c in results]
    fails = sum(1 for _, b, _ in results if b == "FAIL")
    lines += ["", f"FAIL: {fails}"]
    Path(args.out).parent.mkdir(parents=True, exist_ok=True)
    Path(args.out).write_text("\n".join(lines) + "\n", encoding="utf-8")
    print("\n".join(lines))
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
