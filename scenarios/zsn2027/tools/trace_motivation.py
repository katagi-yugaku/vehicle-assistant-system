"""SPEC v5 4 節の確認 3・4・8・9: 1 run を回し、判断のたびの S_a・θ_a・B(t) と選ばれた行動を motivation_trace.csv に書く。

    python scenarios/zsn2027/tools/trace_motivation.py --out DIR --seed 101 [--plot 4] [--set KEY=VALUE ...]

- 確認 8: 実行した行動が、超えた行動のうち最も早く閾値を超えたものか（先に超えた行動があれば、棄却されていること）。
  閾値を超えた時刻は、コードの値を使わずに trace の S から計算し直す
- 確認 9: 行動の後に B(t) が 0 に戻り、次の渋滞から増え直すか。満杯と知っている避難地が残るか
結果は trace_check.json。--plot N で、行動した運転者 N 人分の図（motivation_trace.png、matplotlib が必要）も作る。
"""
from __future__ import annotations

import argparse
import csv
import json
import os
import sys
from collections import defaultdict
from pathlib import Path

ZSN_DIR = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ZSN_DIR / "code"))
ACTIONS = ("rc", "ww", "va")


def first_crossings(records: list[dict]) -> list[dict]:
    """同じ車両の判断の並び（リセットなし）から、各判断の時点の {行動: 超えた時刻} を計算する。"""
    out, crossed, before = [], {}, None
    for r in records:
        for a in ACTIONS:
            if r[f"S_{a}"] <= r[f"theta_{a}"]:
                crossed.pop(a, None)
            elif a not in crossed:
                t = r["time"]
                if before is not None and before[f"S_{a}"] <= r[f"theta_{a}"]:
                    share = (r[f"theta_{a}"] - before[f"S_{a}"]) / (r[f"S_{a}"] - before[f"S_{a}"])
                    t = before["time"] + share * (r["time"] - before["time"])
                crossed[a] = t
        out.append(dict(crossed))
        before = r
    return out


def check(records: list[dict], full_known: list) -> dict:
    by_driver = defaultdict(list)
    for r in records:
        by_driver[r["driver_id"]].append(r)
    result = {"executed": 0, "wrong_order": [], "two_or_more_exceeded": 0, "after_action": 0, "base_not_restarted": []}
    for driver, rows in by_driver.items():
        segment = []
        for i, r in enumerate(rows):
            segment.append(r)
            if not r["executed"]:
                continue
            result["executed"] += 1
            order = first_crossings(segment)[-1]
            result["two_or_more_exceeded"] += len(order) >= 2
            tried = r["rejected"].split() + [r["executed"]]
            expected = sorted((a for a in order if a in r["available"].split()), key=lambda a: (order[a], r[f"theta_{a}"]))
            if tried != expected[:len(tried)]:
                result["wrong_order"].append({"driver": driver, "time": r["time"], "tried": tried, "expected": expected})
            if r["executed"] == "ww":
                continue       # 逆走は車線を移った時刻（数秒後）にリセットされる
            segment = []
            if i + 1 < len(rows):
                result["after_action"] += 1
                if rows[i + 1]["elapsed"] != 0.0 or rows[i + 1]["encounter_time"] <= r["time"]:
                    result["base_not_restarted"].append({"driver": driver, "action_time": r["time"], "next": rows[i + 1]["time"]})
    result["forced_uturn_drivers"] = len(full_known)
    result["full_knowledge_lost"] = sum(not k for k in full_known)
    return result


def plot(records: list[dict], path: Path, count: int) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    by_driver = defaultdict(list)
    for r in records:
        by_driver[r["driver_id"]].append(r)
    acted = sorted((d for d, rows in by_driver.items() if any(r["executed"] for r in rows)),
                   key=lambda d: (-len({r["executed"] for r in by_driver[d]}), -len(by_driver[d]), d))[:count]
    if not acted:
        return
    fig, axes = plt.subplots(len(acted), 1, figsize=(9, 3.0 * len(acted)), squeeze=False)
    for ax, driver in zip(axes[:, 0], acted):
        rows = by_driver[driver]
        for a, color in zip(ACTIONS, ("#0072B2", "#D55E00", "#009E73")):
            ax.plot([r["time"] for r in rows], [r[f"S_{a}"] for r in rows], ".-", color=color, label=f"S_{a}")
            ax.axhline(rows[0][f"theta_{a}"], color=color, ls="--", lw=0.8, label=f"theta_{a}")
        ax.plot([r["time"] for r in rows], [r["base"] for r in rows], color="0.5", lw=0.8, label="B(t)")
        for r in rows:
            if r["executed"]:
                ax.axvline(r["time"], color="k", lw=0.8)
                ax.annotate(r["executed"], (r["time"], ax.get_ylim()[1]), ha="right", va="top")
        ax.set_title(f"driver {driver}", fontsize=9)
        ax.set_xlabel("time [s]")
    axes[0, 0].legend(fontsize=7, ncol=4)
    fig.tight_layout()
    fig.savefig(path, dpi=130)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--config", default=str(ZSN_DIR / "configs" / "base.toml"))
    ap.add_argument("--seed", type=int, default=101)
    ap.add_argument("--plot", type=int, default=0)
    ap.add_argument("--set", action="append", default=[])
    args = ap.parse_args(argv)
    from run_zsn2027 import resolve_sumo_home
    os.environ["SUMO_HOME"] = resolve_sumo_home([], os.environ, ZSN_DIR.parent.parent)
    sys.path.append(os.path.join(os.environ["SUMO_HOME"], "tools"))
    import libsumo
    sys.modules["traci"] = libsumo
    from zsn2027sim import runner

    records: list[dict] = []

    def hook(*, time, vehicle, edge, S, theta, parts, crossing, available, decision):
        driver = runner._logical_driver_id(vehicle)
        encounter = runner.ENCOUNTERS[driver][-1]
        records.append({"time": time, "driver_id": driver, "vehicle": vehicle, "edge": edge, "base": parts["base"],
                        "encounter_time": encounter, "elapsed": time - encounter,
                        **{f"S_{a}": S[a] for a in ACTIONS}, **{f"theta_{a}": theta[a] for a in ACTIONS},
                        "available": " ".join(available), "rejected": " ".join(a for a, _ in decision.rejected),
                        "executed": decision.executed or ""})

    runner.DECISION_TRACE_HOOK = hook
    choices = {"nearest": 0, "table": 0, "table_same_as_before_v5": 0, "table_rejected_not_faster": 0, "to_known_full": 0}
    choose = runner._choose_motivated_candidate

    def checked_choice(vehID, edge, vehInfo, agent, shelter):
        """確認 3・4: 満杯と知っている避難地を選んでいないか。表を持つ人の候補が今までの評価と同じか。"""
        best, gain, selection, why = choose(vehID, edge, vehInfo, agent, shelter)
        choices[selection] += 1
        if best is not None and best.shelter_id != vehInfo.get_target_shelter():
            choices["to_known_full"] += bool(runner._knows_full(vehInfo, agent, best.shelter_id))
        if selection == "table":
            before = runner.evaluate_route(vehID, edge, vehInfo, agent, shelter)
            if best is None and before.best_candidate is not None:
                choices["table_rejected_not_faster"] += 1
            else:
                choices["table_same_as_before_v5"] += best == before.best_candidate
        return best, gain, selection, why

    runner._choose_motivated_candidate = checked_choice
    run_args = ["--config", args.config, "--seed", str(args.seed), "--output-dir", args.out, "--overwrite", "--backend", "libsumo"]
    for item in args.set:
        run_args += ["--set", item]
    context = runner.prepare(run_args)
    runner.run()
    # 強制 U ターンをした運転者が、run の終わりにもその避難地を満杯と知っているか
    final = {runner.ROUTE_CHANGES.logical_id(v): (info, runner.agent_by_vehID_dict[v])
             for v, info in runner.vehInfo_by_vehID_dict.items()}
    full_known = [runner._knows_full(*final[e.logical_vehicle_id], e.target_before)
                  for e in runner.ROUTE_CHANGES.events if e.success and e.reason == "shelter_full"]
    try:
        runner.finish(context)
    except RuntimeError as exc:          # この script 自身が code/ の外にあるため（出力は書き終えている）
        if "modules outside" not in str(exc) or "evacsim_modules': []" not in str(exc):
            raise
    out = context["run_dir"]
    if records:
        with (out / "motivation_trace.csv").open("w", newline="", encoding="utf-8") as handle:
            writer = csv.DictWriter(handle, fieldnames=list(records[0]))
            writer.writeheader()
            writer.writerows(records)
    result = check(records, full_known)
    result["rc_choices"] = choices
    (out / "trace_check.json").write_text(json.dumps(result, indent=2), encoding="utf-8")
    print(json.dumps({k: (len(v) if isinstance(v, list) else v) for k, v in result.items()}))
    if args.plot:
        plot(records, out / "motivation_trace.png", args.plot)
    return 0


if __name__ == "__main__":
    sys.exit(main())
