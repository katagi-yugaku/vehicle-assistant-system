"""Probe the route-change candidates produced by the ported jip_rev evaluation on the dicomo2026 map.

    python scenarios/zsn2027/tools/probe_candidates.py --config scenarios/zsn2027/configs/base.toml \
        --seed 1 --until 900 --output-dir OUT [--set KEY=VALUE ...]

Runs the normal simulation (runner.control_vehicles) and, at every decision step, evaluates every
vehicle on the probed edges with evaluate_route (閾値なし). It does not change the simulation.
Writes OUT/candidates.json:
  {"by_edge": {edge: {"evaluated": n, "with_candidate": n,
                      "forward_divergence": {divergence_edge: count}, "uturn": count,
                      "same_destination_forward": count, "other_destination_forward": count}}}
"""

from __future__ import annotations

import argparse
import json
import os
import sys
from collections import Counter, defaultdict
from pathlib import Path

CODE_DIR = Path(__file__).resolve().parent.parent / "code"
REPO_DIR = CODE_DIR.parent.parent.parent
PROBED_EDGES = ("E100", "E101", "E102", "E103", "E120", "E121", "E122", "E125", "E127",
                "E104", "E105", "E106", "E128", "E129", "E130")


def main(argv=None) -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", required=True)
    parser.add_argument("--seed", type=int, required=True)
    parser.add_argument("--until", type=float, default=900.0)
    parser.add_argument("--output-dir", required=True)
    parser.add_argument("--set", action="append", default=[])
    args = parser.parse_args(argv)

    os.environ.setdefault("SUMO_HOME", str(REPO_DIR / "sumo"))
    sys.path[:] = [p for p in sys.path if Path(p or ".").resolve() != REPO_DIR]
    sys.path.insert(0, str(CODE_DIR))
    from zsn2027sim import runner
    import traci

    runner_args = ["--config", args.config, "--seed", str(args.seed), "--output-dir", args.output_dir,
                   "--overwrite", "--set", f"simulation.end_time={args.until}"]
    for item in args.set:
        runner_args += ["--set", item]
    context = runner.prepare(runner_args)

    stats = defaultdict(lambda: {"evaluated": 0, "with_candidate": 0, "forward_divergence": Counter(),
                                 "uturn": 0, "same_destination_forward": 0, "other_destination_forward": 0})
    while traci.simulation.getTime() < runner.END_SIMULATION_TIME:
        traci.simulationStep()
        now = traci.simulation.getTime()
        runner.control_vehicles()
        if not runner._is_interval_step(now, runner.DECISION_INTERVAL):
            continue
        for vehID in traci.vehicle.getIDList():
            edge = traci.vehicle.getRoadID(vehID)
            if edge not in PROBED_EDGES:
                continue
            info = runner.vehInfo_by_vehID_dict.get(vehID)
            agent = runner.agent_by_vehID_dict.get(vehID)
            if info is None or agent is None:
                continue
            shelter = runner.find_shelter_by_edgeID_connect_target_shelter(
                info.get_edgeID_connect_target_shelter(), runner.shelter_list)
            decision = runner.evaluate_route(vehID, edge, info, agent, shelter)
            row = stats[edge]
            row["evaluated"] += 1
            if decision.candidate_results:
                row["with_candidate"] += 1
            for cand in decision.candidate_results:
                if cand.maneuver_type == "uturn":
                    row["uturn"] += 1
                    continue
                dbg = cand.best_debug_info or {}
                row["forward_divergence"][dbg.get("divergence_edge_id", "?")] += 1
                if cand.edge_id == decision.current_route.destination_edge_id:
                    row["same_destination_forward"] += 1
                else:
                    row["other_destination_forward"] += 1

    traci.close()
    out = {"until": args.until, "overrides": args.set,
           "by_edge": {e: {**v, "forward_divergence": dict(v["forward_divergence"])} for e, v in sorted(stats.items())}}
    Path(args.output_dir, "candidates.json").write_text(json.dumps(out, indent=2), encoding="utf-8")
    print(json.dumps(out["by_edge"], indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
