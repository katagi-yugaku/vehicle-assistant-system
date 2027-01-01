"""SPEC v5 6.7 節の確認: 一部の運転者を人工的に逆走させ、満杯の避難地の手前で U ターンがふさがれる場面を作る。

    python scenarios/zsn2027/tools/probe_wrong_way_block.py --out DIR --seed 901 --every 3 [--set KEY=VALUE ...]

--edges の道路にいる運転者のうち、番号が --every の倍数の人に逆走を要求する（θ は使わない。研究の条件ではない）。
U ターンのたびに、真横（進行方向に前後 6.97 m 以内）の逆走車両を、経路の計算とは別に座標だけで数える。
結果は通常の出力と probe.json。
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
from pathlib import Path

ZSN_DIR = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ZSN_DIR / "code"))


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--config", default=str(ZSN_DIR / "configs" / "base.toml"))
    ap.add_argument("--seed", type=int, default=901)
    ap.add_argument("--every", type=int, default=3)
    ap.add_argument("--limit", type=int, default=10_000, help="逆走させる人数の上限")
    ap.add_argument("--edges", default="E105,E106")
    ap.add_argument("--after-full", action="store_true", help="最初の避難地が満杯になってから逆走させる（走行中の逆走車両だけの場面）")
    ap.add_argument("--set", action="append", default=[])
    args = ap.parse_args(argv)

    from run_zsn2027 import resolve_sumo_home
    os.environ["SUMO_HOME"] = resolve_sumo_home([], os.environ, ZSN_DIR.parent.parent)
    sys.path.append(os.path.join(os.environ["SUMO_HOME"], "tools"))
    import libsumo
    sys.modules["traci"] = libsumo
    from zsn2027sim import runner

    run_args = ["--config", args.config, "--seed", str(args.seed), "--output-dir", args.out, "--overwrite",
                "--backend", "libsumo"]
    for item in args.set:
        run_args += ["--set", item]
    context = runner.prepare(run_args)
    ww_type = runner.CFG["vehicle_type"]["wrong_way_id"]
    reach = runner.CFG["vehicle_type"]["length"] + runner.CFG["vehicle_type"]["min_gap"]
    side, chosen = [], set()

    original = runner.ROUTE_CHANGES.execute_generated_vehicle_route_change

    def checked(**kw):
        veh = kw["target_vehID"]
        x, y = libsumo.vehicle.getPosition(veh)
        angle = math.radians(libsumo.vehicle.getAngle(veh))
        hx, hy = math.sin(angle), math.cos(angle)
        for other in libsumo.vehicle.getIDList():
            if other == veh or libsumo.vehicle.getTypeID(other) != ww_type or other in runner.WW_PENDING:
                continue
            ox, oy = libsumo.vehicle.getPosition(other)
            along, across = (ox - x) * hx + (oy - y) * hy, (ox - x) * hy - (oy - y) * hx
            if abs(along) < reach - 0.5 and abs(across) < 8.0:
                side.append({"time": libsumo.simulation.getTime(), "vehicle": veh, "other": other, "along": along,
                             "was_wrong_way": bool(kw["agent_by_target_vehID"].get_wrong_way_driving_flg())})
        return original(**kw)

    runner.ROUTE_CHANGES.execute_generated_vehicle_route_change = checked
    edges = set(args.edges.split(","))
    control = runner.control_vehicles

    def with_forced_wrong_way():
        control()
        now = libsumo.simulation.getTime()
        if args.after_full and runner.shelter_list[0].get_congestion_rate() < 1.0:
            return
        for veh in libsumo.vehicle.getIDList():
            agent = runner.agent_by_vehID_dict.get(veh)
            if agent is None or not veh.startswith("init_") or runner._is_driverless(veh):
                continue
            driver = runner._logical_driver_id(veh)
            if (int(driver) % args.every or agent.get_wrong_way_driving_flg() or veh in runner.WW_PENDING
                    or driver in runner.CAR_DEPENDENT or len(chosen | {driver}) > args.limit
                    or libsumo.vehicle.getRoadID(veh) not in edges):
                continue
            if runner.request_wrong_way(veh, libsumo.vehicle.getRoadID(veh), now)[0]:
                chosen.add(driver)

    runner.control_vehicles = with_forced_wrong_way
    runner.run()
    probe = {"forced_wrong_way_drivers": len(chosen), "uturn_beside_wrong_way": side}
    run_dir = context["run_dir"]
    try:
        runner.finish(context)
    except RuntimeError as exc:          # この script 自身が code/ の外にあるため（出力は書き終えている）
        if "modules outside" not in str(exc) or "evacsim_modules': []" not in str(exc):
            raise
    (run_dir / "probe.json").write_text(json.dumps(probe, indent=2), encoding="utf-8")
    return 0


if __name__ == "__main__":
    sys.exit(main())
