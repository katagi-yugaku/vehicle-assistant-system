"""SPEC v5 6.8 節の確認: 乗り捨てと逆走を人工的に起こし、路肩の車両の横を抜ける場面を作る。

    python scenarios/zsn2027/tools/probe_shoulder.py --out DIR --seed 901 --abandon-every 7 --wrong-way-every 5 [--set KEY=VALUE ...]

--abandon-edges にいる番号が --abandon-every の倍数の人に乗り捨てさせ、--wrong-way-edges にいる番号が
--wrong-way-every の倍数の人に逆走を要求する（θ は使わない。研究の条件ではない）。
路肩の車両の横を、経路の計算とは別に座標だけで調べ、probe.json に書く:
  too_fast: 横（前後 6.47 m 以内）を abandoned_pass_speed より速く走った通常の車両（入った直後の 1 step を除く）
  passed_beside_wrong_way: 止まれるうちから真横の対向車線に逆走車両がいたのに、抜け始めた車両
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
    ap.add_argument("--abandon-every", type=int, default=7)
    ap.add_argument("--abandon-edges", default="E105,E106")
    ap.add_argument("--wrong-way-every", type=int, default=0, help="0 = 逆走させない")
    ap.add_argument("--wrong-way-edges", default="E104,E105")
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
    cfg, veh = runner.CFG, libsumo.vehicle
    ww_type, pass_speed = cfg["vehicle_type"]["wrong_way_id"], cfg["behavior"]["abandoned_pass_speed"]
    reach, decel = cfg["vehicle_type"]["length"] + cfg["vehicle_type"]["min_gap"], cfg["vehicle_type"]["decel"]
    control, place = runner.control_vehicles, runner._clear_abandoned_vehicle
    where, before, chosen = {}, {}, {"abandon": set(), "wrong_way": set()}
    too_fast, beside = [], []

    def remember(vehicle_id, now):
        xy, angle = veh.getPosition(vehicle_id), math.radians(veh.getAngle(vehicle_id))
        lane = veh.getLaneID(vehicle_id)
        place(vehicle_id, now)
        if not lane.startswith(":"):
            where[vehicle_id] = (*xy, math.sin(angle), math.cos(angle), lane.endswith("_2"))

    def check(now):
        """control の後（この step の位置）で調べる。before は 1 step 前の control の後の状態。"""
        nonlocal before
        state, positions = {}, {}
        for v in veh.getIDList():
            if not runner._is_driverless(v) or veh.getTypeID(v) == ww_type:
                positions[v] = (*veh.getPosition(v), math.radians(veh.getAngle(v)), veh.getTypeID(v) == ww_type)
        for car, (cx, cy, hx, hy, on_ww_lane) in where.items():
            if on_ww_lane:
                continue
            near = []
            for v, (x, y, angle, ww) in positions.items():
                if abs(x - cx) > 40 or abs(y - cy) > 40 or math.sin(angle) * hx + math.cos(angle) * hy < 0.5:
                    continue
                near.append((v, (x - cx) * hx + (y - cy) * hy, abs((x - cx) * hy - (y - cy) * hx), ww))
            # 逆走用の車線の車両だけ（逆走の要求中で、まだ通常の車線にいる車両は除く）
            wrong_way = [v for v, along, across, ww in near if ww and abs(along) <= reach - 0.5 and 1.5 < across < 8.0]
            for v, along, across, ww in near:
                if ww or across > 1.5:
                    continue
                speed = veh.getSpeed(v)
                old = before.get((v, car))
                room = -reach - 1.0 - along
                could_stop = room >= 0.0 and speed ** 2 / (2 * decel) + speed <= room + 0.1
                # held: 止まれるうちから今まで、ずっと真横に逆走車両がいる
                held = bool(wrong_way) and along < -reach and (could_stop or (old is not None and old[1]))
                state[(v, car)] = (along, held)
                if old is None:
                    continue
                if abs(along) <= reach - 0.5 and abs(old[0]) <= reach - 0.5 and speed > pass_speed + 0.01:
                    too_fast.append({"time": now, "vehicle": v, "car": car, "along": along, "speed": speed})
                if old[0] < -reach <= along and old[1] and wrong_way:
                    beside.append({"time": now, "vehicle": v, "car": car, "along": along, "others": wrong_way})
        before = state

    def forced():
        control()
        now = libsumo.simulation.getTime()
        for v in veh.getIDList():
            agent, info = runner.agent_by_vehID_dict.get(v), runner.vehInfo_by_vehID_dict.get(v)
            if agent is None or not v.startswith("init_") or runner._is_driverless(v) or v in runner.WW_PENDING:
                continue
            driver, edge = runner._logical_driver_id(v), veh.getRoadID(v)
            if driver in runner.CAR_DEPENDENT or agent.get_wrong_way_driving_flg():
                continue
            n = int(driver)
            if (args.wrong_way_every and n % args.wrong_way_every == 0 and edge in args.wrong_way_edges.split(",")):
                if runner.request_wrong_way(v, edge, now)[0]:
                    chosen["wrong_way"].add(driver)
            elif n % args.abandon_every == 0 and edge in args.abandon_edges.split(","):
                shelter = runner.find_shelter_by_edgeID_connect_target_shelter(
                    info.get_edgeID_connect_target_shelter(), runner.shelter_list)
                if runner.abandon_vehicle(v, edge, info, agent, shelter, now)[0]:
                    chosen["abandon"].add(driver)
        check(now)

    runner._clear_abandoned_vehicle = remember
    runner.control_vehicles = forced
    runner.run()
    probe = {"abandoned": len(chosen["abandon"]), "wrong_way": len(chosen["wrong_way"]), "too_fast": too_fast,
             "passed_beside_wrong_way": beside,
             "polygons_at_end": sum(p.startswith("shoulder_") for p in libsumo.polygon.getIDList())}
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
