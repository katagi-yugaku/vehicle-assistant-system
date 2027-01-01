"""区間別の渋滞（図のため。SPEC v5 6.2 節の最後）。運転者の判断には使わない。

区間は A・B への経路を分岐点・合流点（X1・Y1・X2・Y2）で分けたもの（config section_congestion.sections）。
interval_s ごとに、通常の車線にいる車両の台数と平均速度を記録する（逆走用の車線の車両は対向車線にいるので数えない）。
渋滞: 平均速度 < speed_threshold かつ 台数 >= min_vehicles が min_duration_s 以上続く期間。
"""

from __future__ import annotations

import traci


def sample(time: float, sections: dict, wrong_way_lane: int) -> list[dict]:
    rows = []
    for name, edges in sections.items():
        speeds = [traci.vehicle.getSpeed(v) for edge in edges for v in traci.edge.getLastStepVehicleIDs(edge)
                  if int(traci.vehicle.getLaneID(v).rsplit("_", 1)[1]) != wrong_way_lane]
        rows.append({"time": time, "section": name, "vehicles": len(speeds),
                     "mean_speed": sum(speeds) / len(speeds) if speeds else None})
    return rows


def congestion_periods(rows: list[dict], *, speed_threshold: float, min_vehicles: int,
                       min_duration_s: float) -> list[dict]:
    """標本の並びから渋滞の期間を求める。期間の長さ = 最後の標本 − 最初の標本。"""
    by_section: dict = {}
    for row in rows:
        by_section.setdefault(row["section"], []).append(row)
    periods = []
    for section, samples in by_section.items():
        current: list = []
        for row in [*samples, None]:
            jammed = (row is not None and row["mean_speed"] is not None
                      and row["mean_speed"] < speed_threshold and row["vehicles"] >= min_vehicles)
            if jammed:
                current.append(row)
                continue
            if current and current[-1]["time"] - current[0]["time"] >= min_duration_s - 1e-9:
                periods.append({"section": section, "start": current[0]["time"], "end": current[-1]["time"],
                                "duration_s": current[-1]["time"] - current[0]["time"],
                                "max_vehicles": max(r["vehicles"] for r in current)})
            current = []
    return periods
