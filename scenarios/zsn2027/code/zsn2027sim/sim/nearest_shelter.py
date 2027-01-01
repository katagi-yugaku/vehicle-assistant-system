"""所要時間の表がない運転者の変更先: 最も近い避難地（SPEC v5 2 節の 2・3）。

jip_rev から移植した routing.py（変更を記録して同一性を test で守っている）とは分けて置く。
"""

from __future__ import annotations

from typing import Optional

import traci

from zsn2027sim.maps.edge_utils import get_opposite_edgeID_by_edgeID
from zsn2027sim.sim import routing as _routing


def has_table_to(veh_info, destination_edge_id: str) -> bool:
    """SPEC v5 2 節: destination_edge_id で終わる経路について、有効期限内の表に値があるか。"""
    for route, info in _routing._merge_v2v_routes(veh_info, lambda _m: None).items():
        avg_time = (info or {}).get("avg_time")
        if route[-1] == destination_edge_id and isinstance(avg_time, (int, float)) and _routing._is_valid_positive_time(float(avg_time)):
            return True
    return False


def nearest_executable_candidate(
    *,
    veh_id: str,
    current_edge_id: str,
    destinations: dict[str, str],
    uturn_allowed: bool,
) -> Optional[_routing.CandidateEvaluation]:
    """SPEC v5 2 節の 3: 表がないとき、現在位置から実行できる経路の道のりが最も短い避難地を選ぶ。

    destinations: 避難地 → 入口の道路。前方の経路変更と（uturn_allowed なら）U ターンを比べる。
    道のり = 今の道路（U ターンなら反対方向の道路の真向かい）の残り + 途中の道路。入口の道路に入れば到着なので、
    入口の道路は数えない。所要時間の比較はしない（best_time は道のり ÷ 自由流速度で、記録のためだけの値）。
    """
    position = float(traci.vehicle.getLanePosition(veh_id))
    length = _routing._get_edge_length(current_edge_id)
    options = []
    for shelter_id, entrance in destinations.items():
        edges = tuple(traci.simulation.findRoute(current_edge_id, entrance).edges)
        if edges and edges[0] == current_edge_id and edges[-1] == entrance:
            distance = max(0.0, length - position) + sum(_routing._get_edge_length(e) for e in edges[1:-1])
            options.append((distance, 0, shelter_id, entrance, current_edge_id, edges))
        start = get_opposite_edgeID_by_edgeID(current_edge_id)
        if uturn_allowed and start != current_edge_id:
            edges = tuple(traci.simulation.findRoute(start, entrance).edges)
            if edges:
                distance = _routing._get_edge_length(start) * position / length + sum(_routing._get_edge_length(e) for e in edges[1:-1])
                options.append((distance, 1, shelter_id, entrance, start, edges))
    if not options:
        return None
    distance, is_uturn, shelter_id, entrance, from_edge, edges = min(options)
    return _routing.CandidateEvaluation(
        best_time=distance / _routing.FREE_FLOW_SPEED,
        shelter_id=shelter_id,
        edge_id=entrance,
        from_edge_id=from_edge,
        best_source="u_turn" if is_uturn else "forward_free_flow",
        maneuver_type="uturn" if is_uturn else "forward_reroute",
        route_edges_for_sumo=tuple() if is_uturn else edges,
        best_debug_info={"source": "nearest", "distance": distance, "options": tuple(o[:3] for o in options)},
    )
