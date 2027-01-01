"""経路に沿って前方・対向車線の車両を数える（SPEC v5 6.2 節の前方の台数、6.7 節の対向車線のふさがり）。

距離はすべて車両の前端の位置で、経路に沿って測る（交差点の中の長さを含む）。
対向車線の車両は、反対方向の道路の位置を「真向かい」の位置に直して（長さ × (1 − 位置 ÷ 元の長さ)）同じ軸に置く。
"""

from __future__ import annotations

from typing import Callable, Sequence

import traci

_JUNCTION: dict = {}
_LENGTH: dict = {}
_JUNCTION_ALL: dict = {}
_EDGES: frozenset | None = None


def reset() -> None:
    global _EDGES
    _JUNCTION.clear()
    _LENGTH.clear()
    _JUNCTION_ALL.clear()
    _EDGES = None


def opposite(edge: str) -> str | None:
    global _EDGES
    if _EDGES is None:
        _EDGES = frozenset(traci.edge.getIDList())
    other = edge[1:] if edge.startswith("-") else "-" + edge
    return other if other in _EDGES else None


def edge_length(edge: str) -> float:
    if edge not in _LENGTH:
        _LENGTH[edge] = float(traci.lane.getLength(f"{edge}_0"))
    return _LENGTH[edge]


def junction_lanes(from_edge: str, to_edge: str) -> tuple:
    """from_edge → to_edge の交差点の中の車線（((lane, 長さ), ...) を走る順に）。つながっていなければ空。"""
    key = (from_edge, to_edge)
    if key not in _JUNCTION:
        chain: list = []
        for index in range(traci.edge.getLaneNumber(from_edge)):
            for link in traci.lane.getLinks(f"{from_edge}_{index}"):
                if link[0].rsplit("_", 1)[0] != to_edge:
                    continue
                via, chain = link[4], []
                while via and len(chain) < 5:
                    chain.append((via, float(traci.lane.getLength(via))))
                    onward = traci.lane.getLinks(via)
                    via = onward[0][4] if onward else ""
                break
            if chain:
                break
        _JUNCTION[key] = tuple(chain)
    return _JUNCTION[key]


def junction_length(from_edge: str, to_edge: str) -> float:
    return sum(length for _, length in junction_lanes(from_edge, to_edge))


def junction_vehicle_ids(from_edge: str, to_edge: str) -> list:
    """from_edge → to_edge の交差点の中にいる車両 [(ID, 交差点に入ってからの距離)]（逆走用の車線のつながりを含む）。"""
    key = (from_edge, to_edge)
    if key not in _JUNCTION_ALL:
        lanes: dict = {}
        for index in range(traci.edge.getLaneNumber(from_edge)):
            for link in traci.lane.getLinks(f"{from_edge}_{index}"):
                if link[0].rsplit("_", 1)[0] != to_edge:
                    continue
                via, before = link[4], 0.0
                for _ in range(5):
                    if not via:
                        break
                    lanes[via] = before
                    before += float(traci.lane.getLength(via))
                    onward = traci.lane.getLinks(via)
                    via = onward[0][4] if onward else ""
        _JUNCTION_ALL[key] = tuple(lanes.items())
    return [(v, before + traci.vehicle.getLanePosition(v)) for lane, before in _JUNCTION_ALL[key]
            for v in traci.lane.getLastStepVehicleIDs(lane)]


def path_offsets(path: Sequence[str], start: float, reach: float) -> list:
    """path の各道路の始まりの座標（自分の前端が 0）。reach より先の道路は含めない。"""
    out, offset = [], -float(start)
    for i, edge in enumerate(path):
        if offset > reach:
            break
        out.append((edge, offset))
        if i + 1 < len(path):
            offset += edge_length(edge) + junction_length(edge, path[i + 1])
    return out


def _lane_index(lane: str) -> int:
    return int(lane.rsplit("_", 1)[1])


def on_wrong_way_lane(veh_id: str, lane_index: int, wrong_way_type: str) -> bool:
    """逆走用の車線にいるか。交差点の中では車線の番号が違うので、逆走用の車種かどうかで見分ける。"""
    lane = traci.vehicle.getLaneID(veh_id)
    if not lane:
        return False
    if lane.startswith(":"):
        return traci.vehicle.getTypeID(veh_id) == wrong_way_type
    return _lane_index(lane) == lane_index


def count_vehicles_ahead(veh_id: str, reach: float, wrong_way_lane: int, wrong_way_type: str) -> int:
    """経路に沿って前方 reach [m] 以内の車両の台数。

    自分が通常の車線なら通常の車線、逆走用の車線なら逆走用の車線の車両だけを数える
    （逆走用の車線は対向車線を表すので、列の前の車両ではない）。
    """
    route = traci.vehicle.getRoute(veh_id)
    index = traci.vehicle.getRouteIndex(veh_id)
    if index < 0:
        return 0
    path = list(route[index:])
    start = traci.vehicle.getLanePosition(veh_id)
    if traci.vehicle.getRoadID(veh_id).startswith(":"):
        start += edge_length(path[0])        # 交差点の中: 出てきた道路の終わりより先にいる
    mine = on_wrong_way_lane(veh_id, wrong_way_lane, wrong_way_type)
    count = 0
    for k, (edge, offset) in enumerate(path_offsets(path, start, reach)):
        positions = [(v, offset + traci.vehicle.getLanePosition(v)) for v in traci.edge.getLastStepVehicleIDs(edge)]
        if k + 1 < len(path):
            inside = offset + edge_length(edge)
            positions += [(v, inside + d) for v, d in junction_vehicle_ids(edge, path[k + 1])]
        count += sum(1 for v, s in positions if v != veh_id and 0.0 < s <= reach
                     and on_wrong_way_lane(v, wrong_way_lane, wrong_way_type) == mine)
    return count


def vehicles_on_opposite_side(path: Sequence[str], start: float, *, ahead: float, behind: float,
                              behind_edge: str | None = None,
                              accept: Callable[[str], bool] = lambda v: True) -> list:
    """path の位置 start から、前方 ahead・後方 behind [m] 以内で、反対方向の道路にいる車両 [(ID, 座標)]。

    path は車両が進む経路。反対方向の道路の位置は真向かいに直す。behind_edge: path の始まりより手前にあたる、
    反対方向の道路（U ターンなら、元の経路で次に通る道路）。その道路にいる車両の座標は負になる。
    """
    offsets = path_offsets(path, start, ahead)
    found: dict = {}
    for k, (edge, offset) in enumerate(offsets):
        other_edge = opposite(edge)
        if other_edge is None:
            continue
        for v in traci.edge.getLastStepVehicleIDs(other_edge):
            found[v] = offset + edge_length(edge) * (1.0 - traci.vehicle.getLanePosition(v) / edge_length(other_edge))
        before = opposite(path[k + 1]) if k + 1 < len(path) else None
        if before is not None:
            # 反対方向の車両は before → other_edge の順に走る
            length = junction_length(edge, path[k + 1])
            for v, d in junction_vehicle_ids(before, other_edge):
                found[v] = offset + edge_length(edge) + max(0.0, length - d)
    first = opposite(path[0])
    if behind_edge is not None and first is not None:
        for v, d in junction_vehicle_ids(first, behind_edge):
            found[v] = offsets[0][1] - d
        gap = junction_length(first, behind_edge)
        for v in traci.edge.getLastStepVehicleIDs(behind_edge):
            found[v] = offsets[0][1] - gap - traci.vehicle.getLanePosition(v)
    return [(v, s) for v, s in found.items() if -behind <= s <= ahead and accept(v)]
