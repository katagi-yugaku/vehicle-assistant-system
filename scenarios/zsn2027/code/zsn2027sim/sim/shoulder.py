"""乗り捨てた車両を路肩に残し、後続が横を徐行で抜ける（SPEC v5 6.8 節）。

乗り捨てた車両は abandoned_block_duration の間は車線を塞ぎ、その後 network から外して「路肩の車両」として位置を覚える
（GUI には灰色の四角で描く）。後続は、路肩の車両の前後 pass_range [m] では pass_speed 以下で走る。
位置はすべて車両の前端で、路肩の車両の前端を 0 とする、経路に沿った座標で測る。
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import traci

from zsn2027sim.sim import road_scan

STOP_MARGIN = 1.0      # 抜けられないとき、抜ける範囲の始まりのこの距離 [m] 手前で止まる
_INCOMING: dict = {}


@dataclass(frozen=True)
class ShoulderCar:
    vehicle_id: str
    edge: str
    position: float    # 前端の位置 [m]
    lane: int          # 乗り捨てたときの車線（通常の車線か、逆走用の車線）
    since: float


def reset() -> None:
    _INCOMING.clear()


def incoming_edges(edge: str) -> tuple:
    """edge につながる道路。"""
    if not _INCOMING:
        for source in traci.edge.getIDList():
            if source.startswith(":"):
                continue
            targets = {link[0].rsplit("_", 1)[0] for i in range(traci.edge.getLaneNumber(source))
                       for link in traci.lane.getLinks(f"{source}_{i}")}
            for target in targets:
                _INCOMING.setdefault(target, []).append(source)
    return tuple(_INCOMING.get(edge, ()))


def speed_to_reach(distance: float, target: float, decel: float) -> float:
    """次の 1 s を走った後、減速度 decel で distance [m] 先までに target [m/s] まで落とせる最大の速度。"""
    if distance <= 0.0:
        return target
    return max(0.0, -decel + math.sqrt(decel * decel + 2.0 * decel * distance + target * target))


def vehicles_near(car: ShoulderCar, *, back: float, front: float, is_wrong_way) -> list:
    """同じ向きに走る車両のうち、路肩の車両の後方 back・前方 front [m] 以内にいるもの [(ID, 座標)]。

    車線の種類（通常・逆走用）は問わない。手前の道路の車両は、次に car.edge へ進むものだけを数える。
    """
    found = [(v, traci.vehicle.getLanePosition(v) - car.position) for v in traci.edge.getLastStepVehicleIDs(car.edge)]
    if car.position < back:
        for source in incoming_edges(car.edge):
            inside = road_scan.junction_length(source, car.edge)
            found += [(v, d - inside - car.position) for v, d in road_scan.junction_vehicle_ids(source, car.edge)]
            for v in traci.edge.getLastStepVehicleIDs(source):
                route, index = traci.vehicle.getRoute(v), traci.vehicle.getRouteIndex(v)
                if index + 1 < len(route) and route[index + 1] == car.edge:
                    found.append((v, traci.vehicle.getLanePosition(v) - road_scan.edge_length(source) - inside - car.position))
    return [(v, s, is_wrong_way(v)) for v, s in found if -back <= s <= front]


def stop_coordinate(car: ShoulderCar, pass_range: float, vehicle_length: float, source: str | None) -> float | None:
    """抜けられないときに止まる座標。車体が交差点にかかるなら、手前の道路（source）の終わりで止まる。
    もう手前の道路にいない（source = None）なら、交差点を塞がずに止まれる場所がないので None。"""
    stop = -pass_range - STOP_MARGIN
    if car.position + stop >= vehicle_length + 0.5:
        return stop
    if source is None:
        return None
    return -car.position - road_scan.junction_length(source, car.edge) - STOP_MARGIN


def draw(car_id: str, edge: str, position: float, lane: int, length: float, width: float) -> None:
    """路肩に寄せた車両を灰色の四角で描く（表示だけ。交通には影響しない）。"""
    rear = max(0.0, position - length)
    front_xy = traci.simulation.convert2D(edge, position, lane)
    rear_xy = traci.simulation.convert2D(edge, rear, lane)
    dx, dy = front_xy[0] - rear_xy[0], front_xy[1] - rear_xy[1]
    norm = math.hypot(dx, dy) or 1.0
    # 横の向き: 通常の車線は歩道（lane 0）側、逆走用の車線は通常の車線と反対側
    other = traci.simulation.convert2D(edge, position, lane - 1)
    sign = 1.0 if lane == 1 else -1.0
    ox, oy = sign * (other[0] - front_xy[0]), sign * (other[1] - front_xy[1])
    o = math.hypot(ox, oy) or 1.0
    shift = width / 2.0
    half = (-dy / norm * width / 2.0, dx / norm * width / 2.0)
    fx, fy = front_xy[0] + ox / o * shift, front_xy[1] + oy / o * shift
    rx, ry = fx - dx / norm * length, fy - dy / norm * length
    traci.polygon.add(f"shoulder_{car_id}", [(fx + half[0], fy + half[1]), (fx - half[0], fy - half[1]),
                                             (rx - half[0], ry - half[1]), (rx + half[0], ry + half[1])],
                      (128, 128, 128, 255), fill=True, polygonType="abandoned_vehicle", layer=100)
