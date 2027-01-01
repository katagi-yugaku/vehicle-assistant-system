# Copied from evacsim/sim/vehicle_generation.py at commit 66bdda9 for scenarios/zsn2027 (Phase 1). Changes: scenarios/zsn2027/CODE_ORIGIN.md
# =========================
# Vehicle generation helpers
# =========================
#
# 注意:
# このモジュールは TraCI に依存する。
# 車両生成・ルート生成・車両置換処理を扱う。
#
# まずは低リスクな初期車両生成関数のみを切り出す。
# generate_new_veh 系は Agent / VehicleInfo の状態継承が重いため次ステップで追加する。

from __future__ import annotations
from zsn2027sim.diagnostics import dprint  # B24: --debug のときだけ出力

import copy

from zsn2027sim.sim.sumo_env import ensure_sumo_tools_on_path
import math
import random
from decimal import Decimal, ROUND_FLOOR
from collections import Counter

import numpy as np
import random

ensure_sumo_tools_on_path()

import traci

from zsn2027sim.agents.Agent import Agent
from zsn2027sim.agents.VehicleInfo import VehicleInfo
from zsn2027sim.maps.edge_utils import get_opposite_edgeID_by_edgeID
from zsn2027sim.sim.congestion import is_candidate_shelter_full
from zsn2027sim.sim.initialization import init_driver_behavior
from zsn2027sim.sim.routing import (
    get_new_shelterID_and_near_edgeID_by_vehID_based_on_distance,
)


# B2: 初期車両と U ターン車両の両方に、config の vType を使う。
VEHICLE_TYPE_ID: str | None = None
LAST_UTURN_PLACEMENT: dict = {}   # 直近の U ターン車両の置き方（runner が記録に使う）
_POSITION_MARGIN = 0.1            # SUMO の departPos は lane の長さ未満である必要がある


def mirrored_position(position: float, current_length: float, opposite_length: float) -> float:
    """物理的に同じ地点の反対車線の位置: 反対方向の edge の長さ ×（1 − 位置 ÷ 元の edge の長さ）。

    両方の長さが同じなら「反対方向の edge の長さ − 位置」。結果は [0, 反対方向の edge の長さ) に収める。
    """
    if current_length <= 0 or opposite_length <= 0:
        raise ValueError("edge lengths must be positive")
    fraction = min(max(position / current_length, 0.0), 1.0)
    value = opposite_length * (1.0 - fraction)
    return min(max(value, 0.0), opposite_length - _POSITION_MARGIN)


def uturn_depart_position(*, current_edge: str, current_edge_length: float, position_on_current_edge: float,
                          new_first_edge: str, new_first_edge_length: float, opposite_of_current: str) -> tuple:
    """U ターン車両の挿入位置。戻り値: (位置, 置き方)

    - 新しい経路が反対方向の edge から始まる → 真向かい（mirrored_position）
    - 新しい経路が今の edge から始まる（反対方向の edge がない場合）→ 今の位置
    - それ以外 → 新しい経路の最初の edge の始点（件数を数えて報告する）
    """
    if new_first_edge == opposite_of_current and opposite_of_current != current_edge:
        return mirrored_position(position_on_current_edge, current_edge_length, new_first_edge_length), "mirrored"
    if new_first_edge == current_edge:
        return min(max(position_on_current_edge, 0.0), new_first_edge_length - _POSITION_MARGIN), "same_edge"
    return 0.0, "route_start"


def _vehicle_type_id() -> str:
    if VEHICLE_TYPE_ID is None:
        raise RuntimeError("VEHICLE_TYPE_ID is not configured")
    return VEHICLE_TYPE_ID


def generate_init_vehID(
    from_edgeID: str,
    to_edgeID: str,
    shelterID: str,
    VEHICLE_FOR_SHELTER: int,
    start_time: float,
    generate_interval: float,
    generate_route_count: int,
    generate_veh_count: int,
):
    """
    初期車両を複数台生成する。

    処理:
      - from_edgeID から to_edgeID までの route を findRoute で取得
      - route を traci.route.add で登録
      - vehicle を traci.vehicle.add で生成
      - parkingAreaStop を shelterID に設定

    既存 utilities.py の generate_init_vehID の挙動を維持する。
    """
    vehID_list = []

    for vehicle_count in range(VEHICLE_FOR_SHELTER):
        # 新しい車両IDを生成と出発時間を設定
        new_veh_ID: str = "{}_{}_{}".format(
            "init",
            shelterID,
            generate_veh_count,
        )

        vehID_list.append(new_veh_ID)

        deparet_time: float = start_time + generate_interval * vehicle_count

        # 経由地点を取得する
        via_edgeIDs_with_intial_end_edge: list = list(
            traci.simulation.findRoute(
                from_edgeID,
                to_edgeID,
            ).edges
        )

        # ルートを設定する
        new_route_ID: str = "{}_{}_{}".format(
            "initroute",
            shelterID,
            generate_route_count,
        )

        traci.route.add(
            routeID=new_route_ID,
            edges=via_edgeIDs_with_intial_end_edge,
        )

        # 新しい車両を生成
        traci.vehicle.add(
            vehID=new_veh_ID,
            routeID=new_route_ID,
            depart=deparet_time,
        )

        # 新規の避難地を設定
        traci.vehicle.setParkingAreaStop(
            vehID=new_veh_ID,
            stopID=shelterID,
            duration=100000,
        )

        generate_veh_count += 1
        generate_route_count += 1

    return generate_veh_count, generate_route_count, vehID_list


def generate_simple_init_vehID(
    from_edgeID: str,
    to_edgeID: str,
    shelterID: str,
    generate_interval: float,
    generate_route_count: int,
    generate_veh_count: int,
    depart_time: float,
):
    """
    初期車両を1台生成する。

    既存 utilities.py の generate_simple_init_vehID の挙動を維持する。
    """
    vehID_list = []

    # 新しい車両IDを生成と出発時間を設定
    new_veh_ID: str = "{}_{}_{}".format(
        "init",
        shelterID,
        generate_veh_count,
    )

    vehID_list.append(new_veh_ID)

    # 経由地点を取得する
    via_edgeIDs_with_intial_end_edge: list = list(
        traci.simulation.findRoute(
            from_edgeID,
            to_edgeID,
        ).edges
    )

    # ルートを設定する
    new_route_ID: str = "{}_{}_{}".format(
        "initroute",
        shelterID,
        generate_route_count,
    )

    traci.route.add(
        routeID=new_route_ID,
        edges=via_edgeIDs_with_intial_end_edge,
    )

    # 新しい車両を生成
    traci.vehicle.add(
        vehID=new_veh_ID,
        routeID=new_route_ID,
        depart=depart_time,
        typeID=_vehicle_type_id(),
    )

    depart_time = depart_time + generate_interval

    # 新規の避難地を設定
    traci.vehicle.setParkingAreaStop(
        vehID=new_veh_ID,
        stopID=shelterID,
        duration=100000,
    )

    generate_veh_count += 1
    generate_route_count += 1

    return generate_veh_count, generate_route_count, vehID_list, depart_time



def generate_simple_init_vehID_based_one_routefile(
    from_edgeID: str,
    to_edgeID: str,
    shelterID: str,
    generate_interval: float,
    generate_route_count: int,
    generate_veh_count: int,
    depart_time: float,
    routeID: str | None = None,
    route_index: int | None = None,
):
    """
    初期車両を1台生成する。

    routeID が指定された場合:
        既存の SUMO route ID を使って車両を生成する。
        例: E0_E16_0, E0_E13_1

    routeID が指定されない場合:
        従来通り findRoute() で経路を作成し、initroute_* を追加する。
    """
    vehID_list = []

    # 新しい車両IDを生成と出発時間を設定
    new_veh_ID: str = "{}_{}_{}".format(
        "init",
        shelterID,
        generate_veh_count,
        generate_veh_count,
    )

    vehID_list.append(new_veh_ID)

    # ------------------------------------------------------------
    # routeID が指定されている場合は、既存 route をそのまま使う
    # ------------------------------------------------------------
    if routeID is not None:
        available_routeIDs = set(traci.route.getIDList())

        if routeID not in available_routeIDs:
            raise ValueError(
                f"Specified routeID does not exist in SUMO: {routeID}. "
                f"available_routeIDs={sorted(available_routeIDs)}"
            )

        new_route_ID = routeID

    # ------------------------------------------------------------
    # routeID が指定されていない場合は、従来通り findRoute() で作る
    # ------------------------------------------------------------
    else:
        via_edgeIDs_with_intial_end_edge: list = list(
            traci.simulation.findRoute(
                from_edgeID,
                to_edgeID,
            ).edges
        )

        new_route_ID: str = "{}_{}_{}".format(
            "initroute",
            shelterID,
            generate_route_count,
        )

        traci.route.add(
            routeID=new_route_ID,
            edges=via_edgeIDs_with_intial_end_edge,
        )

    # ------------------------------------------------------------
    # 車両を生成
    # ------------------------------------------------------------
    traci.vehicle.add(
        vehID=new_veh_ID,
        routeID=new_route_ID,
        depart=depart_time,
    )

    depart_time = depart_time + generate_interval

    # ------------------------------------------------------------
    # 避難地で停止
    # ------------------------------------------------------------
    traci.vehicle.setParkingAreaStop(
        vehID=new_veh_ID,
        stopID=shelterID,
        duration=100000,
    )

    generate_veh_count += 1

    # ROUTE_NUM の既存管理を壊さないため、従来通り増やす
    generate_route_count += 1

    return generate_veh_count, generate_route_count, vehID_list, depart_time


def generate_init_vehID_with_route_edges(
    from_edgeID: str,
    to_edgeID: str,
    shelterID: str,
    generate_interval: float,
    generate_route_count: int,
    generate_veh_count: int,
    depart_time: float,
    route_edges: list,
):
    """
    route_edges が与えられている場合はそれを使って初期車両を1台生成する。

    route_edges が None の場合は、
    from_edgeID から to_edgeID までの route を findRoute で取得する。

    既存 utilities.py の generate_init_vehID_with_route_edges の挙動を維持する。
    """
    vehID_list = []

    # 新しい車両IDを生成と出発時間を設定
    new_veh_ID: str = "{}_{}_{}".format(
        "init",
        shelterID,
        generate_veh_count,
    )

    vehID_list.append(new_veh_ID)

    # 経由地点を取得する
    via_edgeIDs_with_intial_end_edge: list = (
        route_edges
        if route_edges is not None
        else list(
            traci.simulation.findRoute(
                from_edgeID,
                to_edgeID,
            ).edges
        )
    )

    # ルートを設定する
    new_route_ID: str = "{}_{}_{}".format(
        "initroute",
        shelterID,
        generate_route_count,
    )

    traci.route.add(
        routeID=new_route_ID,
        edges=via_edgeIDs_with_intial_end_edge,
    )

    # 新しい車両を生成
    traci.vehicle.add(
        vehID=new_veh_ID,
        routeID=new_route_ID,
        depart=depart_time,
    )

    depart_time = depart_time + generate_interval

    # 新規の避難地を設定
    traci.vehicle.setParkingAreaStop(
        vehID=new_veh_ID,
        stopID=shelterID,
        duration=100000,
    )

    generate_veh_count += 1
    generate_route_count += 1

    return generate_veh_count, generate_route_count, vehID_list, depart_time


# ZSN2027 (A4・A5): U ターンで作り直す車両に引き継ぐ Agent の項目（DICOMO2026 / jip_rev と同じ項目）。
# 経路変更済み・行動名（"rc"）は、生成が成功した後に runner の mark_success が新しい Agent に設定する（A4）。
def transfer_agent_state(old_agent: Agent, agent: Agent) -> None:
    agent.set_shelter_occupancy_rate_dict(copy.deepcopy(old_agent.get_shelter_occupancy_rate_dict()))

    agent.set_created_time(copy.deepcopy(old_agent.get_created_time()))
    agent.set_created_time_flg(copy.deepcopy(old_agent.get_created_time_flg()))
    agent.set_congestion_duration(copy.deepcopy(old_agent.get_congestion_duration()))
    agent.set_encounted_congestion_time(copy.deepcopy(old_agent.get_encounted_congestion_time()))
    agent.set_encounted_congestion_flg(copy.deepcopy(old_agent.get_encounted_congestion_flg()))

    agent.set_obtain_info_time(copy.deepcopy(old_agent.get_obtain_info_time()))
    agent.set_tsunami_info_obtained_time(copy.deepcopy(old_agent.get_tsunami_info_obtained_time()))
    agent.set_route_congestion_info_obtained_time(copy.deepcopy(old_agent.get_route_congestion_info_obtained_time()))
    agent.set_shelter_full_info_obtained_time(copy.deepcopy(old_agent.get_shelter_full_info_obtained_time()))
    agent.set_tsunami_info_obtained_flg(copy.deepcopy(old_agent.get_tsunami_info_obtained_flg()))
    agent.set_route_congestion_info_obtained_flg(copy.deepcopy(old_agent.get_route_congestion_info_obtained_flg()))
    agent.set_shelter_full_info_obtained_flg(copy.deepcopy(old_agent.get_shelter_full_info_obtained_flg()))

    agent.set_base_motivation_value_by_elapsed_time_dict(copy.deepcopy(old_agent.get_base_motivation_value_by_elapsed_time_dict()))
    agent.set_tsunami_precursor_normalcy_value_by_elapsed_time_dict(copy.deepcopy(old_agent.get_tsunami_precursor_normalcy_value_by_elapsed_time_dict()))
    agent.set_route_congestion_normalcy_value_by_elapsed_time_dict(copy.deepcopy(old_agent.get_route_congestion_normalcy_value_by_elapsed_time_dict()))
    agent.set_shelter_full_normalcy_value_by_elapsed_time_dict(copy.deepcopy(old_agent.get_shelter_full_normalcy_value_by_elapsed_time_dict()))
    agent.set_calculated_motivation_value(copy.deepcopy(old_agent.get_calculated_motivation_value()))

    agent.set_x_elapsed_time_for_lane_change_list(copy.deepcopy(old_agent.get_x_elapsed_time_for_lane_change_list()))
    agent.set_lane_change_xy_dict(copy.deepcopy(old_agent.get_lane_change_xy_dict()))
    agent.set_normalcy_lane_change_motivation_flg(copy.deepcopy(old_agent.get_normalcy_lane_change_motivation_flg()))
    agent.set_lane_minimum_motivation_value_flg(copy.deepcopy(old_agent.get_lane_minimum_motivation_value_flg()))
    agent.set_acceleration_flag(copy.deepcopy(old_agent.get_acceleration_flag()))

    agent.set_shelter_flg(copy.deepcopy(old_agent.get_shelter_flg()))
    agent.set_shelter_changed_flg(True)
    agent.set_shelter_full_flg(copy.deepcopy(old_agent.get_shelter_full_flg()))
    agent.set_arrival_shelter_flg(copy.deepcopy(old_agent.get_arrival_shelter_flg()))
    agent.set_agent_action_name(copy.deepcopy(old_agent.get_agent_action_name()))
    agent.set_evacuation_route_changed_flg(copy.deepcopy(old_agent.get_evacuation_route_changed_flg()))
    agent.set_wrong_way_driving_flg(copy.deepcopy(old_agent.get_wrong_way_driving_flg()))
    agent.set_vehicle_abandoned_flg(copy.deepcopy(old_agent.get_vehicle_abandoned_flg()))
    agent.set_avoiding_abandoned_vehicle_flg(copy.deepcopy(old_agent.get_avoiding_abandoned_vehicle_flg()))
    agent.set_failed_vehicle_abandonment_flg(copy.deepcopy(old_agent.get_failed_vehicle_abandonment_flg()))

    agent.set_vehicle_abandoned_time(copy.deepcopy(old_agent.get_vehicle_abandoned_time()))
    agent.set_target_abandoned_vehID(copy.deepcopy(old_agent.get_target_abandoned_vehID()))
    agent.set_reserved_vehicle_abandonment_edgeID(copy.deepcopy(old_agent.get_reserved_vehicle_abandonment_edgeID()))
    agent.set_route_change_uturn_flg(True)
    agent.zsn_full_times = dict(old_agent.zsn_full_times)
    agent.zsn_self_observed_full = set(old_agent.zsn_self_observed_full)
    agent.zsn_driver_type = getattr(old_agent, "zsn_driver_type", "")  # ZSN2027: 出力用の型


# ZSN2027 (A5): U ターンで作り直す車両に引き継ぐ VehicleInfo の項目。
# DICOMO2026 実装は通信可否（_vehicle_comm_enabled_flag）を引き継がず、既定値 True に戻っていた。
# jip_rev の round 通信では情報は _information_records にあるため、レコードごと引き継ぐ。
# 引き継がないもの: 車両 ID・目的地（新しい値）、生成時刻（U ターン時刻）、到着・駐車などの走行状態。
TRANSFERRED_VEHICLE_INFO_FIELDS = (
    "_vehicle_comm_enabled_flag",
    "_information_records",
    "_shelter_congestion_info",
    "_tsunami_precursor_info",
    "_avg_evac_time_by_route_from_shelter",
    "_avg_evac_time_by_route_by_recive_time",
    "_approach_edge_dict",
    "_edgeIDs_within_junction_to_shelter_dict",
)


def transfer_vehicle_info_state(old_info: VehicleInfo, new_info: VehicleInfo) -> None:
    for field in TRANSFERRED_VEHICLE_INFO_FIELDS:
        setattr(new_info, field, copy.deepcopy(getattr(old_info, field)))


def generate_new_veh_based_on_route_time(
    target_vehID: str,
    NEW_VEHICLE_COUNT: int,
    agent_list: list,
    vehInfo_list: list,
    vehInfo_by_target_vehID: VehicleInfo,
    agent_by_target_vehID: Agent,
    from_edgeID: str,
    new_shelterID: str,
    to_edgeID: str,
    color_mode: int,
    agent_by_vehID_dict: dict,
    vehInfo_by_vehID_dict: dict,
):
    """
    経路時間ベースで決定済みの from_edgeID / new_shelterID / to_edgeID に従い、
    既存車両 target_vehID を新しい避難地へ向かう車両に置き換える。

    ZSN2027: 戻り値は (NEW_VEHICLE_COUNT, 新しい車両 ID または None)（A4）。
    引き継ぎは transfer_agent_state / transfer_vehicle_info_state にまとめた（A5）。
    """
    if from_edgeID == "" and new_shelterID == "" and to_edgeID == "":
        return NEW_VEHICLE_COUNT, None
    via_edgeIDs_with_intial_end_edge: list = list(traci.simulation.findRoute(from_edgeID, to_edgeID).edges)

    if via_edgeIDs_with_intial_end_edge is None or len(via_edgeIDs_with_intial_end_edge) == 0:
        # print(f"target_vehID: {target_vehID} from_edgeID: {from_edgeID}, to_edgeID: {to_edgeID} viaa_edgeIDs_with_intial_end_edge: {via_edgeIDs_with_intial_end_edge}")
        via_edgeIDs_with_intial_end_edge = list(
            traci.simulation.findRoute(get_opposite_edgeID_by_edgeID(from_edgeID), to_edgeID).edges
        )

        if via_edgeIDs_with_intial_end_edge is None or len(via_edgeIDs_with_intial_end_edge) == 0:
            dprint(f"避難経路が存在しません from: {from_edgeID} to: {to_edgeID}")
            return NEW_VEHICLE_COUNT, None
    vehID_num = target_vehID.split("_")[3]
    new_veh_ID: str = "{}_{}_{}_{}".format("newveh", new_shelterID, vehID_num, NEW_VEHICLE_COUNT)
    deparet_time: float = traci.simulation.getTime()

    agent_by_target_vehID.set_shelter_changed_flg(True)
    updated_candidate_shelter = agent_by_target_vehID.get_candidate_shelter()
    old_vehID = agent_by_target_vehID.get_vehID()

    agent: Agent = Agent(
        vehID=new_veh_ID,
        target_shelter=new_shelterID,
        route_change_threshold=copy.deepcopy(agent_by_target_vehID.get_route_change_threshold()),
        wrong_way_driving_threshold=copy.deepcopy(agent_by_target_vehID.get_wrong_way_driving_threshold()),
        wrong_way_driving_min_motivation_value=copy.deepcopy(agent_by_target_vehID.get_wrong_way_driving_min_motivation_value()),
        vehicle_abandoned_threshold=copy.deepcopy(agent_by_target_vehID.get_vehicle_abandoned_threshold()),
        normalcy_value_about_tsunami_precursor_info=copy.deepcopy(agent_by_target_vehID.get_normalcy_value_about_tsunami_precursor_info()),
        normalcy_value_about_route_congestion_info=copy.deepcopy(agent_by_target_vehID.get_normalcy_value_about_route_congestion_info()),
        normalcy_value_about_shelter_full_info=copy.deepcopy(agent_by_target_vehID.get_normalcy_value_about_shelter_full_info()),
        majority_value_increase=copy.deepcopy(agent_by_target_vehID.get_majority_value_increase()),
        majority_value_decrease=copy.deepcopy(agent_by_target_vehID.get_majority_value_decrease()),
        shelter_occupancy_rate_threshold=copy.deepcopy(agent_by_target_vehID.get_shelter_occupancy_rate_threshold()),
    )

    agent.set_near_edgeID_by_target_shelter(to_edgeID)
    agent.set_candidate_edge_by_shelterID(copy.deepcopy(updated_candidate_shelter))
    agent.init_set_candidate_near_shelter(shelter_edge_by_IDs=copy.deepcopy(updated_candidate_shelter))
    transfer_agent_state(agent_by_target_vehID, agent)

    agent_list[:] = [a for a in agent_list if a.get_vehID() != old_vehID]
    agent_by_vehID_dict.pop(old_vehID, None)
    agent_by_vehID_dict[new_veh_ID] = agent
    agent_list.append(agent)

    new_vehInfo_by_target_vehID: VehicleInfo = VehicleInfo(
        vehID=new_veh_ID,
        target_shelter=new_shelterID,
        edgeID_connect_target_shelter=to_edgeID,
        create_time=deparet_time,
    )

    transfer_vehicle_info_state(vehInfo_by_target_vehID, new_vehInfo_by_target_vehID)  # A5

    vehInfo_list[:] = [
        v for v in vehInfo_list
        if v.get_vehID() != old_vehID
    ]
    vehInfo_list.append(new_vehInfo_by_target_vehID)
    vehInfo_by_vehID_dict.pop(old_vehID, None)
    vehInfo_by_vehID_dict[new_veh_ID] = new_vehInfo_by_target_vehID

    vehInfo_by_target_vehID.set_agent_changed_flag(True)

    edge_position = traci.vehicle.getLanePosition(target_vehID)
    current_laneID = traci.vehicle.getLaneID(target_vehID)
    current_edgeID_len = traci.lane.getLength(current_laneID)
    current_edge_for_position = current_laneID.rsplit("_", 1)[0]

    # ZSN2027 (2026-12-27, 著者の決定): 反対方向の edge の「真向かい」（物理的に同じ地点の反対車線）に作り直す。
    # DICOMO2026 / jip_rev は「元の lane の長さ − 位置 − 10 m」（反対方向の edge の長さを使わず、10 m ずらしていた）。
    first_edge = via_edgeIDs_with_intial_end_edge[0]
    first_edge_len = traci.lane.getLength(f"{first_edge}_0")
    depart_position, placement = uturn_depart_position(
        current_edge=current_edge_for_position,
        current_edge_length=current_edgeID_len,
        position_on_current_edge=edge_position,
        new_first_edge=first_edge,
        new_first_edge_length=first_edge_len,
        opposite_of_current=get_opposite_edgeID_by_edgeID(current_edge_for_position),
    )
    LAST_UTURN_PLACEMENT.clear()
    LAST_UTURN_PLACEMENT.update(placement=placement, depart_position=depart_position, first_edge=first_edge)

    traci.vehicle.remove(target_vehID)

    new_route_ID: str = "{}_{}_{}".format("newroute", new_shelterID, NEW_VEHICLE_COUNT)

    traci.route.add(routeID=new_route_ID, edges=via_edgeIDs_with_intial_end_edge)

    traci.vehicle.add(
        vehID=new_veh_ID,
        routeID=new_route_ID,
        depart=deparet_time,
        departPos=depart_position,
        typeID=_vehicle_type_id(),
    )

    traci.vehicle.setParkingAreaStop(
        vehID=new_veh_ID,
        stopID=new_shelterID,
        duration=100000,
    )

    NEW_VEHICLE_COUNT += 1
    return NEW_VEHICLE_COUNT, new_veh_ID  # ZSN2027 (A4): 新しい車両 ID も返す


def generate_new_veh(
    target_vehID: str,
    NEW_VEHICLE_COUNT: int,
    agent_list: list,
    vehInfo_list: list,
    vehInfo_by_target_vehID: VehicleInfo,
    agent_by_target_vehID: Agent,
    shelter_list: list,
    connected_edges_list: list,
    LATE_AGENT_THRESHOLD_LIST: list,
    lane_change_mode: int,
):
    """
    既存車両 target_vehID を基点に、候補避難地のうち新たな避難地へ向かう
    新規車両を生成して置き換える。

    既存 utilities.py の generate_new_veh の挙動を維持する。
    """
    # === 現在位置と対向情報の取得 ===
    current_edgeID = traci.vehicle.getRoadID(target_vehID)
    opposite_edgeID = get_opposite_edgeID_by_edgeID(current_edgeID)

    # 同一路線判定（対向が同じなら生成不要）
    if current_edgeID == opposite_edgeID:
        return NEW_VEHICLE_COUNT

    # 候補地満杯チェック（全候補が満杯なら生成しない）
    if is_candidate_shelter_full(
        agent_by_target_vehID,
        vehInfo_by_target_vehID,
    ):
        return NEW_VEHICLE_COUNT

    # === 新しい避難地・経路端点を決定 ===
    from_edgeID, new_shelterID, to_edgeID = (
        get_new_shelterID_and_near_edgeID_by_vehID_based_on_distance(
            current_edgeID=current_edgeID,
            opposite_edgeID=opposite_edgeID,
            agent_by_target_vehID=agent_by_target_vehID,
            connected_edges_list=connected_edges_list,
        )
    )

    # 避難経路が存在しない場合は生成しない
    if from_edgeID == "" and new_shelterID == "" and to_edgeID == "":
        return NEW_VEHICLE_COUNT

    # === 経路探索（from → to） ===
    via_edgeIDs_with_intial_end_edge: list = list(
        traci.simulation.findRoute(from_edgeID, to_edgeID).edges
    )

    # === 新車両ID・時刻などの準備 ===
    vehID_num = target_vehID.split("_")[3]

    new_veh_ID: str = "{}_{}_{}_{}".format(
        "newveh",
        new_shelterID,
        vehID_num,
        NEW_VEHICLE_COUNT,
    )

    deparet_time: float = traci.simulation.getTime()

    # === 既存Agentの状態更新 & 新Agent生成 ===
    agent_by_target_vehID.set_shelter_changed_flg(True)

    # TODO: 満杯情報を受け取った後は、当該避難地を候補から削除するロジックを入れる
    updated_candidate_shelter = agent_by_target_vehID.get_candidate_shelter()

    agent: Agent = Agent(
        vehID=new_veh_ID,
        target_shelter=new_shelterID,
        tunning_threshold=copy.deepcopy(
            agent_by_target_vehID.get_tunning_threshold()
        ),
        route_change_threshold=copy.deepcopy(
            agent_by_target_vehID.get_route_change_threshold()
        ),
        lane_change_init_threshold=copy.deepcopy(
            agent_by_target_vehID.get_lane_change_decision_threshold()
        ),
        normalcy_motivation_increase=copy.deepcopy(
            agent_by_target_vehID.get_motivation_increase_from_info_receive()
        ),
        motivation_decrease_due_to_inactive_neighbors=copy.deepcopy(
            agent_by_target_vehID.get_motivation_decrease_due_to_inactive_neighbors()
        ),
        motivation_increase_due_to_following_neighbors=copy.deepcopy(
            agent_by_target_vehID.get_motivation_increase_due_to_following_neighbors()
        ),
        lane_minimum_motivation_value=copy.deepcopy(
            agent_by_target_vehID.get_minimum_motivation_value()
        ),
        shelter_occupancy_rate_threshold=copy.deepcopy(
            agent_by_target_vehID.get_shelter_occupancy_rate_threshold()
        ),
    )

    agent.set_near_edgeID_by_target_shelter(
        copy.deepcopy(agent_by_target_vehID.get_near_edgeID_by_target_shelter())
    )
    agent.set_candidate_edge_by_shelterID(updated_candidate_shelter)
    agent.init_set_candidate_near_shelter(
        shelter_edge_by_IDs=updated_candidate_shelter
    )

    agent.set_x_elapsed_time_for_lane_change_list(
        copy.deepcopy(agent_by_target_vehID.get_x_elapsed_time_for_lane_change_list())
    )
    agent.set_y_motivation_value_for_lane_change_list(
        copy.deepcopy(agent_by_target_vehID.get_y_motivation_value_for_lane_change_list())
    )
    agent.set_lane_change_xy_dict(
        copy.deepcopy(agent_by_target_vehID.get_lane_change_xy_dict())
    )

    agent.set_motivation_decrease_due_to_inactive_neighbors(
        copy.deepcopy(
            agent_by_target_vehID.get_motivation_decrease_due_to_inactive_neighbors()
        )
    )
    agent.set_motivation_increase_due_to_following_neighbors(
        copy.deepcopy(
            agent_by_target_vehID.get_motivation_increase_due_to_following_neighbors()
        )
    )
    agent.set_calculated_motivation_value(
        copy.deepcopy(agent_by_target_vehID.get_calculated_motivation_value())
    )

    agent_list.append(agent)

    # === VehicleInfo を継承して新規作成 ===
    new_vehInfo_by_target_vehID: VehicleInfo = VehicleInfo(
        vehID=new_veh_ID,
        target_shelter=new_shelterID,
        edgeID_connect_target_shelter=to_edgeID,
        create_time=deparet_time,
    )

    new_vehInfo_by_target_vehID.set_shelter_congestion_info(
        copy.deepcopy(vehInfo_by_target_vehID.get_shelter_congestion_info())
    )
    new_vehInfo_by_target_vehID.set_avg_evac_time_by_route_by_recive_time(
        copy.deepcopy(
            vehInfo_by_target_vehID.get_avg_evac_time_by_route_by_recive_time()
        )
    )
    new_vehInfo_by_target_vehID.set_tsunami_precursor_info(
        copy.deepcopy(vehInfo_by_target_vehID.get_tsunami_precursor_info())
    )

    vehInfo_list.append(new_vehInfo_by_target_vehID)

    # === 置換のための出発位置計算 ===
    edge_position = traci.vehicle.getLanePosition(target_vehID)
    current_laneID = traci.vehicle.getLaneID(target_vehID)
    current_lane_len = traci.lane.getLength(current_laneID)

    if current_lane_len > 100:
        depart_position = 200 - edge_position
    else:
        depart_position = 100 - edge_position

    # === 旧車両を削除し、新車両を追加 ===
    traci.vehicle.remove(target_vehID)

    new_route_ID: str = "{}_{}_{}".format(
        "newroute",
        new_shelterID,
        NEW_VEHICLE_COUNT,
    )

    traci.route.add(
        routeID=new_route_ID,
        edges=via_edgeIDs_with_intial_end_edge,
    )

    traci.vehicle.add(
        vehID=new_veh_ID,
        routeID=new_route_ID,
        depart=deparet_time,
        departPos=depart_position,
    )

    traci.vehicle.setParkingAreaStop(
        vehID=new_veh_ID,
        stopID=new_shelterID,
        duration=100000,
    )

    init_driver_behavior(
        vehIDs=[new_veh_ID],
        lane_change_mode=lane_change_mode,
    )

    # === カウンタ更新 ===
    NEW_VEHICLE_COUNT += 1

    return NEW_VEHICLE_COUNT


def parse_route_id(routeID: str) -> tuple[str, str, int]:
    """
    routeID format:
        fromEdge_toEdge_routeIndex

    example:
        E0_E16_0
        E0_E13_1
    """
    parts = routeID.split("_")

    if len(parts) != 3:
        raise ValueError(
            f"Invalid routeID format: {routeID}. "
            "Expected format is fromEdge_toEdge_routeIndex, e.g., E0_E16_0"
        )

    from_edgeID, to_edgeID, route_index_str = parts

    if not from_edgeID or not to_edgeID:
        raise ValueError(f"Invalid routeID format: {routeID}")

    try:
        route_index = int(route_index_str)
    except ValueError:
        raise ValueError(
            f"Invalid route index in routeID={routeID}. "
            f"route_index must be int, got {route_index_str}"
        )

    if route_index < 0:
        raise ValueError(
            f"Invalid route index in routeID={routeID}. "
            f"route_index must be non-negative."
        )

    return from_edgeID, to_edgeID, route_index


def validate_route_choice_rates(
    route_choice_rate_by_routeID: dict[str, float],
    available_routeIDs: list[str],
) -> None:
    if not route_choice_rate_by_routeID:
        raise ValueError("route_choice_rate_by_routeID is empty.")

    for routeID, rate in route_choice_rate_by_routeID.items():
        parse_route_id(routeID)

        if rate < 0:
            raise ValueError(
                f"Invalid route choice rate for routeID={routeID}: {rate}. "
                "Rate must be non-negative."
            )

    rate_sum = sum(route_choice_rate_by_routeID.values())

    if not math.isclose(rate_sum, 1.0, rel_tol=0.0, abs_tol=1e-9):
        raise ValueError(
            f"sum(route_choice_rate_by_routeID.values()) must be 1.0, "
            f"but got {rate_sum}. "
            f"route_choice_rate_by_routeID={route_choice_rate_by_routeID}"
        )

    available_routeID_set = set(available_routeIDs)
    missing_routeIDs = [
        routeID
        for routeID in route_choice_rate_by_routeID.keys()
        if routeID not in available_routeID_set
    ]

    if missing_routeIDs:
        raise ValueError(
            "Some route IDs in route_choice_rate_by_routeID are not found in SUMO routes. "
            f"missing_routeIDs={missing_routeIDs}, "
            f"available_routeIDs={available_routeIDs}"
        )


def allocate_vehicle_counts_by_route(
    total_vehicle_count: int,
    route_choice_rate_by_routeID: dict[str, float],
) -> dict[str, int]:
    """
    確率から route ID ごとの生成台数を決定する。

    方針:
    1. total * rate の床関数で一旦割り当て
    2. 残り台数を小数部分が大きい route から順に +1
    3. 合計が必ず total_vehicle_count になるようにする
    """
    if total_vehicle_count < 0:
        raise ValueError(f"total_vehicle_count must be >= 0, got {total_vehicle_count}")

    raw_count_by_routeID: dict[str, Decimal] = {}
    floor_count_by_routeID: dict[str, int] = {}
    fractional_part_by_routeID: dict[str, Decimal] = {}

    total_decimal = Decimal(str(total_vehicle_count))

    for routeID, rate in route_choice_rate_by_routeID.items():
        raw_count = total_decimal * Decimal(str(rate))
        floor_count = int(raw_count.to_integral_value(rounding=ROUND_FLOOR))

        raw_count_by_routeID[routeID] = raw_count
        floor_count_by_routeID[routeID] = floor_count
        fractional_part_by_routeID[routeID] = raw_count - Decimal(floor_count)

    assigned_count = sum(floor_count_by_routeID.values())
    remaining_count = total_vehicle_count - assigned_count

    if remaining_count < 0:
        raise ValueError(
            f"Vehicle allocation failed. assigned_count={assigned_count}, "
            f"total_vehicle_count={total_vehicle_count}"
        )

    # 小数部分が大きい順に余りを配分する。
    # 小数部分が同じ場合は routeID の昇順にして再現性を保つ。
    routeIDs_sorted_by_fraction = sorted(
        route_choice_rate_by_routeID.keys(),
        key=lambda routeID: (-fractional_part_by_routeID[routeID], routeID)
    )

    route_vehicle_count_by_routeID = dict(floor_count_by_routeID)

    for routeID in routeIDs_sorted_by_fraction[:remaining_count]:
        route_vehicle_count_by_routeID[routeID] += 1

    final_total = sum(route_vehicle_count_by_routeID.values())

    if final_total != total_vehicle_count:
        raise ValueError(
            f"Vehicle allocation total mismatch. "
            f"final_total={final_total}, total_vehicle_count={total_vehicle_count}, "
            f"route_vehicle_count_by_routeID={route_vehicle_count_by_routeID}"
        )

    return route_vehicle_count_by_routeID


def build_assigned_routeID_list(
    route_vehicle_count_by_routeID: dict[str, int],
    seed: int | None = None,
) -> list[str]:
    assigned_routeID_list: list[str] = []

    for routeID, count in route_vehicle_count_by_routeID.items():
        if count < 0:
            raise ValueError(f"Vehicle count must be non-negative: {routeID}={count}")

        assigned_routeID_list.extend([routeID] * count)

    rng = random.Random(seed)
    rng.shuffle(assigned_routeID_list)

    return assigned_routeID_list
