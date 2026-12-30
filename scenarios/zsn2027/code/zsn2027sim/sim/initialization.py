# Copied from evacsim/sim/initialization.py at commit 66bdda9 for scenarios/zsn2027 (Phase 1). Changes: scenarios/zsn2027/CODE_ORIGIN.md
# =========================
# Simulation initialization helpers
# =========================
#
# 注意:
# このモジュールは TraCI に依存する。
# 車両の初期設定、VehicleInfo 初期化、Agent 初期化などを扱う。
#
# まずは低リスクな init_driver_behavior と init_vehicleInfo_list_base を切り出す。
# init_agent_list は乱数・パラメータ数が多いため、次ステップで慎重に移行する。

from __future__ import annotations

import random

import numpy as np

from typing import TYPE_CHECKING

from zsn2027sim.sim.sumo_env import ensure_sumo_tools_on_path

ensure_sumo_tools_on_path()

import traci

from zsn2027sim.agents.Agent import Agent
from zsn2027sim.agents.VehicleInfo import VehicleInfo
from zsn2027sim.utils.random_utils import random_true
from zsn2027sim.core.behavior_model import truncated_normal_from_z

if TYPE_CHECKING:
    from zsn2027sim.agents.Shelter import Shelter


def init_driver_behavior(
    vehIDs: list,
    lane_change_mode: int,
):
    """
    車両の laneChangeMode を設定する。

    既存 utilities.py の init_driver_behavior の挙動を維持する。
    """
    for vehID in vehIDs:
        traci.vehicle.setLaneChangeMode(vehID, lane_change_mode)


def init_vehicleInfo_list_base(
    vehIDs: list,
    shelter_list: list,
    v2v_capable_vehicle_rate: float,
    equipment_draws: dict,
):
    """
    VehicleInfo の初期リストを作成する。

    ZSN2027 (B1): 通信可否は equipment stream の一様乱数 u_i（車両ごとに1個、生成順）で決める。
    u_i < v2v_capable_vehicle_rate なら通信可。同じ seed なら搭載車の集合は p について入れ子になる。
    （DICOMO2026 実装は Python の random.random() を車両ごとに呼んでいた。）
    """
    vehInfo_list = []

    for vehID in vehIDs:
        part_vehID = vehID.split("_")[1] + "_" + vehID.split("_")[2]

        target_shelter = next(
            (
                shelter
                for shelter in shelter_list
                if shelter.get_shelterID() == part_vehID
            ),
            None,
        )

        if target_shelter is None:
            raise ValueError(f"no shelter for vehicle {vehID}")  # DICOMO2026 実装は黙って飛ばしていた

        vehicleInfo = VehicleInfo(
            vehID=vehID,
            target_shelter=target_shelter.get_shelterID(),
            edgeID_connect_target_shelter=target_shelter.get_near_edgeID(),
            create_time=traci.simulation.getTime(),
        )

        for shelter in shelter_list:
            vehicleInfo.init_set_congestion_level_by_shelter(
                shelter.get_shelterID(),
                0,
                traci.simulation.getTime(),
            )

        vehicleInfo.init_set_avg_evac_time_by_route_by_recive_time()
        vehicleInfo.init_set_tsunami_precursor_info()

        vehicleInfo.set_vehicle_comm_enabled_flag(
            bool(equipment_draws[vehID] < v2v_capable_vehicle_rate)
        )

        vehInfo_list.append(vehicleInfo)

    return vehInfo_list


# 属性の抽選順（運転者ごとに、型によらず同じ順・同じ個数を引く）
ATTRIBUTE_DRAW_ORDER = ("theta_rc", "theta_ww", "theta_va", "w_tsu", "w_jam", "w_full", "U", "D")


def draw_agent_attributes(attr_spec: dict, value_rng, truncation: dict | None = None) -> dict:
    """
    1人分の属性を引く。attr_spec は config の attributes.active / attributes.cautious。

    ZSN2027 (Phase 2):
      - A1: すべて N(mean, sd²)。DICOMO2026 実装の U・D は np.random.normal(mean − sd, mean + sd) だった。
      - D2: truncation["applies_to"] の属性（既定 U・D・w）は、下限 truncation["lower"]（既定 0）で切断した正規分布。
        逆関数法で z を写すので、乱数の個数と順番は切断の有無によらない。
      - 乱数は value_rng（attribute_value stream）から、属性ごとに標準正規乱数を 1 個ずつ、決まった順に引く
        （型や R によらず同じ z を使う = 共通乱数）。
    """
    truncation = truncation or {"lower": None, "applies_to": []}
    values = {}
    for name in ATTRIBUTE_DRAW_ORDER:
        mean = float(attr_spec[name]["mean"])
        sd = float(attr_spec[name]["sd"])
        z = float(value_rng.standard_normal())
        lower = truncation["lower"] if name in truncation["applies_to"] else None
        values[name] = truncated_normal_from_z(z, mean, sd, lower)
    return values


def init_agent_list(
    vehIDs: list,
    edgeID_by_shelterID: dict,
    active_rate: float,
    attributes_config: dict,
    type_draws: dict,
    value_rng,
    truncation: dict | None = None,
):
    """
    Agent の初期リストを作成する。

    ZSN2027 (B1):
      - 積極的（active）か否かは attribute_type stream の一様乱数 u_i で決める（u_i < R なら active）。
        同じ seed なら active の集合は R について入れ子になる（R=0.1 ⊂ 0.5 ⊂ 0.9）。
      - 属性値は attribute_value stream から、型によらず同じ順・同じ個数を引く。
      - DICOMO2026 実装が引いていた未使用の属性
        （wrong_way_driving_min_motivation_value、shelter_occupancy_rate_threshold）は引かない（B23）。
        Agent のコンストラクタには NaN を渡す（使われていないことを明示する）。
    """
    agent_list = []
    nan = float("nan")

    for vehID in vehIDs:
        target_shelter = vehID.split("_")[1] + "_" + vehID.split("_")[2]
        is_active = bool(type_draws[vehID] < active_rate)
        values = draw_agent_attributes(
            attributes_config["active" if is_active else "cautious"], value_rng, truncation
        )
        agent: Agent = Agent(
            vehID=vehID,
            target_shelter=target_shelter,
            route_change_threshold=values["theta_rc"],
            wrong_way_driving_threshold=values["theta_ww"],
            wrong_way_driving_min_motivation_value=nan,
            vehicle_abandoned_threshold=values["theta_va"],
            normalcy_value_about_tsunami_precursor_info=values["w_tsu"],
            normalcy_value_about_route_congestion_info=values["w_jam"],
            normalcy_value_about_shelter_full_info=values["w_full"],
            majority_value_increase=values["U"],
            majority_value_decrease=values["D"],
            shelter_occupancy_rate_threshold=nan,
        )
        agent.zsn_driver_type = "active" if is_active else "cautious"

        agent.set_near_edgeID_by_target_shelter(
            edgeID_by_shelterID[target_shelter]
        )
        agent.init_set_candidate_near_shelter(
            shelter_edge_by_IDs=edgeID_by_shelterID
        )
        agent.init_set_shelter_occupancy_rate_dict()
        agent.set_candidate_edge_by_shelterID(edgeID_by_shelterID)

        agent_list.append(agent)

    return agent_list


def init_vehicleInfo_list(vehIDs: list, shelter_list: list, approach_edgeIDs_by_start_edgeID: dict, edgeIDs_within_junction_to_shelter_dict: dict, v2v_capable_vehicle_rate: float):
    vehInfo_list = []
    for vehID in vehIDs:
        part_vehID = vehID.split("_")[1] + "_" + vehID.split("_")[2]
        target_shelter = next((shelter for shelter in shelter_list if shelter.get_shelterID() == part_vehID), None)
        if target_shelter is None:
            continue  # 対応する避難所がない場合はスキップ
        vehicleInfo = VehicleInfo(
                            vehID=vehID,
                            target_shelter=target_shelter.get_shelterID(),
                            edgeID_connect_target_shelter=target_shelter.get_near_edgeID(),
                            create_time=traci.simulation.getTime()
                            )
        [vehicleInfo.init_set_congestion_level_by_shelter(shelter.get_shelterID(), 0, traci.simulation.getTime()) for shelter in shelter_list]
        [vehicleInfo.init_set_avg_evac_time_by_route_by_recive_time()]
        [vehicleInfo.init_set_tsunami_precursor_info()]
        [vehicleInfo.set_approach_edge_dict(approach_edgeIDs_by_start_edgeID)]
        [vehicleInfo.set_edgeIDs_within_junction_to_shelter_dict(edgeIDs_within_junction_to_shelter_dict)]
        vehInfo_list.append(vehicleInfo)
    # 引数のv2v機能を有する車両の割合に応じて、フラグを設定する（初期は全車両True）
    for vehInfo in vehInfo_list:
        if not random_true(v2v_capable_vehicle_rate):
            vehInfo.set_vehicle_comm_enabled_flag(False)
    return vehInfo_list
