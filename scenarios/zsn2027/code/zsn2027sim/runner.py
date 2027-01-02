"""ZSN2027 runner.

Copied from scenarios/dicomo2026/map_one/simulation/runner_simulator.py at commit 66bdda9.
The communication and route-change parts are ported from jip_rev
scenarios/jip_rev/code/scenarios/JIP/1-1-2/simulation/runner_simulator.py at commit 35f9c7e
(process_communication_round, _build_candidate_neighbors, the route-change executors in sim/route_change.py).

Phase 1 (A15, B1–B5, B22–B24): config, seeds, vType, demand, reproducibility record.
Phase 3 (A2, A3, A4, A5, A9–A12, B6–B16, B19, B21): information propagation and route decisions.
Phase 2 (A1, A6, A7, A8, A16 (Q2), A17, B17, B18, B20, C1, D2, D3, D14/N1, D15 (案C), N3): driver behaviour;
the model equations are in core/behavior_model.py (no TraCI). See scenarios/zsn2027/CHANGES_FROM_DICOMO2026.md.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
import sys
from collections import Counter
from pathlib import Path

from zsn2027sim.sim.sumo_env import ensure_sumo_tools_on_path

ensure_sumo_tools_on_path()

from sumolib import checkBinary  # noqa: E402
import traci  # noqa: E402
import numpy as np  # noqa: E402

from zsn2027sim import diagnostics as diag  # noqa: E402
from zsn2027sim import provenance  # noqa: E402
from zsn2027sim.config import load_config  # noqa: E402
from zsn2027sim.seeds import all_stream_seeds, make_rng, sumo_seed  # noqa: E402

from zsn2027sim.agents.Agent import Agent  # noqa: E402
from zsn2027sim.agents.Shelter import Shelter  # noqa: E402
from zsn2027sim.agents import VehicleInfo as _vehicle_info_module  # noqa: E402
from zsn2027sim.agents.VehicleInfo import VehicleInfo  # noqa: E402

from zsn2027sim.sim.traci_cache import (  # noqa: E402
    create_step_cache,
    get_vehicle_position_cached,
    get_vehicle_road_id_cached,
)
from zsn2027sim.utils.lookup import (  # noqa: E402
    find_shelter_by_edgeID_connect_target_shelter,
    find_shelterID_by_edgeID_by_shelterID,
)
from zsn2027sim.sim import arrival as _arrival  # noqa: E402
from zsn2027sim.sim.arrival import (  # noqa: E402
    handle_arrival,
    handle_arrival_for_pedestrian,
    extract_vehicle_id,
)
from zsn2027sim.maps.edge_utils import (  # noqa: E402
    is_pre_edgeID_near_shelter,
    get_opposite_edgeID_by_edgeID,
)
from zsn2027sim.sim.congestion import (  # noqa: E402
    get_local_density,
    is_vehID_in_congested_edge,
    configure_congestion_detection,
    configure_density_normalizer,
)
from zsn2027sim.sim import traffic_state as _traffic_state  # noqa: E402
from zsn2027sim.sim.traffic_state import apply_gap_density_speed_control  # noqa: E402
from zsn2027sim.sim import abandonment as _abandonment  # noqa: E402
from zsn2027sim.sim.abandonment import vehicle_abandant_behavior  # noqa: E402
from zsn2027sim.sim.routing_distance import calculate_remaining_route_distance  # noqa: E402
from zsn2027sim.utils.route_utils import get_remaining_edges  # noqa: E402
from zsn2027sim.sim.neighbors import get_around_vehIDs  # noqa: E402
from zsn2027sim.sim.communication import (  # noqa: E402
    CommunicationMode,
    execute_v2v_communication_round_traci,
    v2shelter_communication,
)
from zsn2027sim.sim import routing as _routing  # noqa: E402
from zsn2027sim.sim.routing import (  # noqa: E402
    evaluate_route_maneuver_decision,
    find_alternative_shelter_choice,
    update_target_after_forward_change,
)
from zsn2027sim.sim.route_change import RouteChangeManager  # noqa: E402
from zsn2027sim.core import motivation as _motivation  # noqa: E402
from zsn2027sim.core.motivation import set_motivation_curve_dicts_to_agents  # noqa: E402
from zsn2027sim.core.behavior_model import (  # noqa: E402
    ACTIONS,
    CrossingTracker,
    choose_and_execute,
    count_observed,
    information_term,
    majority_term,
    motivations,
    table_value,
)
from zsn2027sim.sim import observation as _observation  # noqa: E402
from zsn2027sim.sim import road_scan as _road_scan  # noqa: E402
from zsn2027sim.sim import shoulder as _shoulder  # noqa: E402
from zsn2027sim.sim.nearest_shelter import has_table_to, nearest_executable_candidate  # noqa: E402
from zsn2027sim.sim import sections as _sections  # noqa: E402
from zsn2027sim.sim.jam_state import WindowCongestion  # noqa: E402
from zsn2027sim.metrics import evacuation_time as _evacuation_time  # noqa: E402
from zsn2027sim.metrics.evacuation_time import calculate_avg_evac_time_by_route  # noqa: E402
from zsn2027sim.maps.map_loader import init_shelter, init_custome_edge  # noqa: E402
from zsn2027sim.io.json_io import import_start_end_edgeIDs_from_json  # noqa: E402
from zsn2027sim.utils.random_utils import choose_edge_with_rng  # noqa: E402
from zsn2027sim.sim import vehicle_generation as _vehicle_generation  # noqa: E402
from zsn2027sim.sim.vehicle_generation import generate_simple_init_vehID  # noqa: E402
from zsn2027sim.sim.initialization import (  # noqa: E402
    init_vehicleInfo_list_base,
    init_agent_list,
    init_driver_behavior,
)

ZSN_DIR = provenance.ZSN_DIR
DATA_DIR = ZSN_DIR / "data"
DEFAULT_RESULTS_DIR = ZSN_DIR / "results"
STOPPING_TIME_IN_SHELTER = 10000000   # 歩行者の停止時間（vehicle_abandant_behavior の引数。中では未使用）

# =========================
# Run-time state (reset by main())
# =========================
CFG: dict = {}
END_SIMULATION_TIME = 0.0
COMM_RANGE = 0.0
DECISION_INTERVAL = 10.0
COMM_INTERVAL = 10.0
COMM_MODE = "none"
THRESHOLD_SPEED = 0.0
TSUNAMI_SIGN_EDGE = ""
TSUNAMI_SIGN_START_TIME = 0.0
TSUNAMI_SIGN_END_TIME = 0.0
ARRIVAL_EDGES: tuple = ()
SHELTER_ID_BY_ARRIVAL_EDGE: dict = {}

VEHICLE_NUM = 0
ROUTE_NUM = 0
WRONG_WAY_SUCCESS_COUNT = 0
PEDESTRIAN_COUNT = 0
VEHICLE_ABANDONMENT_SUCCESS_COUNT = 0
TELEPORT_COUNT = 0

custome_edge_list: list = []
shelter_list: list = []
vehInfo_list: list = []
agent_list: list = []
vehID_list: list = []
arrival_time_by_vehID_dict: dict = {}
arrival_time_list: list = []
elapsed_time_list: list = []
agent_by_vehID_dict: dict = {}
vehInfo_by_vehID_dict: dict = {}
OBSERVED_VEHICLE_TYPES: Counter = Counter()
_SEEN_SUMO_VEHICLES: set = set()
ROUTE_CHANGES: RouteChangeManager | None = None
HEAD_ON_UNTIL: dict = {}             # B6: 向かい合いで減速中の車両 → 減速を終える時刻
HEAD_ON_PAIRS: int = 0
PENDING_UTURN_INSERTION: dict = {}   # B21: U ターンで追加した車両 → 追加した時刻
UTURN_INSERTION_WAITS: list = []
ARRIVAL_TARGET_MISMATCH: int = 0     # N4: 到着 edge と VehicleInfo の目的地が違った到着
COMM_STATS: Counter = Counter()
INFO_ACQUIRED: Counter = Counter()
WW_PENDING: dict = {}             # B18: 逆走を要求した車両 → 要求した時刻
WW_STATS: Counter = Counter()
ABANDONED_BLOCKING: dict = {}     # 案C: 乗り捨てて車線を塞いでいる車両 → 取り除く時刻
WW_DISMOUNT_TARGET: dict = {}     # 逆走車線の終端付近での降車: 停車の予定を入れた逆走車両 → 終端の道路（未設定は None）
WW_PARKED: dict = {}              # 降りて置かれた車両 → 降りた時刻（最後まで残る。運転者はいない）
WW_PARKED_SETTLED: set = set()    # 止まった位置を確かめ終えた置かれた車両（交差点を塞がない）
WW_DISMOUNT_ROWS: list = []
WW_DISMOUNT_STATS: Counter = Counter()
ABANDON_STATS: Counter = Counter()
ABANDONMENT_ROWS: list = []       # B20
DECISION_STATS: Counter = Counter()
REJECTION_REASONS: Counter = Counter()
COLLISION_STATS: Counter = Counter()
UTURN_PLACEMENT: Counter = Counter()   # U ターン車両の置き方（mirrored / same_edge / route_start）
UTURN_LAST_POSITION: dict = {}
UTURN_ORIGIN_POSITION: dict = {}
UTURN_DISPLACEMENTS: list = []         # U ターンした地点と、作り直した車両が入った地点の距離 [m]
# Phase 4: 車両ごとの記録（A13・A14）、停止車両の監視（D8）、情報伝達の指標（D13-2）
SCHEDULED_DEPART: dict = {}            # 初期車両 ID → 出発予定時刻
ARRIVAL_SHELTER: dict = {}             # 運転者番号 → 実際に到着した避難地
WW_CONFIRMED: set = set()              # 逆走が確認された運転者番号
MAX_WAITING: dict = {}                 # 運転者番号 → 連続停止時間の最大値 [s]
STUCK_EVENTS: list = []                # 連続停止が閾値を超えた最初の時点
_STUCK_REPORTED: set = set()
TSUNAMI_SIGHT_POS: dict = {}           # (視認した車両, 視認時刻) → 位置
INFO_TIMESERIES: list = []
INFO_RECEIPTS: list = []
_INFO_FIRST_HOLD: set = set()
# v5（SPEC_v5_penetration.md）
CAR_DEPENDENT: set = set()             # 6.6 節: 車でないと避難できない運転者の番号
JAM: WindowCongestion | None = None    # 6.2 節: congestion_detection.mode = "window" のときだけ使う
CROSSINGS: dict = {}                   # 2.1 節: 車両 ID → CrossingTracker
FIRST_TIMES: dict = {}                 # 運転者番号 → {種類: 最初の時刻}（リセットで書き換わらない出力用の時刻）
ENCOUNTERS: dict = {}                  # 運転者番号 → 渋滞に巻き込まれた時刻の並び（リセットごとに数え直す）
CARRIED: dict = {}                   # 6.10 節: 行動で渋滞を抜けた運転者 → それまでに渋滞の中にいた時間（次の渋滞で続きから数える）
LEFT_JAM: dict = {}                  # 行動せずに渋滞を抜けた運転者 → 抜けた時刻（また入るまで）
REENTRIES: dict = {}                 # 運転者 → [渋滞の外にいた時間]（行動せずに抜けて、また入った回ごと。記録だけ）
WW_ROWS: list = []                     # 逆走を始めた記録（逆走用の車線へ移ったことを確かめた時刻・道路）
WW_COUNT: Counter = Counter()          # 運転者番号 → 逆走の回数
UTURN_WAITING: dict = {}               # 6.7 節の 5: 走行中の逆走車両が通り過ぎるのを止まって待つ車両 → 待ち始めた時刻
UTURN_ENTRANCE: dict = {}              # 6.7 節の 5: 入口まで進んで降りる車両 → 停車の予定を入れたか
UTURN_GAVE_UP_WW: set = set()          # 6.7 節の 5: 後ろに逆走車両がいて、終端まで進んで降りる逆走車両
UTURN_BLOCK_ROWS: list = []            # U ターンがふさがれた記録（決意・強制）
UTURN_WAIT_TIME: dict = {}             # 運転者番号 → 待った時間の合計 [s]
FORCED_DISMOUNT_ROWS: list = []        # 「U ターンできずに降りた人」「入口で降りた人」
WW_START_BLOCKED: list = []            # 対向車がいて逆走を始められなかった（運転者番号, 時刻, 道路）
SHOULDER_CARS: list = []               # 6.8 節: 路肩に残した乗り捨て車両（ShoulderCar）
SHOULDER_SLOWED: set = set()           # 6.8 節: 徐行か停止のために速度を指定している車両
SHOULDER_PASSED: set = set()           # 6.8 節: (車両, 路肩の車両)。徐行で横を抜けた組
PASS_WAITING: dict = {}                # 6.8 節: 逆走車両のために抜けられず止まって待つ車両 → 待ち始めた時刻
PASS_WAIT_TIME: dict = {}              # 運転者番号 → 抜けられずに待った時間の合計 [s]
PASS_BLOCK_ROWS: list = []             # 6.8 節: 抜けられなかった記録
SECTION_ROWS: list = []                # 6.2 節: 区間別の台数と平均速度
DECISION_TRACE_HOOK = None             # 確認用（tools/trace_motivation.py）: 判断のたびに S・θ・結果を渡す


def _note_first(vehID: str, kind: str, current_time: float) -> None:
    FIRST_TIMES.setdefault(_logical_driver_id(vehID), {}).setdefault(kind, current_time)


def _is_interval_step(current_time: float, interval: float) -> bool:
    """浮動小数点誤差を許容して、interval 秒境界かを判定する（jip_rev と同じ）。"""
    quotient = current_time / interval
    return math.isclose(quotient, round(quotient), rel_tol=0.0, abs_tol=1e-9)


def run():
    global TELEPORT_COUNT
    while traci.simulation.getTime() < END_SIMULATION_TIME:
        traci.simulationStep()
        TELEPORT_COUNT += traci.simulation.getStartingTeleportNumber()
        COLLISION_STATS["colliding_vehicles"] += traci.simulation.getCollidingVehiclesNumber()
        control_vehicles()
        monitor_stopped_vehicles(traci.simulation.getTime())


def reset_motivation_after_action(agent: Agent, current_time: float):
    """行動の後に動機をリセットする（C1、SPEC v5 2.1 節。config behavior.reset_after_action で切り替え）。

    渋滞遭遇の印も消す: 次に渋滞に巻き込まれた時刻から B(t) を 0 から数え直す
    （時刻だけを書き換えると、渋滞にいなくても行動の直後から B(t) が増え始める）。
    情報は経過時間だけを 0 に戻す。持っている情報と、満杯と知っている避難地は消さない。
    """
    if not CFG["behavior"]["reset_after_action"]:
        return
    if CFG["behavior"]["carry_over_motivation"]:
        # SPEC v5 6.10 節: 0 に戻さず、渋滞の中にいた時間を次の渋滞へ引き継ぐ。情報の経過時間にも触らない
        driver = _logical_driver_id(agent.get_vehID())
        if agent.get_encounted_congestion_flg():
            CARRIED[driver] = LEFT_JAM.pop(driver, current_time) - agent.get_encounted_congestion_time()
            agent.set_encounted_congestion_flg(False)
        CROSSINGS.pop(agent.get_vehID(), None)
        if JAM is not None:
            JAM.forget(agent.get_vehID())
        return
    agent.set_encounted_congestion_time(current_time)
    agent.set_encounted_congestion_flg(False)
    agent.zsn_full_times = {sid: current_time for sid in agent.zsn_full_times}
    CROSSINGS.pop(agent.get_vehID(), None)
    if JAM is not None:
        JAM.forget(agent.get_vehID())

    if agent.get_shelter_full_info_obtained_flg():
        agent.set_shelter_full_info_obtained_time(current_time)

    if agent.get_tsunami_info_obtained_flg():
        agent.set_tsunami_info_obtained_time(current_time)

    if agent.get_route_congestion_info_obtained_flg():
        agent.set_route_congestion_info_obtained_time(current_time)


def _record_vehicle_type(vehID: str) -> None:
    """B3: 実際に走っている車両の最大速度・車長・vType を記録する（各 SUMO 車両で1回）。"""
    if vehID in _SEEN_SUMO_VEHICLES:
        return
    _SEEN_SUMO_VEHICLES.add(vehID)
    OBSERVED_VEHICLE_TYPES[
        (traci.vehicle.getTypeID(vehID), traci.vehicle.getMaxSpeed(vehID), traci.vehicle.getLength(vehID))
    ] += 1


# =========================
# Communication (ported from jip_rev 1-1-2 runner, 35f9c7e)
# =========================

def _build_candidate_neighbors(active_vehicle_ids: tuple, *, step_cache) -> dict:
    """通信ラウンド開始時点の近傍候補（同じ道路か隣の道路の車両。B16: JIP の設計）を全車両分まとめて取得する。"""
    active = set(active_vehicle_ids)
    candidates: dict = {}
    for vehicle_id in active_vehicle_ids:
        try:
            around_vehicle_ids = get_around_vehIDs(
                target_vehID=vehicle_id, custome_edge_list=custome_edge_list, step_cache=step_cache
            )
        except (AttributeError, traci.exceptions.TraCIException) as exc:
            # 交差点内（CustomEdge がない）の車両は候補を作らない（jip_rev と同じ扱い。jip_rev は Exception を捕まえていた）
            diag.note_exception("communication_neighbors", exc)
            around_vehicle_ids = ()
        candidates[vehicle_id] = tuple(sorted(
            other for other in around_vehicle_ids if other in active and other != vehicle_id
        ))
    return candidates


def process_communication_round(*, active_vehicle_ids: tuple, current_time: float, step_cache):
    """
    1 通信ラウンドを順序非依存で処理する（jip_rev と同じ。B13・B14・B15）。
      1. 全車両の V2Shelter 直接取得情報を確定
      2. 通信開始時点のスナップショットから V2V 共有結果を一括計算（連結成分内は複数 hop。D6）
    津波の視認は runner が視認した step で記録する（ZSN2027）。
    """
    communication_round = int(round(current_time / COMM_INTERVAL))
    eligible: list = []
    shelter_id_by_vehicle_id: dict = {}
    for vehicle_id in active_vehicle_ids:
        vehicle_info = vehInfo_by_vehID_dict.get(vehicle_id)
        if vehicle_info is None or vehicle_id not in agent_by_vehID_dict:
            continue
        if not vehicle_info.get_vehicle_comm_enabled_flag():
            continue
        if vehicle_info.get_arrival_flag():
            continue
        if _is_driverless(vehicle_id):
            continue  # 乗り捨てた車両・降りて置かれた車両（運転者は歩行者になった）は通信しない
        current_edge_id = get_vehicle_road_id_cached(vehicle_id, step_cache=step_cache)
        if current_edge_id in ARRIVAL_EDGES:
            continue  # 到着処理より前に通信を実行しているため、到着 edge 上の車両は除く（jip_rev と同じ）
        shelter_id = vehicle_info.get_target_shelter()
        if not shelter_id:
            continue
        eligible.append(vehicle_id)
        shelter_id_by_vehicle_id[vehicle_id] = shelter_id
    eligible_tuple = tuple(sorted(eligible))

    for vehicle_id in eligible_tuple:
        received = v2shelter_communication(
            target_vehID=vehicle_id,
            shelterID=shelter_id_by_vehicle_id[vehicle_id],
            vehInfo_list=vehInfo_list,
            shelter_list=shelter_list,
            COMMUNICATION_RANGE=COMM_RANGE,
            target_vehInfo=vehInfo_by_vehID_dict[vehicle_id],
            vehInfo_by_vehID_dict=vehInfo_by_vehID_dict,
            step_cache=step_cache,
            current_time=current_time,
            communication_round=communication_round,
        )
        if received:
            COMM_STATS["v2shelter_receptions"] += 1

    neighbors = _build_candidate_neighbors(eligible_tuple, step_cache=step_cache)
    result = execute_v2v_communication_round_traci(
        active_vehicle_ids=eligible_tuple,
        vehicle_info_by_id=vehInfo_by_vehID_dict,
        communication_range=COMM_RANGE,
        communication_mode=CommunicationMode(COMM_MODE),
        communication_round=communication_round,
        current_time=current_time,
        candidate_neighbors_by_vehicle_id=neighbors,
        step_cache=step_cache,
    )
    COMM_STATS["rounds"] += 1
    COMM_STATS["participants"] += len(eligible_tuple)
    COMM_STATS["applied_records"] += result.applied_record_count
    return result


# =========================
# Route evaluation / route change (A2, A3)
# =========================

def _has_route_table(vehInfo: VehicleInfo) -> bool:
    """有効期限内の経路平均の表を持っているか（A2: 未受信なら混雑情報を取得しない）。"""
    return bool(_routing._merge_v2v_routes(vehInfo, lambda _m: None))


def _knows_full(vehInfo, agent, shelter_id: str) -> bool:
    """満杯と知っているか: 通信で受けた情報、または強制 U ターンで自分が見た（SPEC v5 1 節の 6）。"""
    return (vehInfo.has_shelter_full_info(shelterID=shelter_id, threshold=CFG["communication"]["shelter_full_threshold"])
            or (agent is not None and shelter_id in agent.zsn_self_observed_full))


def _choose_motivated_candidate(vehID: str, current_edgeID: str, vehInfo, agent, shelter) -> tuple:
    """SPEC v5 2 節: 変更先の候補。戻り値: (候補または None, 所要時間の差, 選び方 "table" / "nearest", 棄却の理由)

    今の避難地以外で満杯と知らない避難地のどれかに、有効期限内の表の値があれば表で比べる。どれにもなければ最も近い避難地。
    残る避難地がない場合は今までどおりの評価にまかせる（満杯と知っている避難地は候補から除かれ、同じ避難地への
    前方の別経路だけが残りうる）。
    """
    cfg = CFG["route_evaluation"]
    if cfg["nearest_fallback_without_table"]:
        target = vehInfo.get_target_shelter()
        remaining = {sid: s["arrival_edge"] for sid, s in CFG["shelters"].items()
                     if sid != target and not (cfg["exclude_known_full_shelters"] and _knows_full(vehInfo, agent, sid))}
        if remaining and not any(has_table_to(vehInfo, edge) for edge in remaining.values()):
            best = nearest_executable_candidate(
                veh_id=vehID, current_edge_id=current_edgeID, destinations=remaining,
                uturn_allowed=current_edgeID in cfg["uturn_allowed_edges"])
            return best, None, "nearest", "no executable route-change maneuver"
    decision = evaluate_route(vehID, current_edgeID, vehInfo, agent, shelter)
    gain = decision.time_gain if math.isfinite(decision.time_gain) else None
    best = decision.best_candidate
    if best is not None and cfg["require_positive_gain"] and not decision.time_gain > 0.0:
        return None, gain, "table", "alternative is not faster than the current route"
    return best, gain, "table", "no executable route-change maneuver"


def _uturn_candidate_filter(_logical_id, candidate) -> bool:
    """
    U ターンの候補は DICOMO2026 と同じく避難地手前の道路（config）でだけ作る。
    exclude_known_full_shelters = true なら、運転者が満杯と知っている別の避難地は候補にしない（2027-01-01 決定）。
    """
    if (CFG["route_evaluation"]["exclude_known_full_shelters"] and _CURRENT_EVALUATION_VEHINFO is not None
            and candidate.shelter_id != _CURRENT_EVALUATION_TARGET
            and _knows_full(_CURRENT_EVALUATION_VEHINFO, _CURRENT_EVALUATION_AGENT, candidate.shelter_id)):
        return False
    if candidate.maneuver_type != "uturn":
        return True
    return _CURRENT_EVALUATION_EDGE in CFG["route_evaluation"]["uturn_allowed_edges"]


_CURRENT_EVALUATION_EDGE = ""
_CURRENT_EVALUATION_VEHINFO = None
_CURRENT_EVALUATION_TARGET = None
_CURRENT_EVALUATION_AGENT = None


def evaluate_route(vehID: str, current_edgeID: str, vehInfo, agent, shelter):
    """jip_rev の evaluate_route_maneuver_decision で、現在経路と候補を秒で評価する（閾値 θ は使わない）。"""
    global _CURRENT_EVALUATION_EDGE, _CURRENT_EVALUATION_VEHINFO, _CURRENT_EVALUATION_TARGET, _CURRENT_EVALUATION_AGENT
    _CURRENT_EVALUATION_AGENT = agent
    _CURRENT_EVALUATION_EDGE = current_edgeID
    _CURRENT_EVALUATION_VEHINFO = vehInfo
    _CURRENT_EVALUATION_TARGET = vehInfo.get_target_shelter()
    return evaluate_route_maneuver_decision(
        current_edgeID=current_edgeID,
        vehInfo=vehInfo,
        agent=agent,
        shelter=shelter,
        shelter_list=shelter_list,
        custome_edge_list=custome_edge_list,
        apply_normalcy_threshold=False,
        logical_vehicle_id=ROUTE_CHANGES.logical_id(vehID),
    )


def congestion_info_detected(vehID: str, current_edgeID: str, vehInfo, agent, shelter) -> bool:
    """
    A2: 混雑情報を「取得した」か。受信した経路平均の表から求めた最良の代替経路が、
    現在経路より jam_gain_threshold_s [s] を超えて早ければ True（D4: 既定 0 s）。
    表を受信していない車両は False。経路を変える副作用はない。
    """
    if not _has_route_table(vehInfo):
        return False
    if current_edgeID.startswith(":") or current_edgeID in ARRIVAL_EDGES:
        return False
    decision = evaluate_route(vehID, current_edgeID, vehInfo, agent, shelter)
    if decision.best_candidate is None or not math.isfinite(decision.time_gain):
        return False
    return decision.time_gain > float(CFG["route_evaluation"]["jam_gain_threshold_s"])


def execute_motivated_route_change(vehID: str, current_edgeID: str, vehInfo, agent, shelter, current_time):
    """
    A3: rc を決意した車両に、現在位置から避難地までの最良の代替経路を適用する。
      - 前方の経路変更: 現在 edge から始まる経路を setRoute（目的地と parking stop も更新）
      - U ターン: 反対車線に車両を作り直す（状態は transfer_* で引き継ぐ。A4・A5）
    成功したときだけ数える（B19）。戻り値: (成功したか, 処理後の SUMO 車両 ID)
    """
    logical_id = ROUTE_CHANGES.logical_id(vehID)
    route_before = tuple(traci.vehicle.getRoute(vehID))
    target_before = vehInfo.get_target_shelter()
    selection = ""

    def fail(reason, gain=None):
        ROUTE_CHANGES.mark_failure(
            logical_vehicle_id=logical_id, sumo_vehicle_id=vehID, decision_time=current_time,
            reason="motivation", from_edge_id=current_edgeID, target_shelter_id=target_before,
            route_before=route_before, failure_reason=reason, time_gain=gain,
            target_before=target_before, selection=selection,
        )
        return False, vehID

    if current_edgeID.startswith(":"):
        return fail("internal junction edge")
    if current_edgeID in CFG["route_evaluation"]["route_change_prohibited_edges"]:
        return fail("route change prohibited edge")
    best, gain, selection, why_not = _choose_motivated_candidate(vehID, current_edgeID, vehInfo, agent, shelter)
    if best is None:
        return fail(why_not, gain)

    if best.maneuver_type == "forward_reroute" and best.from_edge_id == current_edgeID and best.route_edges_for_sumo:
        ok, before, after, error, shelter_id = ROUTE_CHANGES.execute_set_route_edges(
            vehID=vehID, current_edgeID=current_edgeID, route_edges_for_sumo=best.route_edges_for_sumo
        )
        if not ok:
            return fail(error, gain)
        if CFG["route_evaluation"]["fix_forward_target_update"]:
            update_target_after_forward_change(agent, vehInfo, after, expected_shelter_id=best.shelter_id)
        ROUTE_CHANGES.mark_success(
            logical_vehicle_id=logical_id, sumo_vehicle_id_before=vehID, sumo_vehicle_id_after=None,
            agent=agent, decision_time=current_time, execution_time=current_time, reason="motivation",
            from_edge_id=current_edgeID, target_shelter_id=shelter_id, route_before=before,
            route_after=after, change_type="route_change", time_gain=gain,
            target_before=target_before, selection=selection,
        )
        return True, vehID

    blockers = _uturn_blockers(vehID, current_edgeID, best.from_edge_id, best.edge_id)
    if blockers:
        kind = _blocker_kind(blockers)
        _note_uturn_blocked(vehID, current_edgeID, current_time, "motivation", kind)
        return fail(f"u-turn blocked by a wrong-way vehicle ({kind})", gain)
    UTURN_LAST_POSITION[vehID] = traci.vehicle.getPosition(vehID)
    ok, new_vehID, before, after, error = ROUTE_CHANGES.execute_generated_vehicle_route_change(
        target_vehID=vehID, vehInfo_by_target_vehID=vehInfo, agent_by_target_vehID=agent,
        from_edgeID=best.from_edge_id, new_shelterID=best.shelter_id, to_edgeID=best.edge_id,
    )
    if not ok:
        return fail(error, gain)
    note_uturn(vehID, new_vehID, current_time)
    ROUTE_CHANGES.mark_success(
        logical_vehicle_id=logical_id, sumo_vehicle_id_before=vehID, sumo_vehicle_id_after=new_vehID,
        agent=agent, decision_time=current_time, execution_time=current_time, reason="motivation",
        from_edge_id=best.from_edge_id, target_shelter_id=best.shelter_id, route_before=before,
        route_after=after, change_type="uturn", time_gain=gain,
        target_before=target_before, selection=selection,
    )
    return True, new_vehID


# =========================
# 逆走車両による対向車線のふさがり（SPEC v5 6.7 節）
# =========================

def _is_wrong_way_vehicle(vehID: str) -> bool:
    """逆走用の車線にいる車両（走行中・置かれた車両の両方）。"""
    return _road_scan.on_wrong_way_lane(vehID, CFG["behavior"]["wrong_way_lane_index"],
                                        CFG["vehicle_type"]["wrong_way_id"])


def _uturn_blockers(vehID: str, edge: str, from_edge: str, to_edge: str, *, side: bool = True) -> list:
    """U ターンを妨げる逆走車両: 真横（前後 車長 + 最小車間）と、U ターン後に進む方向の uturn_clear_distance 以内。

    side = False なら真横の前側は見ない（逆走中の人: 後ろの車両だけを確かめる）。
    """
    behavior = CFG["behavior"]
    if not behavior["uturn_blocked_by_wrong_way"] or from_edge == edge:
        return []
    path = traci.simulation.findRoute(from_edge, to_edge).edges
    if not path:
        return []
    route, index = traci.vehicle.getRoute(vehID), traci.vehicle.getRouteIndex(vehID)
    start = _road_scan.edge_length(from_edge) * (1.0 - traci.vehicle.getLanePosition(vehID) / _road_scan.edge_length(edge))
    length = float(CFG["vehicle_type"]["length"]) + float(CFG["vehicle_type"]["min_gap"])
    found = _road_scan.vehicles_on_opposite_side(
        path, start, ahead=max(float(behavior["uturn_clear_distance"]), length), behind=length if side else 0.0,
        behind_edge=route[index + 1] if side and index + 1 < len(route) else None,
        accept=lambda v: v != vehID and _is_wrong_way_vehicle(v))
    return [v for v, _ in found]


def _blocker_kind(blockers) -> str:
    """置かれた車両（運転者がいない）が 1 台でもあれば parked、走行中の車両だけなら moving。"""
    return "parked" if any(_is_driverless(v) for v in blockers) else "moving"


def _note_uturn_blocked(vehID: str, edge: str, current_time: float, reason: str, kind: str) -> None:
    UTURN_BLOCK_ROWS.append({"driver_id": _logical_driver_id(vehID), "sumo_vehicle_id": vehID, "time": current_time,
                             "edge": edge, "reason": reason, "blocked_by": kind})


def _oncoming_vehicles(vehID: str) -> list:
    """経路に沿って前方 wrong_way_start_clear_distance 以内の、反対方向の通常の車線にいる車両。"""
    route = traci.vehicle.getRoute(vehID)[traci.vehicle.getRouteIndex(vehID):]
    return _road_scan.vehicles_on_opposite_side(
        route, traci.vehicle.getLanePosition(vehID), ahead=float(CFG["behavior"]["wrong_way_start_clear_distance"]),
        behind=0.0, accept=lambda v: not _is_wrong_way_vehicle(v))


def _stop_waiting(vehID: str, current_time: float) -> float:
    """待つのをやめる（U ターンできた・降りることにした）。戻り値: 待った時間。"""
    started = UTURN_WAITING.pop(vehID, None)
    if started is None:
        return 0.0
    waited = current_time - started
    driver = _logical_driver_id(vehID)
    UTURN_WAIT_TIME[driver] = UTURN_WAIT_TIME.get(driver, 0.0) + waited
    return waited


def _cannot_stop_before_entrance(vehID: str, edge: str) -> bool:
    speed = traci.vehicle.getSpeed(vehID)
    room = _road_scan.edge_length(edge) - traci.vehicle.getLanePosition(vehID)
    return speed * speed / (2.0 * float(CFG["vehicle_type"]["decel"])) + speed > room


def handle_blocked_forced_uturn(vehID: str, edge: str, vehInfo, agent, shelter, from_edge: str, to_edge: str,
                                current_time: float) -> str:
    """満杯の避難地の手前で、強制 U ターンができるかを確かめる（SPEC v5 6.7 節の 5）。

    "uturn": U ターンしてよい / "stay": この step の処理は終わり（止まって待つ・車を降りた）
    "go_on": U ターンせずに進む（逆走車線の終端まで、または入口まで進んで降りる）
    """
    if not CFG["behavior"]["uturn_blocked_by_wrong_way"]:
        return "uturn"
    if vehID in UTURN_GAVE_UP_WW:
        return "go_on"
    if agent.get_wrong_way_driving_flg():
        if vehID in UTURN_WAITING:
            _stop_waiting(vehID, current_time)
            traci.vehicle.setSpeed(vehID, -1)
        blockers = _uturn_blockers(vehID, edge, from_edge, to_edge, side=False)
        if not blockers:
            return "uturn"
        UTURN_GAVE_UP_WW.add(vehID)
        _note_uturn_blocked(vehID, edge, current_time, "shelter_full_wrong_way", _blocker_kind(blockers))
        return "go_on"
    if vehID in UTURN_ENTRANCE:
        return _drive_to_entrance(vehID, edge, vehInfo, agent, shelter, current_time)
    blockers = _uturn_blockers(vehID, edge, from_edge, to_edge)
    if not blockers:
        _stop_waiting(vehID, current_time)
        return "uturn"
    kind = _blocker_kind(blockers)
    previous = [r for r in UTURN_BLOCK_ROWS[-50:] if r["sumo_vehicle_id"] == vehID and r["reason"] == "shelter_full"]
    if not previous or previous[-1]["blocked_by"] != kind:
        _note_uturn_blocked(vehID, edge, current_time, "shelter_full", kind)   # 待っている間は 1 回と数える
    if kind == "moving" and not (vehID not in UTURN_WAITING and _cannot_stop_before_entrance(vehID, edge)):
        UTURN_WAITING.setdefault(vehID, current_time)
        HEAD_ON_UNTIL.pop(vehID, None)
        traci.vehicle.setSpeed(vehID, 0.0)
        return "stay"
    waited = _stop_waiting(vehID, current_time)
    if _logical_driver_id(vehID) in CAR_DEPENDENT:
        traci.vehicle.setSpeed(vehID, -1)
        UTURN_ENTRANCE[vehID] = False
        return _drive_to_entrance(vehID, edge, vehInfo, agent, shelter, current_time)
    _leave_car_at_full_shelter(vehID, edge, vehInfo, agent, shelter, current_time, "uturn_blocked", waited)
    return "stay"


def _drive_to_entrance(vehID: str, edge: str, vehInfo, agent, shelter, current_time: float) -> str:
    """列に従って入口（満杯の避難地の手前の道路の車道の終わり）まで進み、そこで降りる。"""
    behavior = CFG["behavior"]
    if not UTURN_ENTRANCE[vehID]:
        lane = int(behavior["head_on_opposite_lane_index"])       # 通常の車線（車道）
        stop = traci.lane.getLength(f"{edge}_{lane}") - float(behavior["ww_dismount_stop_margin"])
        try:
            traci.vehicle.setStop(vehID, edge, pos=stop, laneIndex=lane, duration=float(CFG["simulation"]["end_time"]))
            UTURN_ENTRANCE[vehID] = True
        except traci.exceptions.TraCIException:
            if _cannot_stop_before_entrance(vehID, edge):
                _leave_car_at_full_shelter(vehID, edge, vehInfo, agent, shelter, current_time, "at_entrance", 0.0)
                return "stay"
        return "go_on"
    if traci.vehicle.isStopped(vehID):
        _leave_car_at_full_shelter(vehID, edge, vehInfo, agent, shelter, current_time, "at_entrance", 0.0)
        return "stay"
    return "go_on"


def _leave_car_at_full_shelter(vehID, edge, vehInfo, agent, shelter, current_time, how: str, waited: float) -> bool:
    """U ターンできずに車を降りて歩く。決意による乗り捨てには数えない。車は乗り捨てと同じ時間だけふさいでから、乗り捨てと同じに扱う。"""
    global PEDESTRIAN_COUNT
    position = traci.vehicle.getLanePosition(vehID)
    PEDESTRIAN_COUNT, pedestrianID, walking = vehicle_abandant_behavior(
        current_vehID=vehID, current_edgeID=edge, agent_by_current_vehID=agent, vehInfo_by_target_vehID=vehInfo,
        PEDESTRIAN_COUNT=PEDESTRIAN_COUNT, STOPPING_TIME_IN_SHELTER=STOPPING_TIME_IN_SHELTER, shelter=shelter)
    if pedestrianID is None:
        traci.vehicle.setSpeed(vehID, 0.0)       # 満杯の避難地に入れない。次の step にもう一度試す
        return False
    agent.set_vehicle_abandoned_flg(False)       # 決意による乗り捨てではない
    for state in (UTURN_ENTRANCE, WW_PENDING, HEAD_ON_UNTIL):
        state.pop(vehID, None)
    traci.vehicle.setSpeed(vehID, 0.0)
    removed_at = current_time + float(CFG["behavior"]["abandoned_block_duration"])
    ABANDONED_BLOCKING[vehID] = removed_at
    FORCED_DISMOUNT_ROWS.append({
        "driver_id": _logical_driver_id(vehID), "sumo_vehicle_id": vehID, "pedestrian_id": pedestrianID,
        "time": current_time, "how": how, "edge": edge, "lane_position": position, "walking_distance": walking,
        "waited_s": waited, "vehicle_removed_at": removed_at,
    })
    return True


def _heading(vehID: str) -> tuple:
    angle = math.radians(traci.vehicle.getAngle(vehID))  # SUMO: 北が 0 度、時計回り
    return math.sin(angle), math.cos(angle)


def detect_head_on(vehID: str, current_edgeID: str, current_time: float) -> None:
    """
    B6・B7: 逆走用の車線を走る車両の前方から、同じ道路の反対方向の車線を向かってくる車両が
    behavior.head_on_distance [m] 以内にいれば、両車両を wrong_way_slow_duration [s] の間
    wrong_way_slow_speed [m/s] 以下にする（D7: 50 m）。
    """
    global HEAD_ON_PAIRS
    behavior = CFG["behavior"]
    lane_id = traci.vehicle.getLaneID(vehID)
    if not lane_id or int(lane_id.rsplit("_", 1)[1]) != behavior["wrong_way_lane_index"]:
        return
    opposite_edgeID = get_opposite_edgeID_by_edgeID(current_edgeID)
    if opposite_edgeID == current_edgeID:
        return
    x0, y0 = traci.vehicle.getPosition(vehID)
    hx, hy = _heading(vehID)
    for other in traci.edge.getLastStepVehicleIDs(opposite_edgeID):
        other_lane = traci.vehicle.getLaneID(other)
        if int(other_lane.rsplit("_", 1)[1]) != behavior["head_on_opposite_lane_index"]:
            continue
        x1, y1 = traci.vehicle.getPosition(other)
        dx, dy = x1 - x0, y1 - y0
        distance = math.hypot(dx, dy)
        ox, oy = _heading(other)
        ahead = (hx * dx + hy * dy) > 0.0
        approaching = (hx * ox + hy * oy) < 0.0
        if ahead and approaching and distance <= behavior["head_on_distance"]:
            until = current_time + behavior["wrong_way_slow_duration"]
            HEAD_ON_UNTIL[vehID] = max(HEAD_ON_UNTIL.get(vehID, -1.0), until)
            HEAD_ON_UNTIL[other] = max(HEAD_ON_UNTIL.get(other, -1.0), until)
            HEAD_ON_PAIRS += 1
            break


def apply_head_on_slowdown(vehIDs, current_time: float) -> None:
    """B6: 向かい合った両車両の速度上限を適用し、期間が過ぎたら元に戻す。"""
    active = set(vehIDs)
    speed = CFG["behavior"]["wrong_way_slow_speed"]
    for vehID in list(HEAD_ON_UNTIL):
        if vehID not in active:
            del HEAD_ON_UNTIL[vehID]
            continue
        if vehID in UTURN_WAITING or any(r["sumo_vehicle_id"] == vehID for r in FORCED_DISMOUNT_ROWS):
            del HEAD_ON_UNTIL[vehID]      # v5 6.7 節: 止まって待つ車両・降りて置かれた車両を動かさない
            continue
        if current_time <= HEAD_ON_UNTIL[vehID]:
            traci.vehicle.setSpeed(vehID, speed)
            traci.vehicle.setColor(vehID, (255, 255, 0))
        else:
            traci.vehicle.setSpeed(vehID, -1)
            del HEAD_ON_UNTIL[vehID]


# =========================
# Behaviour (Phase 2): 式1・4・6、A8、B17、B18、B20、案C
# =========================

def _acquired_times(agent) -> dict:
    """情報ごとの実際の取得時刻（未取得は None）。A17: 渋滞遭遇時刻に書き換えない。"""
    return {
        "tsu": agent.get_tsunami_info_obtained_time() if agent.get_tsunami_info_obtained_flg() else None,
        "jam": agent.get_route_congestion_info_obtained_time() if agent.get_route_congestion_info_obtained_flg() else None,
        "full": _full_acquired_time(agent),
    }


def _full_acquired_time(agent):
    """満杯の分の起点。v5 6.4 節: 今の目的地の満杯情報だけ（false なら、一度得た満杯情報が行き先を変えた後も残る）。"""
    if CFG["information"]["full_motivation_current_target_only"]:
        return agent.zsn_full_times.get(agent.get_target_shelter())
    return agent.get_shelter_full_info_obtained_time() if agent.get_shelter_full_info_obtained_flg() else None


def compute_motivations(vehID: str, edge: str, agent, current_time: float, step_cache, pedestrianIDs) -> tuple:
    """S_{i,a}(t) for rc / ww / va（式1）。戻り値: (S, 内訳)"""
    model = CFG["behavior_model"]
    base = table_value(agent.get_base_motivation_value_by_elapsed_time_dict(),
                       current_time - agent.get_encounted_congestion_time())
    weighted = {
        "tsu": agent.get_tsunami_precursor_normalcy_value_by_elapsed_time_dict(),
        "jam": agent.get_route_congestion_normalcy_value_by_elapsed_time_dict(),
        "full": agent.get_shelter_full_normalcy_value_by_elapsed_time_dict(),
    }
    acquired = _acquired_times(agent)
    info = {a: information_term(a, current_time, acquired, weighted) for a in ACTIONS}
    x, y, others = _observation.observed_drivers(
        vehID, edge, step_cache=step_cache, agent_by_vehID=agent_by_vehID_dict,
        pedestrian_ids=pedestrianIDs, driverless_vehicle_ids={**ABANDONED_BLOCKING, **WW_PARKED})
    o, n = count_observed(x, y, others, CFG["driver"]["visibility_distance"])
    m_min = model["majority_m_min"] if model["use_majority_m_min"] else None
    majority = {a: majority_term(n[a], o, agent.get_majority_value_increase(),
                                 agent.get_majority_value_decrease(),
                                 n_cap=model["majority_count_cap"], m_min=m_min) for a in ACTIONS}
    return motivations(base, info, majority), {"base": base, "info": info, "majority": majority, "o": o, "n": n}


def decide_and_act(vehID, edge, vehInfo, agent, shelter, current_time, step_cache, pedestrianIDs):
    """A8: 3 つの S を先に計算し、閾値を超えた行動を順に試す。実行不能なら次の行動へ。
    順番は behavior.action_selection（theta_order = θ の小さい順、first_crossing = 早く閾値を超えた順。SPEC v5 2.1 節）。"""
    S, _parts = compute_motivations(vehID, edge, agent, current_time, step_cache, pedestrianIDs)
    theta = {"rc": agent.get_route_change_threshold(), "ww": agent.get_wrong_way_driving_threshold(),
             "va": agent.get_vehicle_abandoned_threshold()}
    behavior = CFG["behavior"]
    crossing = None
    if behavior["action_selection"] == "first_crossing":
        crossing = CROSSINGS.setdefault(vehID, CrossingTracker()).update(current_time, S, theta)
    logical_id = ROUTE_CHANGES.logical_id(vehID)
    car_dependent = _logical_driver_id(vehID) in CAR_DEPENDENT
    available = []
    if behavior["max_route_changes"] == 1:
        # 今までの動作: 強制 U ターンをした後も、決意による変更をしない
        can_change = (not agent.get_evacuation_route_changed_flg()
                      and not ROUTE_CHANGES.already_changed_by_motivation(logical_id))
    else:
        can_change = not ROUTE_CHANGES.motivated_limit_reached(logical_id)
    if can_change and (behavior["route_change_while_wrong_way"] or not agent.get_wrong_way_driving_flg()):
        available.append("rc")
    if not agent.get_wrong_way_driving_flg() and vehID not in WW_PENDING and not car_dependent:
        available.append("ww")
    if not agent.get_vehicle_abandoned_flg() and not car_dependent:
        available.append("va")
    result_vehicle = {"id": vehID}

    def execute(action):
        try:
            if action == "rc":
                ok, new_id = execute_motivated_route_change(vehID, edge, vehInfo, agent, shelter, current_time)
                if ok:
                    result_vehicle["id"] = new_id
                return ok, "executed" if ok else ROUTE_CHANGES.events[-1].failure_reason
            if action == "ww":
                return request_wrong_way(vehID, edge, current_time)
            return abandon_vehicle(vehID, edge, vehInfo, agent, shelter, current_time)
        except traci.exceptions.TraCIException as exc:
            diag.note_exception(f"action_{action}", exc)
            return False, f"TraCI error: {exc}"

    decision = choose_and_execute(S, theta, available, execute, crossing_time=crossing)
    for action in decision.exceeded:
        DECISION_STATS[f"exceeded_{action}"] += 1
    for action, reason in decision.rejected:
        DECISION_STATS[f"rejected_{action}"] += 1
        REJECTION_REASONS[(action, reason)] += 1
    if decision.executed:
        DECISION_STATS[f"executed_{decision.executed}"] += 1
        if decision.executed in ("rc", "va"):
            reset_motivation_after_action(agent=_active_agent(result_vehicle["id"]) or agent, current_time=current_time)
            CROSSINGS.pop(vehID, None)
    if DECISION_TRACE_HOOK is not None:
        DECISION_TRACE_HOOK(time=current_time, vehicle=vehID, edge=edge, S=S, theta=theta, parts=_parts,
                            crossing=crossing, available=available, decision=decision)
    return decision


def request_wrong_way(vehID: str, edge: str, current_time: float):
    """逆走の要求（B18: 成功は、実際に逆走用の車線へ移ったことを confirm_wrong_way で確かめてから数える）。"""
    behavior = CFG["behavior"]
    if edge.startswith(":") or edge in behavior["wrong_way_forbidden_edges"]:
        return False, "wrong-way forbidden edge"
    if traci.edge.getLaneNumber(edge) <= behavior["wrong_way_lane_index"]:
        return False, "no wrong-way lane on this edge"
    if behavior["wrong_way_start_clear_distance"] > 0 and _oncoming_vehicles(vehID):
        WW_START_BLOCKED.append((_logical_driver_id(vehID), current_time, edge))     # SPEC v5 6.7 節の 2
        return False, "oncoming vehicle ahead"
    # 地図 v2（案 A）: lane 2 は逆走用の車種だけが通れる。車種を切り替えてから車線を移る
    traci.vehicle.setType(vehID, CFG["vehicle_type"]["wrong_way_id"])
    traci.vehicle.changeLane(vehID=vehID, laneIndex=behavior["wrong_way_lane_index"],
                             duration=behavior["wrong_way_lane_change_duration"])
    traci.vehicle.setLaneChangeMode(vehID, behavior["wrong_way_lane_change_mode"])
    WW_PENDING[vehID] = current_time
    WW_STATS["requested"] += 1
    return True, "requested"


def confirm_wrong_way(vehIDs, current_time: float) -> None:
    global WRONG_WAY_SUCCESS_COUNT
    behavior = CFG["behavior"]
    present = set(vehIDs)
    for vehID, requested_at in list(WW_PENDING.items()):
        if vehID not in present:
            del WW_PENDING[vehID]
            WW_STATS["vehicle_gone"] += 1
            continue
        lane = traci.vehicle.getLaneID(vehID)
        if lane and not lane.startswith(":") and int(lane.rsplit("_", 1)[1]) == behavior["wrong_way_lane_index"]:
            del WW_PENDING[vehID]
            agent = agent_by_vehID_dict.get(vehID)
            agent.set_wrong_way_driving_flg(True)
            agent.set_agent_action_name("ww")
            reset_motivation_after_action(agent=agent, current_time=current_time)
            WW_STATS["confirmed"] += 1
            WRONG_WAY_SUCCESS_COUNT += 1
            WW_CONFIRMED.add(_logical_driver_id(vehID))
            WW_COUNT[_logical_driver_id(vehID)] += 1
            WW_ROWS.append({"driver_id": _logical_driver_id(vehID), "sumo_vehicle_id": vehID, "time": current_time,
                            "edge": lane.rsplit("_", 1)[0]})
            if behavior["ww_dismount_enabled"]:
                WW_DISMOUNT_TARGET[vehID] = None     # 停車の予定は process_ww_dismount で入れる
        elif current_time - requested_at >= behavior["wrong_way_confirm_window"]:
            del WW_PENDING[vehID]
            traci.vehicle.setLaneChangeMode(vehID, CFG["lane_change"]["per_step_mode"])
            traci.vehicle.setType(vehID, CFG["vehicle_type"]["id"])   # 移れなかったら通常の車種に戻す
            WW_STATS["rejected_not_moved"] += 1


def _ww_terminal_on_route(vehID: str):
    """残りの経路にある逆走用の車線の終端の道路（なければ None）。"""
    route = traci.vehicle.getRoute(vehID)
    remaining = route[traci.vehicle.getRouteIndex(vehID):]
    for edge in remaining:
        if edge in CFG["behavior"]["ww_dismount_terminal_edges"]:
            return edge
    return None


def process_ww_dismount(vehIDs, current_time: float, pedestrianIDs=()) -> None:
    """逆走車線の終端付近での降車（2026-12-28 決定）。

    1. 逆走が確定した車両の残りの経路に終端の道路があれば、その lane 2 の終端に停車の予定を入れる
       （届かなければ次の step にもう一度試す）。
    2. 終端で停まった車両、または置かれた車両のすぐ後ろで止まった逆走車両は、その場で降りる。
       後続は SUMO の追従で自然に列の後ろに停まるので、停める位置を別に覚えておく必要はない。
    3. 降りた運転者は歩いて避難地へ向かい、徒歩で到着として数える（容量を使わない）。車両は最後まで残す。
    """
    behavior = CFG["behavior"]
    if not behavior["ww_dismount_enabled"] or not (WW_DISMOUNT_TARGET or len(WW_PARKED) > len(WW_PARKED_SETTLED)):
        return
    present = set(vehIDs)
    ww_lane = behavior["wrong_way_lane_index"]
    _settle_parked_vehicles(present)
    for vehID in list(WW_DISMOUNT_TARGET):
        if vehID not in present or _is_driverless(vehID):
            WW_DISMOUNT_TARGET.pop(vehID, None)
            if vehID not in present:
                WW_DISMOUNT_STATS["left_before_dismount"] += 1
            continue
        if WW_DISMOUNT_TARGET[vehID] is None:
            terminal = _ww_terminal_on_route(vehID)
            if terminal is None:
                continue
            lane_length = traci.lane.getLength(f"{terminal}_{ww_lane}")
            try:
                traci.vehicle.setStop(vehID, terminal, pos=lane_length - float(behavior["ww_dismount_stop_margin"]),
                                      laneIndex=ww_lane, duration=float(CFG["simulation"]["end_time"]))
                WW_DISMOUNT_TARGET[vehID] = terminal
                WW_DISMOUNT_STATS["stop_assigned"] += 1
            except traci.exceptions.TraCIException:
                WW_DISMOUNT_STATS["stop_retry"] += 1
                continue
        if traci.vehicle.getSpeed(vehID) > 0.1:
            continue
        if traci.vehicle.isStopped(vehID):
            lane_id = traci.vehicle.getLaneID(vehID)
            if not lane_id or lane_id.startswith(":") or int(lane_id.rsplit("_", 1)[1]) != ww_lane:
                continue
            how = "at_terminal"
        else:
            # getLeader の距離は minGap を除いた車間。前が置かれた車両（lane 2 にいる）なら、自分も lane 2 の列にいる
            # （交差点の中で止まった場合も含む。列が道路の始まりまで伸びると、後続は交差点の中で止まる）
            leader = traci.vehicle.getLeader(vehID, float(behavior["ww_dismount_entry_gap"]) + 5.0)
            if leader is None or leader[0] not in WW_PARKED:
                continue
            if leader[1] <= float(behavior["ww_dismount_queue_gap"]):
                how = "behind_parked"
            elif leader[1] <= float(behavior["ww_dismount_entry_gap"]) and _at_lane_end(vehID):
                # 列が次の道路の始まりまで伸び、交差点を渡った先に入る場所がないので、交差点の手前で止まっている
                how = "at_junction_entry"
            else:
                continue
        _dismount(vehID, current_time, how)


def _leaving_car_is_dismount(vehID: str, edge: str, agent) -> bool:
    """逆走中の車両が、入口の手前の道路（ww_dismount_zone_edges）の逆走用の車線にいる。"""
    behavior = CFG["behavior"]
    if not behavior["ww_dismount_enabled"] or edge not in behavior["ww_dismount_zone_edges"]:
        return False
    if not agent.get_wrong_way_driving_flg():
        return False
    lane_id = traci.vehicle.getLaneID(vehID)
    return bool(lane_id) and not lane_id.startswith(":") and int(lane_id.rsplit("_", 1)[1]) == behavior["wrong_way_lane_index"]


def _at_lane_end(vehID: str) -> bool:
    """道路の終わり（交差点の手前 2 m 以内。SUMO は停止線の約 1 m 手前で止まる）にいる（交差点の中は除く）。"""
    lane_id = traci.vehicle.getLaneID(vehID)
    if not lane_id or lane_id.startswith(":"):
        return False
    return traci.vehicle.getLanePosition(vehID) >= traci.lane.getLength(lane_id) - 2.0


def _blocks_junction(vehID: str) -> bool:
    """交差点の中にいる、または車体の後ろが交差点にはみ出している（前端の位置 < 車長 + 0.5 m）。"""
    if traci.vehicle.getRoadID(vehID).startswith(":"):
        return True
    return traci.vehicle.getLanePosition(vehID) < traci.vehicle.getLength(vehID) + 0.5


def _settle_parked_vehicles(present) -> None:
    """置かれた車両が止まったら位置を確かめる。交差点を塞ぐ車両は取り除く（本線を止めないための例外）。"""
    for vehID in list(WW_PARKED):
        if vehID in WW_PARKED_SETTLED:
            continue
        if vehID not in present:
            WW_PARKED_SETTLED.add(vehID)
            continue
        if traci.vehicle.getSpeed(vehID) > 0.1:
            continue
        WW_PARKED_SETTLED.add(vehID)
        if _blocks_junction(vehID):
            traci.vehicle.remove(vehID)
            WW_DISMOUNT_STATS["vehicle_removed_at_junction"] += 1
            for row in WW_DISMOUNT_ROWS:
                if row["sumo_vehicle_id"] == vehID:
                    row["vehicle_removed"] = True


def _dismount(vehID: str, current_time: float, how: str) -> bool:
    global PEDESTRIAN_COUNT
    agent = agent_by_vehID_dict.get(vehID)
    vehInfo = vehInfo_by_vehID_dict.get(vehID)
    if agent is None or vehInfo is None:
        return False
    edge = traci.vehicle.getRoadID(vehID)
    pos = traci.vehicle.getLanePosition(vehID)
    if edge.startswith(":"):
        # 交差点の中では歩行者を置けないので、経路の次の道路の始まりに置く（交差点の長さ分だけずれる）
        route = traci.vehicle.getRoute(vehID)
        edge, pos = route[traci.vehicle.getRouteIndex(vehID) + 1], 0.0
    person_id = f"ped_{vehID}_{PEDESTRIAN_COUNT}"
    try:
        traci.person.add(personID=person_id, edgeID=edge, pos=pos, depart=current_time,
                         typeID=_abandonment.PEDESTRIAN_TYPE_ID)
        traci.person.appendWalkingStage(personID=person_id,
                                        edges=get_remaining_edges(route_edges=traci.vehicle.getRoute(vehID),
                                                                  current_edgeID=edge),
                                        arrivalPos=100.0)
    except traci.exceptions.TraCIException:
        try:
            if person_id in traci.person.getIDList():
                traci.person.remove(person_id)
        except traci.exceptions.TraCIException:
            pass
        WW_DISMOUNT_STATS["pedestrian_failed"] += 1
        return False
    shelter = find_shelter_by_edgeID_connect_target_shelter(vehInfo.get_edgeID_connect_target_shelter(), shelter_list)
    walking = calculate_remaining_route_distance(vehID=vehID, to_edge=vehInfo.get_edgeID_connect_target_shelter(),
                                                 shelter=shelter)
    PEDESTRIAN_COUNT += 1
    # 車両は最後まで残す（終端の停車は end_time まで。後続は列で止まったまま）。止まったまま動かないよう速度も 0 にする
    traci.vehicle.setSpeed(vehID, 0.0)
    traci.vehicle.setColor(vehID, (128, 128, 128, 255))
    WW_PARKED[vehID] = current_time
    WW_DISMOUNT_TARGET.pop(vehID, None)
    HEAD_ON_UNTIL.pop(vehID, None)
    WW_DISMOUNT_STATS[how] += 1
    WW_DISMOUNT_ROWS.append({
        "driver_id": _logical_driver_id(vehID), "sumo_vehicle_id": vehID, "pedestrian_id": person_id,
        "dismount_time": current_time, "how": how, "edge": edge, "lane_position": pos, "walking_distance": walking,
        "vehicle_removed": False,
    })
    return True


def abandon_vehicle(vehID, edge, vehInfo, agent, shelter, current_time):
    """
    車両乗り捨て。B17: 歩行者の生成に成功した場合だけ車両を処理して数える。
    案C（D15）: 車両はその場で止まり、abandoned_block_duration [s] だけ車線を塞いでから取り除かれる。
    """
    global PEDESTRIAN_COUNT, VEHICLE_ABANDONMENT_SUCCESS_COUNT
    behavior = CFG["behavior"]
    if edge in behavior["abandonment_forbidden_edges"]:
        return False, "abandonment forbidden edge"
    if _leaving_car_is_dismount(vehID, edge, agent):
        # 案1（2026-12-30）: 入口の手前の逆走用の車線で車を置くのは降車（乗り捨ての数に入れない）
        if _dismount(vehID, current_time, "chose_to_leave"):
            return True, "dismount"
        return False, "pedestrian not created"
    lane_position = traci.vehicle.getLanePosition(vehID)
    PEDESTRIAN_COUNT, pedestrianID, walking_distance = vehicle_abandant_behavior(
        current_vehID=vehID, current_edgeID=edge, agent_by_current_vehID=agent,
        vehInfo_by_target_vehID=vehInfo, PEDESTRIAN_COUNT=PEDESTRIAN_COUNT,
        STOPPING_TIME_IN_SHELTER=STOPPING_TIME_IN_SHELTER, shelter=shelter,
    )
    if pedestrianID is None:
        return False, "pedestrian not created"
    agent.set_vehicle_abandoned_flg(True)
    agent.set_wrong_way_driving_flg(True)
    agent.set_evacuation_route_changed_flg(True)
    agent.set_agent_action_name("va")
    agent.set_vehicle_abandoned_time(current_time)
    VEHICLE_ABANDONMENT_SUCCESS_COUNT += 1
    WW_PENDING.pop(vehID, None)
    HEAD_ON_UNTIL.pop(vehID, None)
    block = float(behavior["abandoned_block_duration"])
    if block <= 0 or edge.startswith(":"):
        _clear_abandoned_vehicle(vehID, current_time)
        ABANDON_STATS["removed_immediately"] += 1
        removed_at = current_time
    else:
        traci.vehicle.setSpeed(vehID, 0.0)          # 最大減速度（vType の decel）以内で止まる
        ABANDONED_BLOCKING[vehID] = current_time + block
        ABANDON_STATS["blocking"] += 1
        removed_at = current_time + block
    ABANDONMENT_ROWS.append({                      # B20
        "driver_id": _logical_driver_id(vehID), "sumo_vehicle_id": vehID, "pedestrian_id": pedestrianID,
        "abandoned_time": current_time, "edge": edge, "lane_position": lane_position,
        "walking_distance": walking_distance, "vehicle_removed_at": removed_at,
    })
    return True, "executed"


def _clear_abandoned_vehicle(vehID: str, current_time: float) -> None:
    """車線を空ける。behavior.abandoned_after_block = "shoulder" なら、車両を路肩に最後まで残す（SPEC v5 6.8 節）。
    交差点の中の車両は、路肩がないので取り除く。"""
    if CFG["behavior"]["abandoned_after_block"] == "shoulder":
        lane_id = traci.vehicle.getLaneID(vehID)
        if lane_id and not lane_id.startswith(":"):
            edge, lane = lane_id.rsplit("_", 1)
            position = traci.vehicle.getLanePosition(vehID)
            SHOULDER_CARS.append(_shoulder.ShoulderCar(vehID, edge, position, int(lane), current_time))
            _shoulder.draw(vehID, edge, position, int(lane), float(CFG["vehicle_type"]["length"]),
                           float(CFG["vehicle_type"]["width"]))
        else:
            ABANDON_STATS["removed_in_junction"] += 1
    traci.vehicle.remove(vehID)


def _wrong_way_beside(near: list, pass_range: float) -> list:
    """路肩の車両の真横（前後 pass_range）の対向車線にいる逆走車両。"""
    return [v for v, s, wrong_way in near if wrong_way and abs(s) <= pass_range]


def _stop_pass_waiting(vehID: str, current_time: float) -> float:
    started = PASS_WAITING.pop(vehID, None)
    if started is None:
        return 0.0
    driver = _logical_driver_id(vehID)
    PASS_WAIT_TIME[driver] = PASS_WAIT_TIME.get(driver, 0.0) + current_time - started
    return current_time - started


def pass_shoulder_cars(current_time: float, slope_speed: dict) -> None:
    """路肩の車両の横を徐行で抜ける（SPEC v5 6.8 節）。

    - 前後 車長 + 最小車間 の範囲では abandoned_pass_speed 以下で走る
    - 真横の対向車線に逆走車両がいれば、手前で止まって待つ。置かれた逆走車両なら、車を降りて歩く
      （車でないと避難できない人は待つ）。すでに抜け始めた車両、止まりきれない車両はそのまま抜ける
    slope_speed: この step に入口手前の減速（式7）が指定した速度。これより速くしない
    """
    if not SHOULDER_CARS:
        return
    behavior, vt = CFG["behavior"], CFG["vehicle_type"]
    length, decel, accel = float(vt["length"]), float(vt["decel"]), float(vt["accel"])
    pass_range = length + float(vt["min_gap"])
    pass_speed = float(behavior["abandoned_pass_speed"])
    ordinary = int(behavior["head_on_opposite_lane_index"])
    limit: dict = {}
    waiting: dict = {}           # 抜けられずに止まっている車両 → parked / moving
    for car in SHOULDER_CARS:
        near = _shoulder.vehicles_near(car, back=40.0, front=pass_range, is_wrong_way=_is_wrong_way_vehicle)
        on_ordinary_lane = car.lane == ordinary
        blockers = (_wrong_way_beside(near, pass_range)
                    if on_ordinary_lane and behavior["abandoned_pass_blocked_by_wrong_way"] else [])
        for vehID, s, wrong_way in near:
            if wrong_way == on_ordinary_lane or _is_driverless(vehID) or vehID in UTURN_WAITING or vehID not in agent_by_vehID_dict:
                continue
            speed = traci.vehicle.getSpeed(vehID)
            if s >= -pass_range:
                allowed = pass_speed
                SHOULDER_PASSED.add((vehID, car.vehicle_id))
            else:
                allowed = _shoulder.speed_to_reach(-pass_range - s, pass_speed, decel)
                if blockers:
                    road = traci.vehicle.getRoadID(vehID)
                    source = road if road != car.edge and not road.startswith(":") else None
                    stop = _shoulder.stop_coordinate(car, pass_range, length, source)
                    gap = -1.0 if stop is None else stop - s       # 止まる場所がなければ、そのまま抜ける
                    if gap >= -0.5 and speed - decel <= _shoulder.speed_to_reach(gap, 0.0, decel) + 1e-6:
                        allowed = 0.0 if gap <= 0.1 else _shoulder.speed_to_reach(gap, 0.0, decel)
                        if gap <= 1.0 and speed <= 0.1:
                            waiting[vehID] = _blocker_kind(blockers)
            limit[vehID] = min(allowed, limit.get(vehID, math.inf))

    for vehID in list(PASS_WAITING):
        if vehID not in waiting:
            _stop_pass_waiting(vehID, current_time)
    for vehID, allowed in limit.items():
        allowed = min(allowed, slope_speed.get(vehID, math.inf))
        if vehID in HEAD_ON_UNTIL:
            allowed = min(allowed, float(behavior["wrong_way_slow_speed"]))
        if allowed < traci.vehicle.getSpeed(vehID) + accel:
            traci.vehicle.setSpeed(vehID, allowed)
            SHOULDER_SLOWED.add(vehID)
        else:
            _release_speed(vehID, slope_speed)
    for vehID in SHOULDER_SLOWED - set(limit):
        _release_speed(vehID, slope_speed)

    for vehID, kind in waiting.items():
        driver = _logical_driver_id(vehID)
        edge = traci.vehicle.getRoadID(vehID)
        if vehID not in PASS_WAITING:
            PASS_WAITING[vehID] = current_time
            PASS_BLOCK_ROWS.append({"driver_id": driver, "sumo_vehicle_id": vehID, "time": current_time, "edge": edge,
                                    "blocked_by": kind})
        if kind == "parked" and driver not in CAR_DEPENDENT and not edge.startswith(":"):
            vehInfo = vehInfo_by_vehID_dict[vehID]
            shelter = find_shelter_by_edgeID_connect_target_shelter(vehInfo.get_edgeID_connect_target_shelter(), shelter_list)
            waited = current_time - PASS_WAITING[vehID]
            if _leave_car_at_full_shelter(vehID, edge, vehInfo, agent_by_vehID_dict[vehID], shelter, current_time,
                                          "pass_blocked", waited):
                _stop_pass_waiting(vehID, current_time)
                SHOULDER_SLOWED.discard(vehID)


def _release_speed(vehID: str, slope_speed: dict) -> None:
    """徐行のために指定した速度を解く。ほかの規則が速度を決めている車両には触らない。"""
    if vehID not in SHOULDER_SLOWED:
        return
    SHOULDER_SLOWED.discard(vehID)
    if (vehID in slope_speed or vehID in HEAD_ON_UNTIL or vehID in UTURN_WAITING or _is_driverless(vehID)
            or vehID not in traci.vehicle.getIDList()):
        return
    traci.vehicle.setSpeed(vehID, -1)


def release_abandoned_vehicles(vehIDs, current_time: float) -> bool:
    """塞ぐ時間が過ぎた乗り捨て車両を車線から外す（取り除く、または路肩に残す）。外した車両があれば True。"""
    present = set(vehIDs)
    removed = False
    for vehID, until in list(ABANDONED_BLOCKING.items()):
        if vehID not in present:
            del ABANDONED_BLOCKING[vehID]
            ABANDON_STATS["left_network_while_blocking"] += 1
            continue
        if current_time >= until:
            _clear_abandoned_vehicle(vehID, current_time)
            del ABANDONED_BLOCKING[vehID]
            removed = True
    return removed


def within_shelter_check_distance(vehID: str, shelter, step_cache) -> bool:
    """強制 U ターンの判定位置（2026-12-27, 著者の決定）: 避難地（駐車場の中心）まで
    full_shelter_check_distance [m] 以内。システムの有無によらず全員同じ。"""
    x, y = get_vehicle_position_cached(vehID, step_cache=step_cache)
    sx, sy = shelter.get_position()
    return math.hypot(x - sx, y - sy) <= float(CFG["behavior"]["full_shelter_check_distance"])


def note_uturn(old_vehID: str, new_vehID: str, current_time: float) -> None:
    """U ターン車両の置き方と、元の位置からの距離（挿入されたときに測る）を記録する。"""
    placement = dict(_vehicle_generation.LAST_UTURN_PLACEMENT)
    UTURN_PLACEMENT[placement.get("placement", "unknown")] += 1
    PENDING_UTURN_INSERTION[new_vehID] = current_time
    UTURN_ORIGIN_POSITION[new_vehID] = UTURN_LAST_POSITION.get(old_vehID)


# =========================
# Phase 4: 停止車両の監視（D8）と情報伝達の指標（D13-2）
# =========================

def monitor_stopped_vehicles(current_time: float) -> None:
    """teleport を無効にしたので、連続停止時間（SUMO の waiting time）を監視してデッドロックを報告する。"""
    threshold = float(CFG["simulation"]["stuck_report_threshold"])
    for vehID in traci.vehicle.getIDList():
        if _is_driverless(vehID) or vehID not in agent_by_vehID_dict:
            continue
        waiting = traci.vehicle.getWaitingTime(vehID)
        driver = _logical_driver_id(vehID)
        if waiting > MAX_WAITING.get(driver, 0.0):
            MAX_WAITING[driver] = waiting
        if waiting >= threshold and driver not in _STUCK_REPORTED:
            _STUCK_REPORTED.add(driver)
            STUCK_EVENTS.append({"time": current_time, "driver_id": driver, "sumo_id": vehID,
                                 "edge": traci.vehicle.getRoadID(vehID), "waiting_s": waiting})


_INFO_KEYS = (("tsunami_precursor", "tsunami_precursor"),)


def _info_origin_position(record):
    if record.kind == "tsunami_precursor":
        return TSUNAMI_SIGHT_POS.get((record.origin_id, float(record.source_time)))
    shelter = next((s for s in shelter_list if s.get_shelterID() == record.information_key), None)
    return None if shelter is None else shelter.get_position()


def record_information_metrics(vehIDs, current_time: float, step_cache) -> None:
    """D13-2: 通信の回ごとに、情報の種類ごとの保持台数・割合・情報源からの最大距離と、運転者の取得数を記録する。
    避難性能の指標とは別の file（information_timeseries.csv・information_receipts.csv）に出す。"""
    vehicles = [v for v in vehIDs if v in vehInfo_by_vehID_dict and not _is_driverless(v)]
    keys = [("tsunami_precursor", "tsunami_precursor")]
    for sid in SHELTER_ID_BY_ARRIVAL_EDGE.values():
        keys += [("shelter_congestion", sid), ("route_average_time", sid)]
    holders = {k: 0 for k in keys}
    full_holders = {sid: 0 for sid in SHELTER_ID_BY_ARRIVAL_EDGE.values()}
    max_distance = {k: 0.0 for k in keys}
    for vehID in vehicles:
        info = vehInfo_by_vehID_dict[vehID]
        driver = _logical_driver_id(vehID)
        position = None
        for kind, key in keys:
            record = info.get_information_record(kind, key)
            if record is None or record.origin_type == "legacy":
                # "legacy" は初期化で入る「収容率 0（t = 0）」の仮の値で、避難地や視認から得た情報ではない
                continue
            holders[(kind, key)] += 1
            if kind == "shelter_congestion" and float(record.payload) >= CFG["communication"]["shelter_full_threshold"]:
                full_holders[key] += 1
            origin = _info_origin_position(record)
            if origin is not None:
                if position is None:
                    position = get_vehicle_position_cached(vehID, step_cache=step_cache)
                max_distance[(kind, key)] = max(max_distance[(kind, key)],
                                                math.hypot(position[0] - origin[0], position[1] - origin[1]))
            first_key = (driver, kind, key)
            if first_key not in _INFO_FIRST_HOLD:
                _INFO_FIRST_HOLD.add(first_key)
                INFO_RECEIPTS.append({
                    "driver_id": driver, "kind": kind, "key": key, "first_hold_time": current_time,
                    "source_time": record.source_time, "delay_s": current_time - float(record.source_time),
                    "relay_hops": record.relay_hops, "origin_type": record.origin_type, "origin_id": record.origin_id,
                })
    n = len(vehicles)
    row = {"time": current_time, "vehicles_in_network": n}
    for kind, key in keys:
        label = "tsunami" if kind == "tsunami_precursor" else f"{kind}:{key}"
        row[f"{label}_holders"] = holders[(kind, key)]
        row[f"{label}_fraction"] = holders[(kind, key)] / n if n else 0.0
        row[f"{label}_max_distance_m"] = max_distance[(kind, key)]
    for sid, count in full_holders.items():
        row[f"shelter_full:{sid}_holders"] = count
    acquired = Counter()
    for agent in agent_list:
        acquired["tsunami"] += agent.get_tsunami_info_obtained_flg()
        acquired["congestion"] += agent.get_route_congestion_info_obtained_flg()
        acquired["shelter_full"] += agent.get_shelter_full_info_obtained_flg()
    for name in ("tsunami", "congestion", "shelter_full"):
        row[f"acquired_{name}_drivers"] = acquired[name]
    INFO_TIMESERIES.append(row)


def _is_driverless(vehID: str) -> bool:
    """運転者のいない車両（乗り捨てて塞いでいる車両、逆走車線の終端付近で降りて置かれた車両）。"""
    return vehID in ABANDONED_BLOCKING or vehID in WW_PARKED


def _in_congestion(vehID: str) -> bool:
    """渋滞の中にいるか（判断の時刻ごと）。v5 6.2 節: mode = "window" は直近の平均速度と前方の台数で決める。"""
    if JAM is None:
        return is_vehID_in_congested_edge(vehID=vehID, threshold_speed=THRESHOLD_SPEED)
    return JAM.update(vehID, lambda: _road_scan.count_vehicles_ahead(
        vehID, float(CFG["congestion_detection"]["ahead_distance"]), CFG["behavior"]["wrong_way_lane_index"],
        CFG["vehicle_type"]["wrong_way_id"]))


def _note_reentry(driver: str, inside: bool, encountered: bool, current_time: float) -> float:
    """行動せずに渋滞を抜けて、また入った回を記録する。戻り値: 今また入ったなら、外にいた時間（それ以外は 0）。
    外にいた時間は、carry_over_motivation なら B(t) に入れない（6.10 節）。そうでなければ B(t) に入る。"""
    if not encountered:
        LEFT_JAM.pop(driver, None)           # まだ遭っていない、または行動してリセットした
    elif not inside:
        LEFT_JAM.setdefault(driver, current_time)
    elif driver in LEFT_JAM:
        outside = current_time - LEFT_JAM.pop(driver)
        REENTRIES.setdefault(driver, []).append(outside)
        return outside
    return 0.0


def _after_uturn(old_vehID: str, new_vehID: str) -> None:
    """U ターンした車両は通常の車線に戻る。逆走中に経路変更を選ばない設定では、逆走中の印も消す
    （残すと、反対方向に通常どおり走っているのに、その後ずっと経路変更も逆走も選べない）。"""
    CROSSINGS.pop(old_vehID, None)
    if not CFG["behavior"]["route_change_while_wrong_way"]:
        agent_by_vehID_dict[new_vehID].set_wrong_way_driving_flg(False)


def _active_agent(vehID: str):
    return agent_by_vehID_dict.get(vehID)


def control_vehicles():
    global PEDESTRIAN_COUNT, VEHICLE_ABANDONMENT_SUCCESS_COUNT, WRONG_WAY_SUCCESS_COUNT, ARRIVAL_TARGET_MISMATCH

    vehIDs = traci.vehicle.getIDList()
    pedestrianIDs = traci.person.getIDList()
    current_time = traci.simulation.getTime()
    is_decision_step = _is_interval_step(current_time, DECISION_INTERVAL)
    is_comm_step = _is_interval_step(current_time, COMM_INTERVAL)
    step_cache = create_step_cache(current_time=current_time)
    behavior = CFG["behavior"]
    slope = CFG["slope_control"]
    info_cfg = CFG["information"]
    slope_speed: dict = {}               # この step に入口手前の減速が指定した速度（6.8 節の徐行で上回らないため）

    # T_cur（自車の直近の平均速度）の記録（jip_rev: runner の control_vehicles の先頭）
    _routing.update_own_speed_tracker(vehIDs, current_time)
    if JAM is not None:
        JAM.keep_only(vehIDs)
        for vehID in vehIDs:
            JAM.record(vehID, current_time, traci.vehicle.getDistance(vehID))
    section_cfg = CFG["section_congestion"]
    if section_cfg["interval_s"] > 0 and _is_interval_step(current_time, section_cfg["interval_s"]):
        SECTION_ROWS.extend(_sections.sample(current_time, section_cfg["sections"], behavior["wrong_way_lane_index"]))

    # B21: U ターンで追加した車両の挿入待ち
    for vehID in list(PENDING_UTURN_INSERTION):
        if vehID in vehIDs:
            UTURN_INSERTION_WAITS.append(current_time - PENDING_UTURN_INSERTION.pop(vehID))
            origin = UTURN_ORIGIN_POSITION.pop(vehID, None)
            if origin is not None:
                x, y = traci.vehicle.getPosition(vehID)
                UTURN_DISPLACEMENTS.append(math.hypot(x - origin[0], y - origin[1]))

    # 案C: 塞ぐ時間が過ぎた乗り捨て車両を取り除く。B18: 逆走の要求が実際に車線を移ったかを確かめる
    if release_abandoned_vehicles(vehIDs, current_time):
        vehIDs = traci.vehicle.getIDList()   # 取り除いた車両をこの step の一覧から外す
    confirm_wrong_way(vehIDs, current_time)
    process_ww_dismount(vehIDs, current_time, pedestrianIDs)

    # 通信ラウンド（jip_rev: 車両の処理より前に一括で行う）
    if COMM_MODE != "none" and is_comm_step:
        process_communication_round(active_vehicle_ids=tuple(vehIDs), current_time=current_time,
                                    step_cache=step_cache)
    if is_comm_step:
        record_information_metrics(vehIDs, current_time, step_cache)

    for current_vehID in vehIDs:
        vehInfo_by_current_vehID: VehicleInfo = vehInfo_by_vehID_dict.get(current_vehID)
        agent_by_current_vehID: Agent = agent_by_vehID_dict.get(current_vehID)

        if vehInfo_by_current_vehID is None or agent_by_current_vehID is None:
            continue
        if _is_driverless(current_vehID):
            continue  # 案C の乗り捨て車両・逆走車線の終端付近で置かれた車両は運転者がいない
        _record_vehicle_type(current_vehID)

        shelter_for_current_vehID: Shelter = find_shelter_by_edgeID_connect_target_shelter(
            vehInfo_by_current_vehID.get_edgeID_connect_target_shelter(),
            shelter_list,
        )
        current_edgeID: str = get_vehicle_road_id_cached(current_vehID, step_cache=step_cache)
        if not agent_by_current_vehID.get_created_time_flg():
            agent_by_current_vehID.set_created_time(current_time)
            agent_by_current_vehID.set_created_time_flg(True)

        # VEHINFO: 到着処理（N4: 記録先は実際に到着した避難地）
        if current_edgeID in ARRIVAL_EDGES and not vehInfo_by_current_vehID.get_arrival_flag():
            arrived_shelter = find_shelter_by_edgeID_connect_target_shelter(current_edgeID, shelter_list)
            if vehInfo_by_current_vehID.get_edgeID_connect_target_shelter() != current_edgeID:
                ARRIVAL_TARGET_MISMATCH += 1
            ARRIVAL_SHELTER[_logical_driver_id(current_vehID)] = arrived_shelter.get_shelterID()
            handle_arrival(
                current_vehID=current_vehID,
                vehInfo_by_current_vehID=vehInfo_by_current_vehID,
                agent_by_current_vehID=agent_by_current_vehID,
                shelter_for_current_vehID=arrived_shelter,
                shelter_list=shelter_list,
                arrival_time_list=arrival_time_list,
                arrival_time_by_vehID_dict=arrival_time_by_vehID_dict,
                elapsed_time_list=elapsed_time_list,
            )
            traci.vehicle.remove(current_vehID)
            continue

        # 満杯の避難地の手前に来た車両は U ターンする（A16。D9: 決意による変更とは別に数える）
        if (current_edgeID in behavior["full_shelter_check_edges"]
                and shelter_for_current_vehID.get_congestion_rate() >= behavior["full_shelter_check_threshold"]
                and within_shelter_check_distance(current_vehID, shelter_for_current_vehID, step_cache)):
            try:
                from_edgeID, shelterID, to_edge_list = find_alternative_shelter_choice(
                    current_target_shelterID=agent_by_current_vehID.get_target_shelter(),
                    vehID=current_vehID,
                    current_edgeID=current_edgeID,
                    vehInfo=vehInfo_by_current_vehID,
                    shelter_list=shelter_list,
                    agent=agent_by_current_vehID,
                )
                outcome = "uturn"
            except traci.exceptions.TraCIException as e:
                diag.note_exception("full_shelter_uturn", e)
                continue
            if from_edgeID != "" and shelterID != "":
                if not to_edge_list:
                    # DICOMO2026 実装と同じく、候補がなければこの車両の処理を打ち切る
                    diag.note_exception("full_shelter_uturn_no_candidate")
                    continue
                outcome = handle_blocked_forced_uturn(
                    current_vehID, current_edgeID, vehInfo_by_current_vehID, agent_by_current_vehID,
                    shelter_for_current_vehID, from_edgeID, to_edge_list[0], current_time)
                if outcome == "stay":
                    continue
            if from_edgeID != "" and shelterID != "" and outcome == "uturn":
                target_before = vehInfo_by_current_vehID.get_target_shelter()
                logical_id = ROUTE_CHANGES.logical_id(current_vehID)
                UTURN_LAST_POSITION[current_vehID] = traci.vehicle.getPosition(current_vehID)
                ok, new_vehID, before, after, error = ROUTE_CHANGES.execute_generated_vehicle_route_change(
                    target_vehID=current_vehID,
                    vehInfo_by_target_vehID=vehInfo_by_current_vehID,
                    agent_by_target_vehID=agent_by_current_vehID,
                    from_edgeID=from_edgeID,
                    new_shelterID=shelterID,
                    to_edgeID=to_edge_list[0],
                )
                if ok:
                    note_uturn(current_vehID, new_vehID, current_time)
                    ROUTE_CHANGES.mark_success(
                        logical_vehicle_id=logical_id, sumo_vehicle_id_before=current_vehID,
                        sumo_vehicle_id_after=new_vehID, agent=agent_by_current_vehID,
                        decision_time=current_time, execution_time=current_time, reason="shelter_full",
                        from_edge_id=from_edgeID, target_shelter_id=shelterID, route_before=before,
                        route_after=after, change_type="uturn", target_before=target_before,
                    )
                    if CFG["route_evaluation"]["forced_uturn_marks_full"]:
                        agent_by_vehID_dict[new_vehID].zsn_self_observed_full.add(target_before)
                    _after_uturn(current_vehID, new_vehID)
                    reset_motivation_after_action(agent=_active_agent(new_vehID), current_time=current_time)
                    continue
                ROUTE_CHANGES.mark_failure(
                    logical_vehicle_id=logical_id, sumo_vehicle_id=current_vehID, decision_time=current_time,
                    reason="shelter_full", from_edge_id=from_edgeID, target_shelter_id=shelterID,
                    route_before=before, failure_reason=error, change_type="uturn", target_before=target_before,
                )

        # B6・B7: 逆走車両と、前方から向かってくる対向車両
        if agent_by_current_vehID.get_wrong_way_driving_flg() and current_vehID not in HEAD_ON_UNTIL:
            detect_head_on(current_vehID, current_edgeID, current_time)

        # 避難所手前の坂道の速度制御（式7 ＋ JIP の密度係数・平滑化。B8）
        if not vehInfo_by_current_vehID.get_decline_edge_arrival_flag():
            if not (CFG["lane_change"]["preserve_wrong_way_mode"]
                    and (current_vehID in WW_PENDING or agent_by_current_vehID.get_wrong_way_driving_flg())):
                # N3: 逆走中・逆走の要求中の車両は、逆走の lane change mode を毎 step 上書きしない
                traci.vehicle.setLaneChangeMode(current_vehID, CFG["lane_change"]["per_step_mode"])
            pre_edgeID_near_shelter_flag = is_pre_edgeID_near_shelter(
                current_edgeID=current_edgeID,
                edgeID_near_shelter=vehInfo_by_current_vehID.get_edgeID_connect_target_shelter(),
                custome_edge_list=custome_edge_list,
            )
            if (pre_edgeID_near_shelter_flag and vehInfo_by_current_vehID.get_target_shelter() in slope["shelters"]
                    and not vehInfo_by_current_vehID.get_decline_edge_arrival_flag()):
                local_density = get_local_density(vehID=current_vehID, radius=slope["density_radius"])
                apply_gap_density_speed_control(
                    vehID=current_vehID,
                    local_density=local_density,
                    v_free=slope["v_free"],
                    v_min=slope["v_min"],
                    gap_min=slope["gap_min"],
                    tau=slope["tau"],
                    alpha=slope["alpha"],
                    slow_time=slope["slow_time"],
                )
                slope_speed[current_vehID] = _traffic_state._prev_speed_cmd[current_vehID]

        if not vehInfo_by_current_vehID.get_arrival_flag():
            # 情報の取得（N1: DICOMO2026 と同じく通信可の車両だけ。information.direct_sighting_requires_comm）
            can_acquire = vehInfo_by_current_vehID.get_vehicle_comm_enabled_flag() or not info_cfg["direct_sighting_requires_comm"]
            if can_acquire:
                if (not agent_by_current_vehID.get_tsunami_info_obtained_flg()
                        and vehInfo_by_current_vehID.has_tsunami_precursor_info()):
                    agent_by_current_vehID.set_tsunami_info_obtained_time(current_time)
                    agent_by_current_vehID.set_tsunami_info_obtained_flg(True)
                    _note_first(current_vehID, "tsunami", current_time)
                    INFO_ACQUIRED["tsunami"] += 1
                if info_cfg["full_motivation_current_target_only"]:
                    target = agent_by_current_vehID.get_target_shelter()
                    if target not in agent_by_current_vehID.zsn_full_times and vehInfo_by_current_vehID.has_shelter_full_info(
                            shelterID=target, threshold=CFG["communication"]["shelter_full_threshold"]):
                        agent_by_current_vehID.zsn_full_times[target] = current_time
                if (not agent_by_current_vehID.get_shelter_full_info_obtained_flg()
                        and vehInfo_by_current_vehID.has_shelter_full_info(
                            shelterID=agent_by_current_vehID.get_target_shelter(),
                            threshold=CFG["communication"]["shelter_full_threshold"])):
                    agent_by_current_vehID.set_shelter_full_info_obtained_time(current_time)
                    agent_by_current_vehID.set_shelter_full_info_obtained_flg(True)
                    _note_first(current_vehID, "shelter_full", current_time)
                    INFO_ACQUIRED["shelter_full"] += 1
            # A2: 混雑情報（経路平均の表は通信でしか得られない。判定は T_step ごと）
            if (vehInfo_by_current_vehID.get_vehicle_comm_enabled_flag() and is_decision_step
                    and not agent_by_current_vehID.get_route_congestion_info_obtained_flg()):
                if congestion_info_detected(current_vehID, current_edgeID, vehInfo_by_current_vehID,
                                            agent_by_current_vehID, shelter_for_current_vehID):
                    agent_by_current_vehID.set_route_congestion_info_obtained_time(current_time)
                    agent_by_current_vehID.set_route_congestion_info_obtained_flg(True)
                    _note_first(current_vehID, "congestion_info", current_time)
                    INFO_ACQUIRED["congestion"] += 1

            in_congestion = is_decision_step and current_vehID not in WW_PENDING and _in_congestion(current_vehID)
            if is_decision_step and current_vehID not in WW_PENDING:
                outside = _note_reentry(_logical_driver_id(current_vehID), in_congestion,
                                        agent_by_current_vehID.get_encounted_congestion_flg(), current_time)
                if outside and behavior["carry_over_motivation"]:
                    agent_by_current_vehID.set_encounted_congestion_time(
                        agent_by_current_vehID.get_encounted_congestion_time() + outside)
            if in_congestion:
                traci.vehicle.setColor(current_vehID, (255, 0, 0))
                if not agent_by_current_vehID.get_encounted_congestion_flg():
                    agent_by_current_vehID.set_encounted_congestion_time(
                        current_time - CARRIED.pop(_logical_driver_id(current_vehID), 0.0))
                    agent_by_current_vehID.set_encounted_congestion_flg(True)
                    _note_first(current_vehID, "congestion", current_time)
                    ENCOUNTERS.setdefault(_logical_driver_id(current_vehID), []).append(current_time)
                decision = decide_and_act(current_vehID, current_edgeID, vehInfo_by_current_vehID,
                                          agent_by_current_vehID, shelter_for_current_vehID,
                                          current_time, step_cache, pedestrianIDs)
                if decision.executed in ("rc", "va"):
                    continue  # 経路変更で車両が作り直された、または乗り捨てた（この step の処理は終わり）

            # 津波の予兆の視認（A12: 新しい視認時刻で 1 組だけ保持。DICOMO2026 と同じく通信可否によらず記録）
            if current_edgeID == TSUNAMI_SIGN_EDGE and TSUNAMI_SIGN_START_TIME < current_time < TSUNAMI_SIGN_END_TIME:
                TSUNAMI_SIGHT_POS[(current_vehID, float(current_time))] = get_vehicle_position_cached(
                    current_vehID, step_cache=step_cache)
                vehInfo_by_current_vehID.record_direct_tsunami_precursor_information(
                    detected_time=current_time,
                    # この step の通信ラウンドは済んでいるので、次のラウンドで送る（V2V only）
                    communication_round=int(current_time // COMM_INTERVAL) + 1,
                    source_id=current_vehID,
                )

    apply_head_on_slowdown(traci.vehicle.getIDList(), current_time)
    pass_shoulder_cars(current_time, slope_speed)

    # PEDESTRIAN: 乗り捨て後の歩行者（A9: 収容台数を消費しない。N4: 実際に到着した避難地）
    for pedestrianID in pedestrianIDs:
        vehID_by_pedestrianID: str = extract_vehicle_id(pedestrianID)
        agent_by_pedestrianID: Agent = agent_by_vehID_dict.get(vehID_by_pedestrianID)
        vehInfo_by_pedestrianID: VehicleInfo = vehInfo_by_vehID_dict.get(vehID_by_pedestrianID)
        if agent_by_pedestrianID is None or vehInfo_by_pedestrianID is None:
            continue
        if not agent_by_pedestrianID.get_arrival_shelter_flg():
            road = traci.person.getRoadID(pedestrianID)
            if road in ARRIVAL_EDGES:
                ARRIVAL_SHELTER[_logical_driver_id(pedestrianID)] = SHELTER_ID_BY_ARRIVAL_EDGE[road]
                handle_arrival_for_pedestrian(
                    pedestrianID=pedestrianID,
                    vehInfo_by_current_vehID=vehInfo_by_pedestrianID,
                    agent_by_current_vehID=agent_by_pedestrianID,
                    shelter_for_current_vehID=find_shelter_by_edgeID_connect_target_shelter(road, shelter_list),
                    shelter_list=shelter_list,
                    arrival_time_list=arrival_time_list,
                    arrival_time_by_vehID_dict=arrival_time_by_vehID_dict,
                    elapsed_time_list=elapsed_time_list,
                )

    # SHELTER: 経路ごとの平均所要時間（時間窓。毎 step 計算し直す = 車両の到着でも更新される。A11・D10）
    calculate_avg_evac_time_by_route(shelter_list=shelter_list, current_time=current_time)
    for shelter in shelter_list:
        shelter.update_congestion_rate()


# =========================
# Setup
# =========================

def _logical_driver_id(sumo_id: str) -> str:
    """init_<shelter>_<n> / newveh_<shelter>_<n>_<k> / ped_<veh>_<k> → 運転者番号 n。"""
    vehicle_id = extract_vehicle_id(sumo_id) if sumo_id.startswith("ped_") else sumo_id
    parts = vehicle_id.split("_")
    return parts[3] if len(parts) > 3 else vehicle_id


def _write_vtype_file(cfg: dict, path: Path) -> None:
    vt = cfg["vehicle_type"]
    pt = cfg["pedestrian_type"]
    path.write_text(
        "<additional>\n"
        f'    <vType id="{vt["id"]}" vClass="passenger" length="{vt["length"]}" width="{vt["width"]}" '
        f'minGap="{vt["min_gap"]}" maxSpeed="{vt["max_speed"]}" accel="{vt["accel"]}" decel="{vt["decel"]}"/>\n'
        # 地図 v2（案 A）: 逆走用の車種。性能は通常の車種と同じで、lane 2 に入れる vClass だけが違う
        f'    <vType id="{vt["wrong_way_id"]}" vClass="{vt["wrong_way_vclass"]}" length="{vt["length"]}" width="{vt["width"]}" '
        f'minGap="{vt["min_gap"]}" maxSpeed="{vt["max_speed"]}" accel="{vt["accel"]}" decel="{vt["decel"]}"/>\n'
        # 歩行者は desiredMaxSpeed だけだと SUMO の歩行モデルで約 1.5% 上回るため、maxSpeed も同じ値にする
        f'    <vType id="{pt["id"]}" vClass="pedestrian" maxSpeed="{pt["speed"]}" '
        f'desiredMaxSpeed="{pt["speed"]}" speedFactor="1"/>\n'
        "</additional>\n",
        encoding="utf-8",
    )


def _configure_modules(cfg: dict) -> None:
    base = cfg["motivation"]["base"]
    _motivation.configure_base_motivation(
        b_min=base["b_min"], b_max=base["b_max"], k1=base["k1"], k2=base["k2"], t1=base["t1"], t2=base["t2"]
    )
    _motivation.configure_visibility_distance(cfg["driver"]["visibility_distance"])
    slope = cfg["slope_control"]
    _traffic_state.configure_density_coeff(
        k=slope["density_coeff_k"], inflection=slope["density_coeff_inflection"], coeff_min=slope["density_coeff_min"]
    )
    configure_density_normalizer(slope["density_normalizer"])
    jam = cfg["congestion_detection"]
    configure_congestion_detection(**{k: jam[k] for k in (
        "leader_search_dist", "leader_gap_threshold", "density_threshold", "front_vehicle_threshold")})
    global JAM
    JAM = WindowCongestion(window_s=jam["window_s"], enter_speed=jam["enter_speed"], exit_speed=jam["exit_speed"],
                           min_vehicles_ahead=jam["min_vehicles_ahead"]) if jam["mode"] == "window" else None
    _vehicle_generation.VEHICLE_TYPE_ID = cfg["vehicle_type"]["id"]
    _abandonment.PEDESTRIAN_TYPE_ID = cfg["pedestrian_type"]["id"]

    # jip_rev の設定（runner の「改訂(JIP 26-S015f): フラグに応じた設定」と同じ変数。値は config）
    rev = cfg["route_evaluation"]
    _routing.FREE_FLOW_SPEED = float(rev["free_flow_speed"])
    _routing.UTURN_REQUIRE_OPPOSITE_EDGE = bool(rev["uturn_require_opposite_edge"])
    _routing.ALTERNATIVE_FROM_TABLE = bool(rev["alternative_from_table"])
    _routing.REQUIRE_TABLE_FOR_CANDIDATES = bool(rev["require_table_for_candidates"])
    _routing.TCUR_SIGNAL_WAIT = rev["tcur_signal_wait"]
    _routing.SIGNAL_WAIT_S = 0.0
    _routing.TCUR_SPEED_MODE = rev["tcur_speed_mode"]
    _routing.TCUR_SPEED_WINDOW_S = float(rev["tcur_speed_window_s"])
    _routing.TCUR_SPEED_MIN_HISTORY_S = float(rev["tcur_speed_min_history_s"])
    _routing.TCUR_SPEED_SINCE_X = False            # JIP の地図の交差点 X に固有（使わない）
    _routing.TCUR_SPEED_SINCE_SIGNAL = bool(rev["tcur_speed_since_signal"])
    _routing.MIN_ROUTE_EVALUATION_SPEED = float(rev["tcur_min_speed"])
    _routing.MAJORITY_REQUIRE_POSITIVE_GAIN = False  # JIP の同調モデル用（使わない）
    _routing.ROUTE_INFO_TTL_S = float(rev["route_info_ttl_s"])
    _vehicle_info_module.ROUTE_INFO_TTL_S = float(rev["route_info_ttl_s"])
    _routing.CANDIDATE_FILTER = _uturn_candidate_filter
    _routing.DECISION_LOGGER = None
    # 地図固有の値（ZSN2027）
    _routing.ORIGIN_EDGE_IDS = frozenset(rev["origin_edges"])
    _routing.V2V_PREFIX_INITIAL_COMMON_PREFIX = tuple(rev["initial_common_prefix"])
    _routing.V2V_ROUTE_FAMILY_MARKERS = {k: set(v) for k, v in rev["route_family_markers"].items()}
    _routing.ALLOW_SAME_DESTINATION_CANDIDATES = bool(rev["allow_same_destination_candidates"])
    _routing.ALLOW_SAME_DESTINATION_UTURN = bool(rev["allow_same_destination_uturn"])
    _routing.SHELTER_BY_ENTRANCE_EDGE = {s["arrival_edge"]: sid for sid, s in cfg["shelters"].items()}
    _routing._EDGE_LENGTH_CACHE.clear()
    _routing._ROUTE_EDGES_CACHE.clear()
    for state in (_routing.POST_X_ENTRY_TIME, _routing._LAST_ROAD, _routing.SIGNAL_PASS_TIME,
                  _routing.SIGNAL_STOPPED_EXCLUDED):
        state.clear()
    _routing.OWN_SPEED_TRACKER = _routing.OwnSpeedTracker()
    _routing._TLS_INCOMING_EDGES = None
    _evacuation_time.AVG_WINDOW_S = float(rev["avg_window_s"])
    _evacuation_time.AVG_WINDOW_MIN_SAMPLES = int(rev["avg_window_min_samples"])
    _arrival.TRAVEL_TIME_OFFSET = float(rev["travel_time_offset"])  # A10
    _arrival.ARRIVAL_RECORDER = None
    info = cfg["information"]
    _vehicle_info_module.TSUNAMI_PREFER_NEWER = bool(info["tsunami_prefer_newer"])      # D11・A12
    _vehicle_info_module.ROUTE_TABLE_PER_SHELTER = bool(info["route_table_per_shelter"])  # D16


def _reset_state() -> None:
    global VEHICLE_NUM, ROUTE_NUM, WRONG_WAY_SUCCESS_COUNT, PEDESTRIAN_COUNT
    global VEHICLE_ABANDONMENT_SUCCESS_COUNT, TELEPORT_COUNT, HEAD_ON_PAIRS, ARRIVAL_TARGET_MISMATCH
    VEHICLE_NUM = ROUTE_NUM = WRONG_WAY_SUCCESS_COUNT = 0
    PEDESTRIAN_COUNT = VEHICLE_ABANDONMENT_SUCCESS_COUNT = TELEPORT_COUNT = 0
    HEAD_ON_PAIRS = ARRIVAL_TARGET_MISMATCH = 0
    for container in (custome_edge_list, shelter_list, vehInfo_list, agent_list, vehID_list,
                      arrival_time_list, elapsed_time_list, UTURN_INSERTION_WAITS):
        container.clear()
    for mapping in (arrival_time_by_vehID_dict, agent_by_vehID_dict, vehInfo_by_vehID_dict,
                    HEAD_ON_UNTIL, PENDING_UTURN_INSERTION):
        mapping.clear()
    for counter in (OBSERVED_VEHICLE_TYPES, COMM_STATS, INFO_ACQUIRED, WW_STATS, ABANDON_STATS,
                    DECISION_STATS, REJECTION_REASONS, COLLISION_STATS, UTURN_PLACEMENT):
        counter.clear()
    WW_PENDING.clear()
    ABANDONED_BLOCKING.clear()
    WW_DISMOUNT_TARGET.clear()
    WW_PARKED.clear()
    WW_PARKED_SETTLED.clear()
    WW_DISMOUNT_ROWS.clear()
    WW_DISMOUNT_STATS.clear()
    UTURN_LAST_POSITION.clear()
    UTURN_ORIGIN_POSITION.clear()
    UTURN_DISPLACEMENTS.clear()
    for container in (SCHEDULED_DEPART, ARRIVAL_SHELTER, MAX_WAITING, TSUNAMI_SIGHT_POS):
        container.clear()
    for container in (WW_CONFIRMED, _STUCK_REPORTED, _INFO_FIRST_HOLD):
        container.clear()
    for container in (STUCK_EVENTS, INFO_TIMESERIES, INFO_RECEIPTS):
        container.clear()
    ABANDONMENT_ROWS.clear()
    for container in (CAR_DEPENDENT, CROSSINGS, FIRST_TIMES, ENCOUNTERS, CARRIED, LEFT_JAM, REENTRIES, WW_ROWS, WW_COUNT, UTURN_WAITING, UTURN_ENTRANCE,
                      UTURN_GAVE_UP_WW, UTURN_BLOCK_ROWS, UTURN_WAIT_TIME, FORCED_DISMOUNT_ROWS, WW_START_BLOCKED,
                      SECTION_ROWS, SHOULDER_CARS, SHOULDER_SLOWED, SHOULDER_PASSED, PASS_WAITING, PASS_WAIT_TIME,
                      PASS_BLOCK_ROWS):
        container.clear()
    _road_scan.reset()
    _shoulder.reset()
    _observation.reset()
    _SEEN_SUMO_VEHICLES.clear()
    diag.reset()


def departure_times(demand: dict, count: int, departure_rng) -> list:
    """出発地 1 つ分の出発予定時刻（2026-12-30）。poisson: 指数分布の間隔の累積（最初の出発も 0 からの間隔）。"""
    interval = float(demand["vehicle_interval"])
    process = demand["departure_process"]
    if process == "fixed_interval":
        return [k * interval for k in range(count)]
    if process == "poisson":
        if departure_rng is None:
            raise ValueError("departure_process = poisson needs the departure random stream")
        return [float(t) for t in np.cumsum(departure_rng.exponential(interval, size=count))]
    raise ValueError(f"unknown demand.departure_process: {process!r}")


def generate_demand(cfg: dict, start_end: dict, edgeID_by_shelterID: dict, demand_rng, departure_rng=None) -> list:
    """A15・B4: config の台数・一定間隔で初期車両を生成し、台数を検査する。"""
    global VEHICLE_NUM, ROUTE_NUM
    demand = cfg["demand"]
    generated: list = []
    for start_edge in demand["vehicles_by_start_edge"]:
        if start_edge not in start_end:
            raise ValueError(f"start edge {start_edge} is not in {cfg['network']['start_end_file']}")
    for start_edgeID, end_edgeID_list in start_end.items():
        assigned = int(demand["vehicles_by_start_edge"].get(start_edgeID, 0))
        if assigned == 0:
            continue
        probabilities = demand["destination_probabilities"][start_edgeID]
        if len(probabilities) != len(end_edgeID_list):
            raise ValueError(
                f"destination_probabilities.{start_edgeID} has {len(probabilities)} entries, "
                f"start_end file has {len(end_edgeID_list)} destinations"
            )
        times = departure_times(demand, assigned, departure_rng)
        for k in range(assigned):
            selected_end_edgeID = choose_edge_with_rng(end_edgeID_list, probabilities, demand_rng)
            target_shelterID = find_shelterID_by_edgeID_by_shelterID(
                edgeID=selected_end_edgeID, edgeID_by_shelterID=edgeID_by_shelterID
            )
            scheduled = depart_time = times[k]
            VEHICLE_NUM, ROUTE_NUM, ids, _ = generate_simple_init_vehID(
                from_edgeID=start_edgeID,
                to_edgeID=selected_end_edgeID,
                shelterID=target_shelterID,
                generate_interval=float(demand["vehicle_interval"]),
                generate_route_count=ROUTE_NUM,
                generate_veh_count=VEHICLE_NUM,
                depart_time=depart_time,
            )
            generated.extend(ids)
            for vid in ids:
                SCHEDULED_DEPART[vid] = scheduled
    if len(generated) != demand["num_vehicles"]:
        raise RuntimeError(
            f"generated {len(generated)} vehicles, but demand.num_vehicles = {demand['num_vehicles']}"
        )
    return generated


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description="ZSN2027 evacuation simulation")
    parser.add_argument("--config", required=True, help="TOML config (e.g. scenarios/zsn2027/configs/base.toml)")
    parser.add_argument("--seed", required=True, type=int, help="master seed (run_id)")
    parser.add_argument("--set", action="append", default=[], metavar="KEY=VALUE",
                        help="override a config value, e.g. condition.active_rate=0.9 (repeatable)")
    parser.add_argument("--output-dir", help="run directory (default: results/<run.name>/seed_<seed>)")
    parser.add_argument("--overwrite", action="store_true", help="allow writing into a non-empty run directory")
    parser.add_argument("--sumo-home", default=None, help="SUMO_HOME (default: $SUMO_HOME or repository sumo/)")
    parser.add_argument("--gui", action="store_true", help="run sumo-gui instead of sumo (requires --backend traci)")
    parser.add_argument("--backend", choices=("libsumo", "traci"), default="traci",
                        help="libsumo (in-process, default of run_zsn2027.py for headless runs) or traci (socket)")
    parser.add_argument("--debug", action="store_true", help="verbose per-step output")
    return parser.parse_args(argv)


def sumocfg_input_files(sumocfg: Path) -> dict:
    """sumocfg の <input> にある net-file・route-files を、sumocfg からの相対で解決して返す（provenance 用）。"""
    import xml.etree.ElementTree as ET

    root = ET.parse(sumocfg).getroot()
    found = {}
    for key in ("net-file", "route-files"):
        node = root.find(f"input/{key}")
        if node is None or "," in node.get("value", ""):
            raise SystemExit(f"{sumocfg}: <input><{key}> must name exactly one file")
        found[key] = (sumocfg.parent / node.get("value")).resolve()
    node = root.find("input/additional-files")
    found["additional-files"] = ([(sumocfg.parent / v.strip()).resolve() for v in node.get("value").split(",") if v.strip()]
                                 if node is not None else [])
    return found


def apply_signals(cfg: dict) -> None:
    """信号（2026-12-30、JIP 改訂版の方式）: 4 交差点の program を config の秒数で動かす（paper_tls.py と同じ）。
    信号なし（simulation.tls_all_off）のときは何もしない（SUMO が信号を止めている）。"""
    if cfg["simulation"]["tls_all_off"]:
        return
    sig = cfg["signals"]
    all_ids = set(traci.trafficlight.getIDList())
    if all_ids != set(sig["tls_ids"]):
        raise RuntimeError(f"traffic lights in net = {sorted(all_ids)}, expected {sorted(sig['tls_ids'])}")
    for tls_id in sig["tls_ids"]:
        logics = [lg for lg in traci.trafficlight.getAllProgramLogics(tls_id) if lg.programID == sig["program_id"]]
        if not logics or len(logics[0].phases) != 4:
            raise RuntimeError(f"{tls_id}: program {sig['program_id']!r} with 4 phases not found")
        phases = []
        for i, ph in enumerate(logics[0].phases):
            dur = float(sig["green_s"] if i % 2 == 0 else sig["yellow_s"])
            phases.append(traci.trafficlight.Phase(dur, ph.state, dur, dur))
        traci.trafficlight.setProgramLogic(tls_id, traci.trafficlight.Logic(sig["program_id"], 0, 0, phases))
        traci.trafficlight.setProgram(tls_id, sig["program_id"])
        traci.trafficlight.setPhase(tls_id, 0)


def _prepare_run_dir(args, cfg) -> Path:
    run_dir = Path(args.output_dir) if args.output_dir else DEFAULT_RESULTS_DIR / cfg["run"]["name"] / f"seed_{args.seed}"
    run_dir = run_dir.resolve()
    if run_dir.exists() and any(run_dir.iterdir()) and not args.overwrite:
        raise FileExistsError(f"{run_dir} is not empty (use --overwrite)")
    run_dir.mkdir(parents=True, exist_ok=True)
    return run_dir


def prepare(argv=None) -> dict:
    """設定を読み、SUMO を起動し、車両・運転者を生成して run_config.json を書く（run の直前まで）。"""
    global CFG, END_SIMULATION_TIME, COMM_RANGE, DECISION_INTERVAL, COMM_INTERVAL, COMM_MODE, THRESHOLD_SPEED
    global TSUNAMI_SIGN_EDGE, TSUNAMI_SIGN_START_TIME, TSUNAMI_SIGN_END_TIME, ARRIVAL_EDGES
    global SHELTER_ID_BY_ARRIVAL_EDGE, ROUTE_CHANGES, COMM_ENABLED_INITIAL

    args = parse_args(argv)
    cfg = load_config(args.config, args.set)
    CFG = cfg
    _reset_state()
    diag.set_debug(args.debug)
    _configure_modules(cfg)

    END_SIMULATION_TIME = float(cfg["simulation"]["end_time"])
    COMM_RANGE = float(cfg["communication"]["range"])
    COMM_INTERVAL = float(cfg["communication"]["interval"])
    COMM_MODE = cfg["condition"]["communication_mode"]
    DECISION_INTERVAL = float(cfg["simulation"]["decision_interval"])
    THRESHOLD_SPEED = float(cfg["simulation"]["congestion_threshold_speed"])
    TSUNAMI_SIGN_EDGE = cfg["tsunami"]["sign_edge"]
    TSUNAMI_SIGN_START_TIME = float(cfg["tsunami"]["sign_start_time"])
    TSUNAMI_SIGN_END_TIME = float(cfg["tsunami"]["sign_end_time"])
    ARRIVAL_EDGES = tuple(s["arrival_edge"] for s in cfg["shelters"].values())
    SHELTER_ID_BY_ARRIVAL_EDGE = {s["arrival_edge"]: sid for sid, s in cfg["shelters"].items()}

    actual_backend = "libsumo" if traci.__name__.startswith("libsumo") else "traci"
    if actual_backend != args.backend:
        raise RuntimeError(f"--backend {args.backend} but the loaded module is {traci.__name__} "
                           "(start runs with scenarios/zsn2027/code/run_zsn2027.py)")
    if args.gui and actual_backend != "traci":
        raise RuntimeError("--gui requires the traci backend")
    run_dir = _prepare_run_dir(args, cfg)
    sumo_home = os.environ.get("SUMO_HOME", "")
    sumo_binary = checkBinary("sumo-gui" if args.gui else "sumo")
    seed = int(args.seed)
    stream_seeds = all_stream_seeds(seed)

    net_cfg = cfg["network"]
    sumocfg = DATA_DIR / (net_cfg["sumocfg_tls_off"] if cfg["simulation"]["tls_all_off"] and net_cfg["sumocfg_tls_off"]
                          else net_cfg["sumocfg"])
    sumocfg_inputs = sumocfg_input_files(sumocfg)   # 地図 v2: 記録する net は sumocfg が指すもの
    start_end_path = DATA_DIR / cfg["network"]["start_end_file"]
    vtype_path = run_dir / "zsn2027_vtypes.add.xml"
    _write_vtype_file(cfg, vtype_path)
    additional_files = sumocfg_inputs["additional-files"]   # 駐車場と、信号ありなら JIP 方式の信号（tls_jip.add.xml）
    tripinfo_path = run_dir / "tripinfo.xml"

    sumo_cmd = [
        sumo_binary,
        "-c", str(sumocfg),
        "--additional-files", ",".join(str(p) for p in [*additional_files, vtype_path]),
        "--tripinfo-output", str(tripinfo_path),
        "--tls.all-off", "true" if cfg["simulation"]["tls_all_off"] else "false",   # 信号の有無（2026-12-30）
        "--time-to-teleport", str(cfg["simulation"]["time_to_teleport"]),
        "--collision.action", cfg["simulation"]["collision_action"],
        "--step-length", str(cfg["simulation"]["step_length"]),
        "--seed", str(sumo_seed(seed)),
        "--no-step-log", "true",
    ]
    traci.start(sumo_cmd)
    apply_signals(cfg)

    edgeID_by_shelterID = {sid: s["arrival_edge"] for sid, s in cfg["shelters"].items()}
    shelter_capacity_by_ID = {sid: s["capacity"] for sid, s in cfg["shelters"].items()}
    shelters: list = []
    for shelterID, near_edgeID in edgeID_by_shelterID.items():
        shelters = init_shelter(
            shelterID=shelterID,
            shelter_capacity_by_ID=shelter_capacity_by_ID,
            near_edgeID=near_edgeID,
            shelter_list=shelters,
        )
    shelter_list.extend(shelters)
    custome_edge_list.extend(init_custome_edge())
    start_end = import_start_end_edgeIDs_from_json(file_path=str(start_end_path))

    generated = generate_demand(cfg, start_end, edgeID_by_shelterID, make_rng(seed, "demand"),
                                make_rng(seed, "departure"))
    vehID_list.extend(generated)

    type_rng = make_rng(seed, "attribute_type")
    equipment_rng = make_rng(seed, "equipment")
    type_draws = {vehID: float(type_rng.random()) for vehID in vehID_list}
    equipment_draws = {vehID: float(equipment_rng.random()) for vehID in vehID_list}
    # v5 6.6 節: 車でないと避難できない人。専用の stream なので、割合が 0 ならほかの乱数も結果も変わらない
    car_rng = make_rng(seed, "car_dependent")
    CAR_DEPENDENT.update(_logical_driver_id(vehID) for vehID in vehID_list
                         if float(car_rng.random()) < float(cfg["condition"]["car_dependent_rate"]))
    # 通信方式 none では通信機器を割り当てない（全車両が通信不可）
    equipped_rate = 0.0 if COMM_MODE == "none" else float(cfg["condition"]["v2v_capable_rate"])

    vehInfo_list.extend(init_vehicleInfo_list_base(
        vehIDs=vehID_list,
        shelter_list=shelter_list,
        v2v_capable_vehicle_rate=equipped_rate,
        equipment_draws=equipment_draws,
    ))
    agent_list.extend(init_agent_list(
        vehIDs=vehID_list,
        edgeID_by_shelterID=edgeID_by_shelterID,
        active_rate=float(cfg["condition"]["active_rate"]),
        attributes_config=cfg["attributes"],
        type_draws=type_draws,
        value_rng=make_rng(seed, "attribute_value"),
        truncation=cfg["attributes_truncation"],
    ))
    info = cfg["motivation"]["info"]
    set_motivation_curve_dicts_to_agents(
        agent_list,
        rho=info["rho"],
        delta=info["delta"],
        base_max_time=cfg["motivation"]["base"]["table_max_time"],
        info_max_time=info["table_max_time"],
    )
    vehInfo_by_vehID_dict.update({v.get_vehID(): v for v in vehInfo_list})
    agent_by_vehID_dict.update({a.get_vehID(): a for a in agent_list})
    COMM_ENABLED_INITIAL = sum(1 for v in vehInfo_list if v.get_vehicle_comm_enabled_flag())
    init_driver_behavior(vehIDs=vehID_list, lane_change_mode=cfg["lane_change"]["initial_mode"])
    ROUTE_CHANGES = RouteChangeManager(
        shelter_by_entrance_edge=SHELTER_ID_BY_ARRIVAL_EDGE,
        agent_by_vehID_dict=agent_by_vehID_dict,
        vehInfo_by_vehID_dict=vehInfo_by_vehID_dict,
        agent_list=agent_list,
        vehInfo_list=vehInfo_list,
        max_motivated_changes=cfg["behavior"]["max_route_changes"],
    )

    initial_agents = list(agent_list)  # 初期抽選値の記録用（U ターンで Agent が置き換わる前）

    run_config = {
        "schema": "zsn2027.run_config.v1",
        "phase": 3,
        "seed": seed,
        "stream_seeds": stream_seeds,
        "config_path": str(Path(args.config).resolve().relative_to(provenance.REPO_DIR)),
        "overrides": list(args.set),
        "config": cfg,
        "sumo_command": [str(x) for x in sumo_cmd],
        "git": provenance.git_info(),
        "code_tree_sha256": provenance.code_tree_hash(),
        "input_files": provenance.input_file_hashes({
            "config": Path(args.config),
            "sumocfg": sumocfg,
            "net": sumocfg_inputs["net-file"],
            "routes": sumocfg_inputs["route-files"],
            **{f"additional:{p.name}": p for p in additional_files},
            "start_end": start_end_path,
        }),
        "environment": provenance.environment_info(sumo_binary, sumo_home),
        "copied_from": {"evacsim": "66bdda9", "dicomo2026_runner": "66bdda9", "demand_file": "b527323",
                        "jip_rev": "35f9c7e (branch jip/revision-26S015f)"},
        "debug": bool(args.debug),
        "gui": bool(args.gui),
        "sumo_backend": actual_backend,
    }
    (run_dir / "run_config.json").write_text(json.dumps(run_config, indent=2, ensure_ascii=False), encoding="utf-8")
    return {"args": args, "cfg": cfg, "run_dir": run_dir, "seed": seed, "initial_agents": initial_agents,
            "type_draws": type_draws, "equipment_draws": equipment_draws}


def finish(context: dict) -> Path:
    """SUMO を閉じて出力を書く。"""
    cfg, run_dir, seed = context["cfg"], context["run_dir"], context["seed"]
    initial_agents = context["initial_agents"]
    type_draws, equipment_draws = context["type_draws"], context["equipment_draws"]
    still_vehicles = list(traci.vehicle.getIDList())
    still_persons = list(traci.person.getIDList())
    traci.close()
    sys.stdout.flush()
    ROUTE_CHANGES.assert_consistency()

    summary = build_summary(cfg, initial_agents, still_vehicles, still_persons)
    modules = provenance.loaded_module_report()
    summary["loaded_modules"] = modules
    summary["v5"] = build_v5_summary(initial_agents, equipment_draws)
    (run_dir / "summary.json").write_text(json.dumps(summary, indent=2, ensure_ascii=False), encoding="utf-8")
    write_arrivals(run_dir / "arrivals.csv")
    write_agents(run_dir / "agents.csv", initial_agents, type_draws, equipment_draws)
    write_route_changes(run_dir / "route_changes.csv")
    write_abandonment(run_dir / "abandonment.csv")
    write_ww_dismount(run_dir / "ww_dismount.csv")
    write_vehicles(run_dir / "vehicles.csv", initial_agents, equipment_draws)
    write_v5_outputs(run_dir, initial_agents, equipment_draws)
    write_rows(run_dir / "information_timeseries.csv", INFO_TIMESERIES)
    write_rows(run_dir / "information_receipts.csv", INFO_RECEIPTS)
    if modules["evacsim_modules"] or modules["foreign_repo_modules"]:
        raise RuntimeError(f"modules outside scenarios/zsn2027/code were loaded: {modules}")
    print(f"[zsn2027] seed={seed} mode={COMM_MODE} arrived={summary['arrived_drivers']}/{summary['generated_drivers']} "
          f"unarrived={summary['unarrived_drivers']} -> {run_dir}")
    return run_dir


def main(argv=None) -> Path:
    context = prepare(argv)
    run()
    return finish(context)


def build_summary(cfg, initial_agents, still_vehicles, still_persons) -> dict:
    arrived_logical = {_logical_driver_id(k) for k in arrival_time_by_vehID_dict}
    by_vehicle = sum(1 for k in arrival_time_by_vehID_dict if not k.startswith("ped_"))
    by_foot = sum(1 for k in arrival_time_by_vehID_dict if k.startswith("ped_"))
    generated = len(vehID_list)

    # 平均渋滞継続時間（A14 の不備を含む DICOMO2026 実装の式のまま。→ Phase 4）
    total_congestion_duration = 0.0
    abandonment_flag_count = 0
    for agent in agent_list:
        enc = agent.get_encounted_congestion_time()
        arr = agent.get_arrival_time()
        total_congestion_duration += max(0.0, arr - enc) if enc is not None and arr is not None else 0.0
        if agent.get_vehicle_abandoned_flg():
            abandonment_flag_count += 1
    avg_congestion_duration = total_congestion_duration / len(agent_list) if agent_list else 0.0
    rc = ROUTE_CHANGES.counts()

    return {
        "communication_mode": COMM_MODE,
        "generated_drivers": generated,
        "arrived_drivers": len(arrived_logical),
        "arrived_by_vehicle": by_vehicle,
        "arrived_on_foot": by_foot,
        "unarrived_drivers": generated - len(arrived_logical),
        "vehicles_in_network_at_end": len(still_vehicles),
        "persons_in_network_at_end": len(still_persons),
        "mean_elapsed_time_legacy": float(np.mean(elapsed_time_list)) if elapsed_time_list else None,
        "avg_congestion_duration_legacy": avg_congestion_duration,
        **rc,
        "wrong_way_driving_count": WRONG_WAY_SUCCESS_COUNT,
        "vehicle_abandonment_count": VEHICLE_ABANDONMENT_SUCCESS_COUNT,
        "pedestrian_count": PEDESTRIAN_COUNT,
        "abandonment_flag_count": abandonment_flag_count,
        "rate_vehicle_abandonment_percent": VEHICLE_ABANDONMENT_SUCCESS_COUNT / generated * 100 if generated else None,
        "head_on_pairs": HEAD_ON_PAIRS,
        "decisions": dict(sorted(DECISION_STATS.items())),
        "rejection_reasons": {f"{a}: {r}": n for (a, r), n in sorted(REJECTION_REASONS.items())},
        "wrong_way": dict(sorted(WW_STATS.items())),
        "wrong_way_dismount_count": len(WW_DISMOUNT_ROWS),   # 逆走車線の終端付近での降車（乗り捨てとは別）
        "wrong_way_dismount": dict(sorted(WW_DISMOUNT_STATS.items())),
        "abandonment": dict(sorted(ABANDON_STATS.items())),
        "uturn_insertion": {
            "inserted": len(UTURN_INSERTION_WAITS),
            "never_inserted": len(PENDING_UTURN_INSERTION),
            "mean_wait_s": float(np.mean(UTURN_INSERTION_WAITS)) if UTURN_INSERTION_WAITS else None,
            "max_wait_s": float(max(UTURN_INSERTION_WAITS)) if UTURN_INSERTION_WAITS else None,
            "waits_over_1s": sum(1 for w in UTURN_INSERTION_WAITS if w > 1.0),
            "placement": dict(sorted(UTURN_PLACEMENT.items())),
            "displacement_m_mean": float(np.mean(UTURN_DISPLACEMENTS)) if UTURN_DISPLACEMENTS else None,
            "displacement_m_max": float(max(UTURN_DISPLACEMENTS)) if UTURN_DISPLACEMENTS else None,
        },
        "arrival_target_mismatch": ARRIVAL_TARGET_MISMATCH,
        "congestion_duration": _congestion_duration_summary(),   # A14
        "stopped_vehicles": {
            "threshold_s": float(CFG["simulation"]["stuck_report_threshold"]),
            "drivers_over_threshold": len(STUCK_EVENTS),
            "max_waiting_s": max(MAX_WAITING.values()) if MAX_WAITING else 0.0,
            "events": STUCK_EVENTS[:50],
        },
        "teleports": TELEPORT_COUNT,
        "collisions": dict(COLLISION_STATS),   # SUMO が検出した衝突（車両数の延べ）。既定では衝突した車両は teleport する
        "shelter_arrivals_vehicle": {s.get_shelterID(): len(s.get_arrival_vehID_list()) for s in shelter_list},
        "shelter_arrivals_foot": {s.get_shelterID(): len(s.get_arrival_pedestrian_list()) for s in shelter_list},
        "shelter_congestion_rate_end": {s.get_shelterID(): s.get_congestion_rate() for s in shelter_list},
        "information_acquired": dict(sorted(INFO_ACQUIRED.items())),
        "communication": dict(sorted(COMM_STATS.items())),
        "observed_vehicle_types": [
            {"type_id": t, "max_speed": ms, "length": ln, "vehicles": n}
            for (t, ms, ln), n in sorted(OBSERVED_VEHICLE_TYPES.items())
        ],
        "active_drivers": sum(1 for a in initial_agents if getattr(a, "zsn_driver_type", "") == "active"),
        "comm_enabled_initial": COMM_ENABLED_INITIAL,
        "exception_counts": diag.exception_counts(),
    }


COMM_ENABLED_INITIAL = 0


def write_arrivals(path: Path) -> None:
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow(["sumo_id", "driver_id", "mode", "arrival_time"])
        for sumo_id, t in sorted(arrival_time_by_vehID_dict.items(), key=lambda kv: (kv[1], kv[0])):
            writer.writerow([sumo_id, _logical_driver_id(sumo_id), "foot" if sumo_id.startswith("ped_") else "vehicle", t])


def write_agents(path: Path, initial_agents, type_draws, equipment_draws) -> None:
    """初期の抽選値（θ・w・U・D、型、通信可否）。Phase 4 で車両ごとの出力に統合する。"""
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow(["sumo_id", "driver_type", "u_type", "u_equipment", "theta_rc", "theta_va", "theta_ww",
                         "w_tsu", "w_jam", "w_full", "U", "D"])
        for agent in initial_agents:
            vid = agent.get_vehID()
            writer.writerow([
                vid, agent.zsn_driver_type, type_draws[vid], equipment_draws[vid],
                agent.get_route_change_threshold(), agent.get_vehicle_abandoned_threshold(),
                agent.get_wrong_way_driving_threshold(),
                agent.get_normalcy_value_about_tsunami_precursor_info(),
                agent.get_normalcy_value_about_route_congestion_info(),
                agent.get_normalcy_value_about_shelter_full_info(),
                agent.get_majority_value_increase(), agent.get_majority_value_decrease(),
            ])


def write_route_changes(path: Path) -> None:
    rows = ROUTE_CHANGES.event_rows()
    fields = ["event_id", "logical_vehicle_id", "sumo_vehicle_id_before", "sumo_vehicle_id_after",
              "decision_time", "execution_time", "reason", "change_type", "from_edge_id",
              "target_shelter_id", "success", "failure_reason", "time_gain", "route_before", "route_after",
              "target_before", "selection"]
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=fields)
        writer.writeheader()
        for row in rows:
            writer.writerow({k: row[k] for k in fields})


def write_abandonment(path: Path) -> None:
    """B20: 乗り捨ての時刻・位置・残りの徒歩距離（DICOMO2026 実装は記録していなかった）。"""
    fields = ["driver_id", "sumo_vehicle_id", "pedestrian_id", "abandoned_time", "edge", "lane_position",
              "walking_distance", "vehicle_removed_at"]
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=fields)
        writer.writeheader()
        writer.writerows(ABANDONMENT_ROWS)


def write_ww_dismount(path: Path) -> None:
    """逆走車線の終端付近での降車: 時刻・終端で停まったか列の後ろか・位置・残りの徒歩距離。"""
    fields = ["driver_id", "sumo_vehicle_id", "pedestrian_id", "dismount_time", "how", "edge", "lane_position",
              "walking_distance", "vehicle_removed"]
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=fields)
        writer.writeheader()
        writer.writerows(WW_DISMOUNT_ROWS)


def _congestion_duration_summary() -> dict:
    """A14: 渋滞に巻き込まれ、到着した運転者だけの平均（巻き込まれていない運転者は除く）。"""
    final_agent = {_logical_driver_id(a.get_vehID()): a for a in agent_list}
    arrivals = {}
    for sumo_id, t in arrival_time_by_vehID_dict.items():
        arrivals[_logical_driver_id(sumo_id)] = t
    first = {d: FIRST_TIMES[d]["congestion"] for d in final_agent if "congestion" in FIRST_TIMES.get(d, {})}
    durations = [arrivals[d] - t for d, t in first.items() if d in arrivals]
    encountered = len(first)
    return {"encountered_drivers": encountered, "encountered_and_arrived": len(durations),
            "mean_s": float(np.mean(durations)) if durations else None}


def write_rows(path: Path, rows: list) -> None:
    fields = list(rows[0].keys()) if rows else []
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def write_vehicles(path: Path, initial_agents, equipment_draws) -> None:
    """A13・A14: 運転者ごとの出発予定・実際の出発・到着・手段・所要時間・渋滞継続時間と、行動・情報の取得時刻。

    所要時間 = 到着 − 実際の出発（network に入った時刻）。U ターンしても最初の出発から数える。
    渋滞継続時間 = 到着 − 最初に渋滞に巻き込まれた時刻（巻き込まれていない運転者は空欄 = 平均から除く）。
    """
    final_agent = {_logical_driver_id(a.get_vehID()): a for a in agent_list}
    arrival = {}
    for sumo_id, t in arrival_time_by_vehID_dict.items():
        arrival[_logical_driver_id(sumo_id)] = (t, "foot" if sumo_id.startswith("ped_") else "vehicle")
    motivated = {e.logical_vehicle_id for e in ROUTE_CHANGES.events if e.success and e.reason == "motivation"}
    forced = Counter(e.logical_vehicle_id for e in ROUTE_CHANGES.events if e.success and e.reason == "shelter_full")
    abandoned = {r["driver_id"]: r["abandoned_time"] for r in ABANDONMENT_ROWS}
    dismounted = {r["driver_id"]: r for r in WW_DISMOUNT_ROWS}
    rows = []
    for initial in initial_agents:
        init_id = initial.get_vehID()
        driver = _logical_driver_id(init_id)
        agent = final_agent.get(driver, initial)
        actual_depart = agent.get_created_time() if agent.get_created_time_flg() else None
        arr_time, mode = arrival.get(driver, (None, "none"))
        first = FIRST_TIMES.get(driver, {})       # 最初の時刻（行動後のリセットで書き換わらない）
        first_congestion = first.get("congestion")
        rows.append({
            "driver_id": driver, "initial_sumo_id": init_id, "driver_type": getattr(initial, "zsn_driver_type", ""),
            "comm_enabled": equipment_draws[init_id] < (0.0 if COMM_MODE == "none" else CFG["condition"]["v2v_capable_rate"]),
            "scheduled_depart": SCHEDULED_DEPART.get(init_id), "actual_depart": actual_depart,
            "arrival_time": arr_time, "arrival_mode": mode, "arrival_shelter": ARRIVAL_SHELTER.get(driver, ""),
            "travel_time": (arr_time - actual_depart) if arr_time is not None and actual_depart is not None else None,
            "first_congestion_time": first_congestion,
            "congestion_duration": (arr_time - first_congestion) if arr_time is not None and first_congestion is not None else None,
            "route_change_motivation": init_id in motivated,     # 経路変更の記録は初期車両 ID で持つ
            "forced_uturns": forced.get(init_id, 0),
            "wrong_way": driver in WW_CONFIRMED,
            "abandoned_time": abandoned.get(driver),
            "ww_dismount_time": dismounted.get(driver, {}).get("dismount_time"),
            "ww_dismount_edge": dismounted.get(driver, {}).get("edge"),
            "ww_dismount_walk_m": dismounted.get(driver, {}).get("walking_distance"),
            "tsunami_info_time": first.get("tsunami"),
            "congestion_info_time": first.get("congestion_info"),
            "shelter_full_info_time": first.get("shelter_full"),
            "max_waiting_s": MAX_WAITING.get(driver, 0.0),
        })
    write_rows(path, rows)


# =========================
# v5 の出力（SPEC_v5_penetration.md 4 節の最後、6・6.1・6.2・6.6・6.7 節）
# =========================

def driver_rows(initial_agents, equipment_draws) -> list[dict]:
    """運転者ごとの v5 の項目（drivers.csv）。vehicles.csv の列は今までのまま変えない。

    group: A_direct = 最初の目的地 A のまま / A_to_B = A から B へ変えた（決意・強制）/ A_return = 変えた後に A へ戻った /
           B_initial = 最初から B へ向かった。所要時間の主な指標は出発予定から（道路に入れず待つ時間を含む）。
    """
    final_agent = {_logical_driver_id(a.get_vehID()): a for a in agent_list}
    arrival = {_logical_driver_id(k): (t, "foot" if k.startswith("ped_") else "vehicle")
               for k, t in arrival_time_by_vehID_dict.items()}
    events: dict = {}
    for e in ROUTE_CHANGES.events:
        events.setdefault(e.logical_vehicle_id, []).append(e)
    abandoned = {r["driver_id"] for r in ABANDONMENT_ROWS}
    gave_up = {r["driver_id"]: r for r in FORCED_DISMOUNT_ROWS}
    first_shelter, rows = next(iter(CFG["shelters"])), []
    for initial in initial_agents:
        init_id = initial.get_vehID()
        driver = _logical_driver_id(init_id)
        agent = final_agent.get(driver, initial)
        mine = events.get(init_id, [])
        done = [e for e in mine if e.success and e.reason == "motivation"]
        moved = [e for e in mine if e.success and e.target_before != e.target_shelter_id]
        start_shelter = "_".join(init_id.split("_")[1:3])
        if start_shelter != first_shelter:
            group = "B_initial"
        elif not moved:
            group = "A_direct"
        else:
            group = "A_return" if moved[-1].target_shelter_id == first_shelter else "A_to_B"
        depart = agent.get_created_time() if agent.get_created_time_flg() else None
        arrived, mode = arrival.get(driver, (None, "none"))
        scheduled = SCHEDULED_DEPART[init_id]
        rows.append({
            "driver_id": driver, "group": group, "initial_shelter": start_shelter,
            "comm_enabled": equipment_draws[init_id] < (0.0 if COMM_MODE == "none" else CFG["condition"]["v2v_capable_rate"]),
            "car_dependent": driver in CAR_DEPENDENT,
            "insertion_wait": None if depart is None else depart - scheduled,
            "travel_time_from_schedule": None if arrived is None else arrived - scheduled,
            "travel_time": None if arrived is None or depart is None else arrived - depart,
            "arrival_mode": mode, "arrival_shelter": ARRIVAL_SHELTER.get(driver, ""),
            "congestion_encounters": len(ENCOUNTERS.get(driver, [])),
            "congestion_reentries": len(REENTRIES.get(driver, [])),
            "outside_congestion_s": sum(REENTRIES.get(driver, [])),
            "route_changes_motivated": len(done),
            "route_changes_table": sum(e.selection == "table" for e in done),
            "route_changes_nearest": sum(e.selection == "nearest" for e in done),
            "route_changes_rejected": sum(not e.success and e.reason == "motivation" for e in mine),
            "forced_uturns": sum(e.success and e.reason == "shelter_full" for e in mine),
            "wrong_way_count": WW_COUNT[driver],
            "abandoned": driver in abandoned,
            "left_car_at_full_shelter": gave_up.get(driver, {}).get("how", ""),
            "left_car_walk_m": gave_up.get(driver, {}).get("walking_distance"),
            "uturn_wait_s": UTURN_WAIT_TIME.get(driver, 0.0),
            "actions": len(done) + WW_COUNT[driver] + (driver in abandoned),
        })
    return rows


def _group_stats(rows: list[dict]) -> dict:
    def mean(key):
        values = [r[key] for r in rows if r[key] is not None]
        return float(np.mean(values)) if values else None
    return {"drivers": len(rows), "unarrived": sum(r["arrival_mode"] == "none" for r in rows),
            "travel_time_from_schedule_mean_s": mean("travel_time_from_schedule"), "travel_time_mean_s": mean("travel_time"),
            "actions_per_driver": mean("actions"), "route_changes_motivated": sum(r["route_changes_motivated"] for r in rows),
            "wrong_way": sum(r["wrong_way_count"] for r in rows), "abandoned": sum(r["abandoned"] for r in rows),
            "arrived_at": dict(sorted(Counter(r["arrival_shelter"] for r in rows if r["arrival_shelter"]).items()))}


def _count_and_drivers(pairs) -> dict:
    """(区分, 運転者) の並び → 区分ごとの回数と人数。"""
    out: dict = {}
    for key, driver in pairs:
        out.setdefault(key, []).append(driver)
    return {k: {"count": len(v), "drivers": len(set(v))} for k, v in sorted(out.items())}


def build_v5_summary(initial_agents, equipment_draws) -> dict:
    rows = driver_rows(initial_agents, equipment_draws)
    motivated = [e for e in ROUTE_CHANGES.events if e.reason == "motivation"]
    done = [e for e in motivated if e.success]
    rejected = [e for e in motivated if not e.success]
    enabled = {r["driver_id"]: r["comm_enabled"] for r in rows}
    times: dict = {}
    for e in done:
        times.setdefault(e.logical_vehicle_id, []).append(e.execution_time)
    intervals = [b - a for t in times.values() for a, b in zip(t, t[1:])]
    counts = Counter(min(r["route_changes_motivated"], 3) for r in rows)
    waits = [r["insertion_wait"] for r in rows if r["insertion_wait"] is not None]
    section_cfg = CFG["section_congestion"]
    def system(e):
        return "with_system" if enabled[_logical_driver_id(e.logical_vehicle_id)] else "without_system"
    return {
        "by_group": {g: _group_stats([r for r in rows if r["group"] == g]) for g in ("A_direct", "A_to_B", "A_return", "B_initial")},
        "by_system": {n: _group_stats([r for r in rows if r["comm_enabled"] is v]) for n, v in (("with_system", True), ("without_system", False))},
        "by_car_dependent": {n: _group_stats([r for r in rows if r["car_dependent"] is v]) for n, v in (("yes", True), ("no", False))},
        "all": _group_stats(rows),
        "insertion_wait": {"mean_s": float(np.mean(waits)) if waits else None, "max_s": max(waits, default=None),
                           "over_60s": sum(w > 60.0 for w in waits), "never_departed": len(rows) - len(waits)},
        "congestion_reentry": {
            "encountered_drivers": sum(r["congestion_encounters"] > 0 for r in rows),
            "drivers": len(REENTRIES), "count": sum(map(len, REENTRIES.values())),
            "outside_mean_s": float(np.mean([sum(x) for x in REENTRIES.values()])) if REENTRIES else None,
            "outside_max_s": max((sum(x) for x in REENTRIES.values()), default=None)},
        "route_changes_per_driver": {("3+" if k == 3 else str(k)): counts[k] for k in range(4)},
        "route_change_interval_s": {"n": len(intervals), "min": min(intervals, default=None),
                                    "mean": float(np.mean(intervals)) if intervals else None},
        "route_changes_by_system": dict(Counter(system(e) for e in done)),
        "route_changes_by_selection": dict(Counter(e.selection for e in done)),
        "route_changes_by_direction": dict(Counter(f"{e.target_before}->{e.target_shelter_id}" for e in done)),
        "rc_rejected_total": _count_and_drivers(("all", e.logical_vehicle_id) for e in rejected).get("all", {"count": 0, "drivers": 0}),
        "rc_rejected_by_edge": _count_and_drivers((e.from_edge_id, e.logical_vehicle_id) for e in rejected),
        "rc_rejected_by_reason": _count_and_drivers((e.failure_reason, e.logical_vehicle_id) for e in rejected),
        "uturn_blocked": _count_and_drivers((f"{r['reason']}/{r['blocked_by']}", r["driver_id"]) for r in UTURN_BLOCK_ROWS),
        "uturn_wait": {"drivers": len(UTURN_WAIT_TIME), "total_s": sum(UTURN_WAIT_TIME.values()),
                       "max_s": max(UTURN_WAIT_TIME.values(), default=0.0), "still_waiting": len(UTURN_WAITING)},
        "left_car_at_full_shelter": {how: {
            "drivers": sum(r["how"] == how for r in FORCED_DISMOUNT_ROWS),
            "walk_mean_m": float(np.mean(w)) if (w := [r["walking_distance"] for r in FORCED_DISMOUNT_ROWS if r["how"] == how]) else None}
            for how in ("uturn_blocked", "at_entrance", "pass_blocked")},
        "shoulder": {
            "cars": len(SHOULDER_CARS),
            "cars_by_edge": dict(sorted(Counter(c.edge for c in SHOULDER_CARS).items())),
            "passes": len(SHOULDER_PASSED), "passing_vehicles": len({v for v, _ in SHOULDER_PASSED}),
            "blocked": _count_and_drivers((r["blocked_by"], r["driver_id"]) for r in PASS_BLOCK_ROWS),
            "wait": {"drivers": len(PASS_WAIT_TIME), "total_s": sum(PASS_WAIT_TIME.values()),
                     "max_s": max(PASS_WAIT_TIME.values(), default=0.0), "still_waiting": len(PASS_WAITING)}},
        "wrong_way_start_blocked_by_oncoming": {"count": len(WW_START_BLOCKED), "drivers": len({d for d, _, _ in WW_START_BLOCKED})},
        "head_on_encounters": HEAD_ON_PAIRS,
        "car_dependent_drivers": len(CAR_DEPENDENT),
        "section_congestion": _sections.congestion_periods(
            SECTION_ROWS, **{k: section_cfg[k] for k in ("speed_threshold", "min_vehicles", "min_duration_s")}),
    }


def write_v5_outputs(run_dir: Path, initial_agents, equipment_draws) -> None:
    write_rows(run_dir / "drivers.csv", driver_rows(initial_agents, equipment_draws))
    write_rows(run_dir / "section_timeseries.csv", SECTION_ROWS)
    write_rows(run_dir / "uturn_blocked.csv", UTURN_BLOCK_ROWS)
    write_rows(run_dir / "left_car_at_full_shelter.csv", FORCED_DISMOUNT_ROWS)
    write_rows(run_dir / "shoulder_cars.csv", [{
        "sumo_vehicle_id": c.vehicle_id, "driver_id": _logical_driver_id(c.vehicle_id), "edge": c.edge,
        "lane": c.lane, "lane_position": c.position, "since": c.since} for c in SHOULDER_CARS])
    write_rows(run_dir / "pass_blocked.csv", PASS_BLOCK_ROWS)
    write_rows(run_dir / "wrong_way.csv", WW_ROWS)
