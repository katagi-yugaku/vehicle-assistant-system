# =========================
# Standard library
# =========================
import os
import random
import sys
from collections import Counter, defaultdict
import json
from pathlib import Path
import optparse
import argparse
import datetime
import math
from dataclasses import dataclass
from enum import Enum
from typing import Literal
import secrets

# =========================
# 改訂(JIP 26-S015f): フラグの読み込み(フラグ未指定なら元の動作)
# 4 経路構成は legacy の通信だけを扱う。
# =========================
from evacsim.sim import revision_options as _rev

# 改訂(12/10):round 単位の通信(v2v_dtn / v2v_only)を 1-1-2 から移植した(元は legacy だけ)
_REV = _rev.bootstrap(sys.argv, layout="1-1-4")

# =========================
# Third-party libraries
# =========================
from evacsim.sim.sumo_env import ensure_sumo_tools_on_path

ensure_sumo_tools_on_path()

from sumolib import checkBinary  # noqa: E402
import traci  # noqa: E402
import numpy as np
from numpy import double

# =========================
# Local / intra-package
# =========================
from evacsim.agents.Agent import Agent
from evacsim.agents.Shelter import Shelter
from evacsim.agents.VehicleInfo import VehicleInfo

from evacsim.sim.traci_cache import (
    create_step_cache,
    get_vehicle_road_id_cached,
    get_vehicle_position_cached,
)

from evacsim.utils.lookup import (
    find_shelter_by_edgeID_connect_target_shelter,
    find_shelterID_by_edgeID_by_shelterID,
    find_agent_by_vehID
)

from evacsim.sim.arrival import (
    handle_arrival,
    handle_arrival_for_pedestrian,
    extract_vehicle_id,
)

from evacsim.maps.edge_utils import (
    is_pre_edgeID_near_shelter,
    get_vehicle_start_edges,
    get_vehicle_end_edges,
    get_opposite_edgeID_by_edgeID,
)

from evacsim.sim.congestion import (
    get_local_density,
    is_vehID_in_congested_edge,
)

from evacsim.sim.traffic_state import (
    apply_gap_density_speed_control,
)

from evacsim.sim.abandonment import (
    count_near_abandoned_vehicle_in_right_lane,
    vehicle_abandant_behavior_with_vehicle_remove,
    vehicle_abandant_behavior
)

from evacsim.core.decision import (
    is_again_driver_vehicle_abandant,
)

from evacsim.sim.neighbors import (
    get_around_vehIDs,
)

from evacsim.sim.communication import (
    v2v_communication,
    v2shelter_communication,
    v2v_communication_about_tsunami_info,
    merge_route_info_within_shelters,
)

from evacsim.metrics.evacuation_time import (
    create_arrival_time_list,
    calculate_avg_evac_time_by_route,
    merge_arrival_vehs_of_shelter,
)

from evacsim.sim.routing import (
    RouteManeuverDecision,
    evaluate_route_maneuver_decision,
    find_alternative_shelter_choice,
    update_own_speed_tracker,
    update_target_after_forward_change,
)

from evacsim.core.motivation import (
    re_calculate_motivation_value,
    calculate_motivation_for_evacuation_action,
    generate_motivation_curve,
    generate_info_activation_dict,
    set_motivation_curve_dicts_to_agents
)

from evacsim.metrics.evacuation_time import (
    calculate_avg_evac_time_by_route,
)

from evacsim.maps.map_loader import (
    init_shelter,
    init_custome_edge,
)

from evacsim.maps.route_map import (
    get_vehicle_end_list_by_start_edge_dict,
)

from evacsim.io.json_io import (
    import_connected_edges_from_json,
    import_start_end_edgeIDs_from_json,
)

from evacsim.utils.random_utils import (
    choose_edge_by_probability,
    choose_route_edges_by_probability
)

from evacsim.sim.vehicle_generation import (
    generate_simple_init_vehID,
    generate_new_veh_based_on_route_time,
    generate_init_vehID_with_route_edges,
)

from evacsim.sim.initialization import (
    init_vehicleInfo_list_base,
    init_agent_list,
    init_driver_behavior,
)

from evacsim.io.route_file import (
    convert_routefile_to_routes_by_id,
)

from evacsim.sim.neighbors import (
    count_rc_around_vehicles,
)

# =========================
# Runtime config / seeds
# =========================
DEFAULT_RANDOM_SEED = 0
random.seed(DEFAULT_RANDOM_SEED)
np.random.seed(DEFAULT_RANDOM_SEED)

# runner_base.py のファイル位置から data ディレクトリを解決
HERE = Path(__file__).resolve()
MAP_ONE_DIR = HERE.parent.parent          # .../scenarios/its102/map_one
DATA_DIR = MAP_ONE_DIR / "data"
SUMO_CFG = DATA_DIR / "ishinomaki_one_four_one.sumocfg"
# 改訂(tls_layout、§11):原稿どおり X・Y・Z だけに信号を置いた net を使う
if _REV.tls_layout == "paper_xyz":
    SUMO_CFG = DATA_DIR / "ishinomaki_one_four_one_paper_tls.sumocfg"
PAPER_TLS_IDS = ("918333600", "2223514512", "2163628490")  # X, Y, Z
# 改訂 v3(12/14):X の現示を「現示 1 = E20 だけ、現示 2 = -E43 と -E22」にした版(秒数は同じ)
if _REV.tls_x_phase == "returns_together":
    SUMO_CFG = DATA_DIR / (SUMO_CFG.stem + "_ret.sumocfg")

# =========================
# 1) シミュレーション基本設定・時間評価
# =========================
END_SIMULATION_TIME = 3000
if _REV.end_simulation_time is not None:
    END_SIMULATION_TIME = _REV.end_simulation_time
THRESHOLD_SPEED = 2.00 # 7.2km/h

# =========================
# 改訂(JIP 26-S015f): フラグに応じた設定
# =========================
import evacsim.sim.arrival as _arrival_module  # noqa: E402
import evacsim.sim.routing as _routing_module  # noqa: E402

# B1: E0 を E1 と同じ「分岐前の区間」として扱う(元は {"E1"})。
PRE_X_DECISION_EDGES = {"E0", "E1"} if _REV.fix_origin_edge else {"E1"}
PRE_X_SKIP_EDGES = (
    ["E0", "E1", "E20"] if _REV.fix_origin_edge else ["E1", "E20"]
)
_routing_module.UTURN_REQUIRE_OPPOSITE_EDGE = _REV.fix_origin_edge
# 改訂:分岐後の代替経路を原稿の式 (1) どおりに計算する(元は全区間を自由流)。
_routing_module.ALTERNATIVE_FROM_TABLE = _REV.fix_alternative_from_table
# 改訂 v3g(12/18):分岐後の候補を表に値がある経路に限る(既定 False = 元の動作)
_routing_module.REQUIRE_TABLE_FOR_CANDIDATES = _REV.require_table_for_candidates
# 改訂 v3h(12/18):信号の待ちを T_cur から分ける(既定 off = 元の動作)
_routing_module.TCUR_SIGNAL_WAIT = _REV.tcur_signal_wait
_routing_module.SIGNAL_WAIT_S = _rev.signal_wait_s(_REV) if _REV.tcur_signal_wait == "separate" else 0.0
# 改訂: 判断の見積もりに使う自由流速度(元は 11.0)
_routing_module.FREE_FLOW_SPEED = _REV.free_flow_speed
# 改訂: 経路別平均の時間窓(未指定なら累積平均)
import evacsim.metrics.evacuation_time as _evac_time_module  # noqa: E402
_evac_time_module.AVG_WINDOW_S = _REV.avg_window_s
_evac_time_module.AVG_WINDOW_MIN_SAMPLES = _REV.avg_window_min_samples
# 改訂: 経路変更の閾値 θ を切断正規分布にする(未指定なら元の正規分布)
import evacsim.sim.initialization as _init_module  # noqa: E402
_init_module.THETA_TRUNCATE_MIN = _REV.theta_truncate_min
# 改訂(§1〜§9):T_cur の速度、同調の案 B
import evacsim.sim.routing as _routing_module_rev  # noqa: E402
_routing_module_rev.TCUR_SPEED_MODE = _REV.tcur_speed_mode
_routing_module_rev.TCUR_SPEED_WINDOW_S = _REV.tcur_speed_window_s
_routing_module_rev.TCUR_SPEED_MIN_HISTORY_S = _REV.tcur_speed_min_history_s
_routing_module_rev.TCUR_SPEED_SINCE_X = _REV.tcur_speed_since_x
_routing_module_rev.TCUR_SPEED_SINCE_SIGNAL = _REV.tcur_speed_since_signal
_routing_module_rev.TCUR_PRE_X_EDGES = frozenset(PRE_X_SKIP_EDGES)
_routing_module_rev.MIN_ROUTE_EVALUATION_SPEED = _REV.tcur_min_speed
_routing_module_rev.MAJORITY_REQUIRE_POSITIVE_GAIN = _REV.majority_require_positive_gain

# =========================
# 改訂 v3(2026-12-14):経路変更の規則(B)と経路情報の有効期限(C)。既定(once・TTL なし)では何もしない
# =========================
X_JUNCTION_ID = "918333600"
_routing_module_rev.ROUTE_INFO_TTL_S = _REV.route_info_ttl_s
if _REV.route_info_ttl_s is not None:
    import evacsim.agents.VehicleInfo_round as _vi_round_module  # noqa: E402
    _vi_round_module.ROUTE_INFO_TTL_S = _REV.route_info_ttl_s
_TTL_DECISION_STATS = {"expired": 0, "expired_vehicles": set(), "used_max_age": None}

_PJ = None                  # route_change_policy = "per_junction" のときの状態
_PJ_DECISION_EDGE: dict = {}  # 論理車両 → このステップで判断している edge
_PJ_EVENTS: dict = {}         # 成功イベント ID → 判断地点など(raw.json の v3.route_change_points)
if _REV.per_junction:
    _PJ = _rev.PerJunctionRouteChangePolicy(
        pre_x_edges=set(PRE_X_SKIP_EDGES) | set(PRE_X_DECISION_EDGES) | {"E20"},
        x_junction_id=X_JUNCTION_ID,
        to_junction=lambda edge_id: traci.edge.getToJunction(edge_id),
        from_junction=lambda edge_id: traci.edge.getFromJunction(edge_id),
        outgoing_edges=lambda junction_id: traci.junction.getOutgoingEdges(junction_id),
    )

    def _pj_candidate_filter(vehicle_id, candidate) -> bool:
        # 1-1-2 の正常性は logical_vehicle_id を渡さない(SUMO の ID が来る)ので論理車両 ID に直す
        logical_id = logical_vehicle_id_by_sumo_vehicle_id.get(vehicle_id, vehicle_id)
        u_turn_route = ()
        if candidate.maneuver_type != "forward_reroute":
            u_turn_route = tuple((candidate.best_debug_info or {}).get("u_turn_route") or ())
            if not u_turn_route:
                try:
                    u_turn_route = tuple(traci.simulation.findRoute(
                        candidate.from_edge_id, candidate.edge_id).edges)
                except Exception:
                    u_turn_route = ()
        return _PJ.candidate_allowed(
            logical_id, maneuver_type=candidate.maneuver_type,
            route_edges_for_sumo=candidate.route_edges_for_sumo, u_turn_route=u_turn_route)

    _routing_module_rev.CANDIDATE_FILTER = _pj_candidate_filter


def _pj_note_event(event_id, logical_vehicle_id, point, reason, change_type, route_after) -> None:
    """成功した変更の判断地点と、走った edge に戻っていないかを残す(per_junction のときだけ)。"""
    decision_edge = _PJ_DECISION_EDGE.get(logical_vehicle_id, "")
    traveled = _PJ.traveled_order.get(logical_vehicle_id, [])
    route_after = tuple(route_after or ())
    if change_type == "uturn":
        ahead = route_after
    else:
        edge = decision_edge if not decision_edge.startswith(":") else (traveled[-1] if traveled else "")
        idx = (len(route_after) - 1 - route_after[::-1].index(edge)) if edge in route_after else -1
        ahead = route_after[idx + 1:] if idx >= 0 else route_after
    revisit = sorted(set(e for e in ahead if e in set(traveled)))
    _PJ_EVENTS[event_id] = {
        "veh": logical_vehicle_id, "point": point, "edge": decision_edge, "reason": reason,
        "type": change_type, "revisit": revisit, "traveled_n": len(traveled),
    }


def _route_info_fresh(veh_info, current_time, logical_vehicle_id, current_edge_id) -> bool:
    """v3(C):持っている最新の表が有効か。期限切れなら「情報なし」として扱う(判断も同調の抽選もしない)。"""
    held = veh_info.get_avg_evac_time_by_route_by_recive_time() or {}
    if not held:
        return False
    latest = max(held)
    age = float(current_time) - float(latest)
    if _rev.route_info_is_valid(latest, current_time, _REV.route_info_ttl_s):
        prev = _TTL_DECISION_STATS["used_max_age"]
        _TTL_DECISION_STATS["used_max_age"] = age if prev is None else max(prev, age)
        return True
    _TTL_DECISION_STATS["expired"] += 1
    _TTL_DECISION_STATS["expired_vehicles"].add(logical_vehicle_id)
    if _REV.log_decisions:
        _log_decision({"kind": "ttl_expired", "veh": logical_vehicle_id, "edge": current_edge_id,
                       "info_time": float(latest), "age": age, "ttl": _REV.route_info_ttl_s})
    return False


def _ttl_log_extra(veh_info) -> dict:
    """判断ログに表の時刻を足す(TTL のときだけ。既定では何も足さない)。"""
    if _REV.route_info_ttl_s is None:
        return {}
    held = veh_info.get_avg_evac_time_by_route_by_recive_time() or {}
    return {"info_time": float(max(held))} if held else {}


def _v3_raw_extra() -> dict:
    """raw.json に足す v3 の記録(既定では空 = raw.json は 4e811cf と同じ)。"""
    out = {}
    if _PJ is not None:
        counts = {}
        for e in route_change_events:
            if e.success:
                counts[e.logical_vehicle_id] = counts.get(e.logical_vehicle_id, 0) + 1
        out["route_change_policy"] = {
            "policy": _REV.route_change_policy,
            "route_change_points": _PJ_EVENTS,
            "changes_per_vehicle": counts,
            **_PJ.summary(),
        }
    if _REV.route_info_ttl_s is not None:
        import evacsim.agents.VehicleInfo_round as _vi
        out["route_info_ttl"] = {
            "ttl_s": _REV.route_info_ttl_s,
            "decision_expired": _TTL_DECISION_STATS["expired"],
            "decision_expired_vehicles": len(_TTL_DECISION_STATS["expired_vehicles"]),
            "decision_used_max_age": _TTL_DECISION_STATS["used_max_age"],
            "dtn_not_sent": _vi.TTL_STATS["dtn_not_sent"],
            "dtn_sent": _vi.TTL_STATS["dtn_sent"],
            "dtn_sent_max_age": _vi.TTL_STATS["dtn_sent_max_age"],
        }
        print("[TTL]", " ".join(f"{k}={v}" for k, v in out["route_info_ttl"].items()))
    return out
# §10:4 経路は最初から best_maneuver 相当(majority_follow_mode の値は使わず、[RUN_CONFIG] に出すだけ)。
# 改訂(log_decisions):判断の記録(結果は変えない)
_DECISIONS: list = []


def _log_decision(rec: dict) -> None:
    rec.setdefault("t", float(traci.simulation.getTime()))
    _DECISIONS.append(rec)


def _write_decisions() -> None:
    if not _REV.log_decisions or not _REV.raw_output:
        return
    import gzip
    path = Path(_REV.raw_output).resolve().parent / "decisions.jsonl.gz"
    path.parent.mkdir(parents=True, exist_ok=True)
    with gzip.open(path, "wt", encoding="utf-8") as f:
        for rec in _DECISIONS:
            f.write(json.dumps(rec, ensure_ascii=False, default=str, separators=(",", ":")) + "\n")
    print(f"[DECISION_LOG] path={path} n={len(_DECISIONS)}")


if _REV.log_decisions:
    _routing_module_rev.DECISION_LOGGER = _log_decision


def _forward_target_update(agent, veh_info, route_after, shelter_id) -> None:
    """改訂(B4、§12):fix_forward_target_update のときだけ目的の入口を更新する。"""
    if not _REV.fix_forward_target_update:
        return
    update_target_after_forward_change(agent, veh_info, route_after, shelter_id)
if _REV.fix_alternative_from_table and _REV.travel_time_offset != 0:
    print("[RUN_CONFIG_NOTE] fix_alternative_from_table uses table values directly; "
          f"travel_time_offset={_REV.travel_time_offset} is subtracted from them "
          "(set travel_time_offset = 0)")
# B6: 旅行時間から差し引く値(元は 100 s)。
_arrival_module.TRAVEL_TIME_OFFSET = _REV.travel_time_offset
# B5: 到着時の記録。
if _REV.save_raw:
    _arrival_module.ARRIVAL_RECORDER = _rev.RAW
STOPPING_TIME_IN_SHELTER = 10000000
ROUTE_CHANGE_PARKING_DURATION = 100000
SLOW_DURATION = 15.0
SLOW_SPEED = 3.0

# 避難所IDと、その駐車場へ接続する目的地edgeの対応。
# 経路変更時は、選択された目的地edgeからこの辞書を逆引きし、
# setParkingAreaStop()へ渡すparkingArea IDを決定する。
EDGE_ID_BY_SHELTER_ID: dict[str, str] = {
    "ShelterA_1": "E16",
    "ShelterA_2": "E13",
}
edgeID_by_shelterID: dict[str, str] = dict(EDGE_ID_BY_SHELTER_ID)

# =========================
# Route-change decision model
# =========================
P_FOLLOW = 0.2
SHELTER_FULL_INFO_THRESHOLD = 0.98
ROUTE_CHANGE_COLOR = (60, 180, 120)
DEBUG_ROUTE_MANEUVER = os.getenv("EVACSIM_DEBUG_ROUTE_MANEUVER", "0") == "1"

# =========================
# 2) 車両生成・発進関連
# =========================
VEHICLE_NUM = 0
DEPART_TIME: double = 0.0
ROUTE_NUM = 0


# =========================
# 8) 心理モデル：初期タイプ別しきい（早期/遅延）
# =========================
EARLY_AGENT_THRESHOLD_LIST = [60, 90, 100, 130] # 早期決断者の閾値
LATE_AGENT_THRESHOLD_LIST = [180, 220, 300, 350] # 遅延決断者の閾値

# =========================
# 10) 実行時カウンタ（毎試行でリセットされる動的値）
# =========================
ROUTE_CHANGED_VEHICLE_COUNT = 0
ROUTE_CHANGE_EVENT_COUNT = 0
NORMALCY_BIAS_ROUTE_CHANGE_COUNT = 0
MAJORITY_BIAS_ROUTE_CHANGE_COUNT = 0
LANE_CHANGED_VEHICLE_COUNT = 0
WRONG_WAY_SUCCESS_COUNT = 0
OBTAIN_INFO_LANE_CHANGE_COUNT = 0
ELAPSED_TIME_LANE_CHANGE_COUNT = 0
POSITIVE_MAJORITY_BIAS_COUNT = 0
PEDESTRIAN_COUNT = 0
NEW_VEHICLE_COUNT = 0
ROUTE_CHANGE_COUNT_AFTER_SHELTER_CAPACITY_FULL = 0
VEHICLE_ABANDONMENT_SUCCESS_COUNT = 0


# リストの初期化
custome_edge_list: list = []
shelter_list: list[Shelter] = []
vehInfo_list = []
vehID_list = []
arrival_time_by_vehID_dict = {}
arrival_time_list = []
elapsed_time_list = []
vehicle_abandant_time_by_pedestrianID_dict = {}
walking_distance_by_pedestrianID_dict = {}
pedstrianID_list = []
agent_by_vehID_dict = {}
vehInfo_by_vehID_dict = {}
route_edges_by_routeID_dict = {}
route_change_time_by_vehID_dict = {}


# =========================
# Route-change state / event accounting
# =========================
RouteChangeReason = Literal["normalcy", "majority", "shelter_full"]
RouteChangeType = Literal["route_change", "uturn"]


class RouteChangeState(str, Enum):
    NOT_EVALUATED = "not_evaluated"
    EVALUATED_NO_CHANGE = "evaluated_no_change"
    DECIDED = "decided"
    EXECUTING = "executing"
    COMPLETED = "completed"
    FAILED = "failed"


@dataclass(frozen=True)
class RouteChangeEvent:
    event_id: str
    logical_vehicle_id: str
    sumo_vehicle_id_before: str
    sumo_vehicle_id_after: str | None
    decision_time: float
    execution_time: float | None
    reason: RouteChangeReason
    change_type: RouteChangeType
    from_edge_id: str
    target_shelter_id: str
    route_before: tuple[str, ...]
    route_after: tuple[str, ...]
    success: bool
    failure_reason: str | None = None
    observed_event_ids: tuple[str, ...] = tuple()
    follow_random_value: float | None = None


# 原則として1台1回だけ経路変更する現行モデル。
# 複数回を許可する場合も、イベント数とユニーク車両数は別集計される。
ALLOW_MULTIPLE_ROUTE_CHANGES_PER_LOGICAL_VEHICLE = False
ROUTE_CHANGE_PROHIBITED_EDGES = {"E13", "E15", "E150", "E16", "E12", "E5"}

route_change_events: list[RouteChangeEvent] = []
route_change_state_by_logical_vehicle_id: dict[str, RouteChangeState] = {}
route_change_reason_by_logical_vehicle_id: dict[str, RouteChangeReason] = {}
logical_vehicle_id_by_sumo_vehicle_id: dict[str, str] = {}
route_changed_logical_vehicle_ids: set[str] = set()

# 同調性バイアス:
# 同じ経路変更イベントは一度だけ評価するが、新しいイベントを観測した場合は再評価する。
MAJORITY_OBSERVATION_WINDOW = 60.0
MAJORITY_EVENT_WEIGHTS: dict[str, float] = {
    "route_change": 1.0,
    "uturn": 1.0,
}

latest_successful_route_change_event_by_logical_vehicle_id: dict[
    str,
    RouteChangeEvent,
] = {}
observed_route_change_event_ids_by_logical_vehicle_id: dict[
    str,
    set[str],
] = defaultdict(set)

majority_bias_evaluation_count_by_logical_vehicle_id: dict[str, int] = defaultdict(int)
majority_bias_rejection_count_by_logical_vehicle_id: dict[str, int] = defaultdict(int)


def _is_interval_step(current_time: float, interval: float) -> bool:
    """浮動小数点誤差を許容して、interval 秒境界かを判定する。"""
    if interval <= 0:
        raise ValueError(f"interval must be positive: {interval}")
    quotient = current_time / interval
    return math.isclose(quotient, round(quotient), rel_tol=0.0, abs_tol=1e-9)


def _get_logical_vehicle_id(sumo_vehicle_id: str) -> str:
    """SUMO IDが変わっても不変の論理車両IDを返す。"""
    return logical_vehicle_id_by_sumo_vehicle_id.setdefault(
        sumo_vehicle_id,
        sumo_vehicle_id,
    )


def _safe_get_route(vehID: str) -> tuple[str, ...]:
    try:
        return tuple(traci.vehicle.getRoute(vehID))
    except Exception:
        return tuple()


def _refresh_route_change_counters() -> None:
    """成功イベントから全カウンタを再計算し、直接加算の不整合を防ぐ。"""
    global ROUTE_CHANGED_VEHICLE_COUNT
    global ROUTE_CHANGE_EVENT_COUNT
    global NORMALCY_BIAS_ROUTE_CHANGE_COUNT
    global MAJORITY_BIAS_ROUTE_CHANGE_COUNT
    global ROUTE_CHANGE_COUNT_AFTER_SHELTER_CAPACITY_FULL

    successful_events = [event for event in route_change_events if event.success]
    unique_vehicle_ids = {
        event.logical_vehicle_id
        for event in successful_events
    }

    ROUTE_CHANGE_EVENT_COUNT = len(successful_events)
    ROUTE_CHANGED_VEHICLE_COUNT = len(unique_vehicle_ids)
    NORMALCY_BIAS_ROUTE_CHANGE_COUNT = sum(
        event.reason == "normalcy" for event in successful_events
    )
    MAJORITY_BIAS_ROUTE_CHANGE_COUNT = sum(
        event.reason == "majority" for event in successful_events
    )
    ROUTE_CHANGE_COUNT_AFTER_SHELTER_CAPACITY_FULL = sum(
        event.reason == "shelter_full" for event in successful_events
    )

def get_avg_time_by_route(
    route_info_with_receive_time: dict,
    target_route,
) -> float | None:
    """
    指定した経路に対応する平均所要時間を取得する。

    Args:
        route_info_with_receive_time:
            {
                receive_time: {
                    route_tuple: {
                        "avg_time": float,
                        "vehicles": int,
                    }
                }
            }

        target_route:
            検索対象の経路。listまたはtuple。

    Returns:
        対応するavg_time。
        経路が存在しない場合はNone。
    """
    if not route_info_with_receive_time:
        return None

    latest_time = max(route_info_with_receive_time)
    route_info_dict = route_info_with_receive_time.get(
        latest_time,
        {},
    )

    target_route = tuple(target_route)
    route_info = route_info_dict.get(target_route)

    if route_info is None:
        return None

    avg_time = route_info.get("avg_time")

    if avg_time is None:
        return None

    return float(avg_time)


def _new_route_change_event_id(
    logical_vehicle_id: str,
    *,
    success: bool,
) -> str:
    """試行内で一意な経路変更イベントIDを生成する。"""
    status = "success" if success else "failure"
    return f"{logical_vehicle_id}:{status}:{len(route_change_events)}"


def _record_route_change_event(event: RouteChangeEvent) -> None:
    route_change_events.append(event)

    if event.success:
        latest_successful_route_change_event_by_logical_vehicle_id[
            event.logical_vehicle_id
        ] = event

    _refresh_route_change_counters()

    # print(
    #     "[ROUTE_CHANGE]",
    #     f"logical_vehicle_id={event.logical_vehicle_id}",
    #     f"sumo_vehicle_id_before={event.sumo_vehicle_id_before}",
    #     f"sumo_vehicle_id_after={event.sumo_vehicle_id_after}",
    #     f"decision_time={event.decision_time}",
    #     f"execution_time={event.execution_time}",
    #     f"reason={event.reason}",
    #     f"state={route_change_state_by_logical_vehicle_id.get(event.logical_vehicle_id)}",
    #     f"from_edge={event.from_edge_id}",
    #     f"new_shelter={event.target_shelter_id}",
    #     f"success={event.success}",
    #     f"failure_reason={event.failure_reason}",
    #     f"observed_event_ids={event.observed_event_ids}",
    #     f"follow_random_value={event.follow_random_value}",
    #     f"route_before={event.route_before}",
    #     f"route_after={event.route_after}",
    #     f"route_changed_vehicle_count={ROUTE_CHANGED_VEHICLE_COUNT}",
    #     f"route_change_event_count={ROUTE_CHANGE_EVENT_COUNT}",
    # )


def _route_change_already_completed(logical_vehicle_id: str) -> bool:
    return (
        not ALLOW_MULTIPLE_ROUTE_CHANGES_PER_LOGICAL_VEHICLE
        and logical_vehicle_id in route_changed_logical_vehicle_ids
    )


def _mark_successful_route_change(
    *,
    logical_vehicle_id: str,
    sumo_vehicle_id_before: str,
    sumo_vehicle_id_after: str | None,
    agent: Agent,
    decision_time: float,
    execution_time: float,
    reason: RouteChangeReason,
    from_edge_id: str,
    target_shelter_id: str,
    route_before: tuple[str, ...],
    route_after: tuple[str, ...],
    change_type: RouteChangeType = "route_change",
    observed_event_ids: tuple[str, ...] = tuple(),
    follow_random_value: float | None = None,
) -> None:
    """経路変更が実際に成功した後だけ、状態・イベント・カウンタを更新する。"""
    _pj_point = None
    if _PJ is None:
        if _route_change_already_completed(logical_vehicle_id):
            raise AssertionError(
                "Duplicate successful route change was about to be recorded: "
                f"logical_vehicle_id={logical_vehicle_id}, reason={reason}"
            )
    else:
        # v3(B):(論理車両, 判断地点) で 1 回、同調は論理車両で 1 回(重複なら止める)
        _pj_point = _PJ.mark_success(
            logical_vehicle_id, _PJ_DECISION_EDGE.get(logical_vehicle_id, ""), reason)

    agent.set_evacuation_route_changed_flg(True)
    agent.set_agent_action_name("rc")

    if change_type == "uturn":
        set_uturn_flag = getattr(agent, "set_route_change_uturn_flg", None)
        if callable(set_uturn_flag):
            set_uturn_flag(True)

    route_change_state_by_logical_vehicle_id[logical_vehicle_id] = RouteChangeState.COMPLETED
    route_change_reason_by_logical_vehicle_id[logical_vehicle_id] = reason
    route_changed_logical_vehicle_ids.add(logical_vehicle_id)
    route_change_time_by_vehID_dict.setdefault(logical_vehicle_id, execution_time)

    if sumo_vehicle_id_after:
        logical_vehicle_id_by_sumo_vehicle_id[sumo_vehicle_id_after] = logical_vehicle_id
        new_agent = agent_by_vehID_dict.get(sumo_vehicle_id_after)
        if new_agent is not None:
            new_agent.set_evacuation_route_changed_flg(True)
            new_agent.set_agent_action_name("rc")
            if change_type == "uturn":
                set_new_uturn_flag = getattr(
                    new_agent,
                    "set_route_change_uturn_flg",
                    None,
                )
                if callable(set_new_uturn_flag):
                    set_new_uturn_flag(True)

    event_id = _new_route_change_event_id(
        logical_vehicle_id,
        success=True,
    )
    if _PJ is not None:
        _pj_note_event(event_id, logical_vehicle_id, _pj_point, reason, change_type, route_after)
    _record_route_change_event(
        RouteChangeEvent(
            event_id=event_id,
            logical_vehicle_id=logical_vehicle_id,
            sumo_vehicle_id_before=sumo_vehicle_id_before,
            sumo_vehicle_id_after=sumo_vehicle_id_after,
            decision_time=decision_time,
            execution_time=execution_time,
            reason=reason,
            change_type=change_type,
            from_edge_id=from_edge_id,
            target_shelter_id=target_shelter_id,
            route_before=route_before,
            route_after=route_after,
            success=True,
            observed_event_ids=observed_event_ids,
            follow_random_value=follow_random_value,
        )
    )

def _mark_failed_route_change(
    *,
    logical_vehicle_id: str,
    sumo_vehicle_id: str,
    decision_time: float,
    reason: RouteChangeReason,
    from_edge_id: str,
    target_shelter_id: str,
    route_before: tuple[str, ...],
    failure_reason: str,
    change_type: RouteChangeType = "route_change",
    observed_event_ids: tuple[str, ...] = tuple(),
    follow_random_value: float | None = None,
) -> None:
    """失敗はイベントとして残すが、成功カウンタ・変更済みフラグは更新しない。"""
    route_change_state_by_logical_vehicle_id[logical_vehicle_id] = RouteChangeState.FAILED
    event_id = _new_route_change_event_id(
        logical_vehicle_id,
        success=False,
    )
    _record_route_change_event(
        RouteChangeEvent(
            event_id=event_id,
            logical_vehicle_id=logical_vehicle_id,
            sumo_vehicle_id_before=sumo_vehicle_id,
            sumo_vehicle_id_after=None,
            decision_time=decision_time,
            execution_time=None,
            reason=reason,
            change_type=change_type,
            from_edge_id=from_edge_id,
            target_shelter_id=target_shelter_id,
            route_before=route_before,
            route_after=route_before,
            success=False,
            failure_reason=failure_reason,
            observed_event_ids=observed_event_ids,
            follow_random_value=follow_random_value,
        )
    )

def _resolve_shelter_id_by_destination_edge(
    destination_edge_id: str,
) -> tuple[str | None, str | None]:
    """目的地edgeからparkingArea IDとして使う避難所IDを逆引きする。"""
    if not destination_edge_id:
        return None, "destination edge is empty"

    shelter_id = find_shelterID_by_edgeID_by_shelterID(
        edgeID=destination_edge_id,
        edgeID_by_shelterID=edgeID_by_shelterID,
    )
    if not shelter_id:
        return (
            None,
            "no shelter ID corresponds to destination edge: "
            f"destination_edge={destination_edge_id}, "
            f"edgeID_by_shelterID={edgeID_by_shelterID}",
        )

    return shelter_id, None


def _set_parking_area_stop_for_changed_destination(
    *,
    vehID: str,
    destination_edge_id: str,
    expected_shelter_id: str | None = None,
) -> tuple[bool, str | None, str | None]:
    """
    変更後の目的地edgeから避難所IDを逆引きし、駐車場停止を設定する。

    Returns:
        success, resolved_shelter_id, error
    """
    resolved_shelter_id, resolve_error = (
        _resolve_shelter_id_by_destination_edge(destination_edge_id)
    )
    if resolve_error is not None or resolved_shelter_id is None:
        return False, None, resolve_error or "failed to resolve shelter ID"

    # routing側の候補とrunner側の逆引き結果が食い違う場合は、
    # 誤ったparkingAreaへ停止を設定しない。
    if (
        expected_shelter_id
        and resolved_shelter_id != expected_shelter_id
    ):
        return (
            False,
            resolved_shelter_id,
            "candidate shelter and destination-edge lookup disagree: "
            f"expected_shelter={expected_shelter_id}, "
            f"resolved_shelter={resolved_shelter_id}, "
            f"destination_edge={destination_edge_id}",
        )

    try:
        traci.vehicle.setParkingAreaStop(
            vehID=vehID,
            stopID=resolved_shelter_id,
            duration=ROUTE_CHANGE_PARKING_DURATION,
        )
    except traci.exceptions.TraCIException as exc:
        return (
            False,
            resolved_shelter_id,
            "setParkingAreaStop failed: "
            f"vehID={vehID}, stopID={resolved_shelter_id}, "
            f"destination_edge={destination_edge_id}, error={exc}",
        )

    if DEBUG_ROUTE_MANEUVER:
        print(
            "[ROUTE_CHANGE_PARKING_UPDATED]",
            f"vehID={vehID}",
            f"destination_edge={destination_edge_id}",
            f"shelterID={resolved_shelter_id}",
            f"duration={ROUTE_CHANGE_PARKING_DURATION}",
        )

    return True, resolved_shelter_id, None


def _rollback_route_after_parking_failure(
    *,
    vehID: str,
    route_before: tuple[str, ...],
    current_edge_id: str | None = None,
    route_id_before: str | None = None,
) -> str | None:
    """駐車停止設定に失敗した場合、可能な範囲で変更前経路へ戻す。"""
    try:
        if route_id_before:
            traci.vehicle.setRouteID(vehID, route_id_before)
            return None

        rollback_start_edge = current_edge_id
        if not rollback_start_edge:
            rollback_start_edge = traci.vehicle.getRoadID(vehID)

        if rollback_start_edge not in route_before:
            return (
                "rollback route does not contain the current edge: "
                f"current_edge={rollback_start_edge}, "
                f"route_before={route_before}"
            )

        rollback_route = list(
            route_before[route_before.index(rollback_start_edge):]
        )
        if not rollback_route:
            return "rollback route is empty"

        traci.vehicle.setRoute(vehID, rollback_route)
        return None

    except traci.exceptions.TraCIException as exc:
        return f"route rollback failed: {exc}"


def _execute_set_route_id(
    vehID: str,
    routeID: str,
    *,
    target_destination_edge: str | None = None,
    expected_target_shelter_id: str | None = None,
) -> tuple[bool, tuple[str, ...], tuple[str, ...], str | None]:
    """
    route IDを変更し、避難先edgeが変わる場合はparkingArea停止も更新する。

    経路変更と駐車停止更新の両方が成功した場合だけsuccess=Trueを返す。
    """
    route_before = _safe_get_route(vehID)
    destination_before = route_before[-1] if route_before else ""

    try:
        route_id_before = traci.vehicle.getRouteID(vehID)
    except traci.exceptions.TraCIException:
        route_id_before = None

    try:
        traci.vehicle.setRouteID(vehID, routeID)
        print(f"routeID:{routeID}")
    except traci.exceptions.TraCIException as exc:
        return False, route_before, route_before, str(exc)

    route_after = _safe_get_route(vehID)
    if route_before and route_after == route_before:
        return False, route_before, route_after, "route did not change"

    destination_after = (
        target_destination_edge
        or (route_after[-1] if route_after else "")
    )
    if not destination_after:
        rollback_error = _rollback_route_after_parking_failure(
            vehID=vehID,
            route_before=route_before,
            route_id_before=route_id_before,
        )
        error = "changed route has no destination edge"
        if rollback_error:
            error += f"; {rollback_error}"
        return False, route_before, _safe_get_route(vehID), error

    if route_after and route_after[-1] != destination_after:
        rollback_error = _rollback_route_after_parking_failure(
            vehID=vehID,
            route_before=route_before,
            route_id_before=route_id_before,
        )
        error = (
            "route destination differs from requested destination: "
            f"route_destination={route_after[-1]}, "
            f"requested_destination={destination_after}"
        )
        if rollback_error:
            error += f"; {rollback_error}"
        return False, route_before, _safe_get_route(vehID), error

    if destination_after != destination_before:
        parking_success, _, parking_error = (
            _set_parking_area_stop_for_changed_destination(
                vehID=vehID,
                destination_edge_id=destination_after,
                expected_shelter_id=expected_target_shelter_id,
            )
        )
        if not parking_success:
            rollback_error = _rollback_route_after_parking_failure(
                vehID=vehID,
                route_before=route_before,
                route_id_before=route_id_before,
            )
            error = parking_error or "parking stop update failed"
            if rollback_error:
                error += f"; {rollback_error}"
            return False, route_before, _safe_get_route(vehID), error

    try:
        traci.vehicle.setColor(vehID, ROUTE_CHANGE_COLOR)
    except traci.exceptions.TraCIException as exc:
        # 色変更は可視化のみ。経路変更成功を取り消さない。
        print(f"[ROUTE_CHANGE_COLOR_WARNING] vehID={vehID} error={exc}")

    return True, route_before, route_after, None


def _execute_set_route_edges(
    *,
    vehID: str,
    current_edgeID: str,
    route_edges_for_sumo: tuple[str, ...] | list[str],
    target_destination_edge: str | None = None,
    expected_target_shelter_id: str | None = None,
) -> tuple[bool, tuple[str, ...], tuple[str, ...], str | None]:
    """
    現在edgeから始まる残り経路を設定する。

    避難先edgeが変わる場合は、経路変更後に目的地edgeから避難所IDを
    逆引きし、setParkingAreaStop()も成功した場合だけ変更成功とする。
    """
    route_before = _safe_get_route(vehID)
    destination_before = route_before[-1] if route_before else ""
    route_edges = list(route_edges_for_sumo)

    if not route_edges:
        return False, route_before, route_before, "route_edges_for_sumo is empty"
    if route_edges[0] != current_edgeID:
        return (
            False,
            route_before,
            route_before,
            "candidate route must start at the current edge: "
            f"current_edge={current_edgeID}, first_edge={route_edges[0]}",
        )

    destination_after = target_destination_edge or route_edges[-1]
    if route_edges[-1] != destination_after:
        return (
            False,
            route_before,
            route_before,
            "candidate route destination differs from requested destination: "
            f"route_destination={route_edges[-1]}, "
            f"requested_destination={destination_after}",
        )
    if route_edges[-1] == "E16":
        shelterID = "ShelterA_1"
    elif route_edges[-1] == "E13":
        shelterID = "ShelterA_2"
    else:
        return False, route_before, route_before, "candidate route does not end at a known shelter"
    try:
        traci.vehicle.setRoute(vehID, route_edges)
        traci.vehicle.setParkingAreaStop(
                vehID=vehID,
                stopID=shelterID,
                duration=100000,
        )
    except traci.exceptions.TraCIException as exc:
        return False, route_before, route_before, str(exc)

    route_after = _safe_get_route(vehID)
    if route_before and route_after == route_before:
        return False, route_before, route_after, "route did not change"

    if not route_after or route_after[-1] != destination_after:
        rollback_error = _rollback_route_after_parking_failure(
            vehID=vehID,
            route_before=route_before,
            current_edge_id=current_edgeID,
        )
        error = (
            "applied route destination differs from requested destination: "
            f"route_after={route_after}, "
            f"requested_destination={destination_after}"
        )
        if rollback_error:
            error += f"; {rollback_error}"
        return False, route_before, _safe_get_route(vehID), error

    if destination_after != destination_before:
        parking_success, _, parking_error = (
            _set_parking_area_stop_for_changed_destination(
                vehID=vehID,
                destination_edge_id=destination_after,
                expected_shelter_id=expected_target_shelter_id,
            )
        )
        if not parking_success:
            rollback_error = _rollback_route_after_parking_failure(
                vehID=vehID,
                route_before=route_before,
                current_edge_id=current_edgeID,
            )
            error = parking_error or "parking stop update failed"
            if rollback_error:
                error += f"; {rollback_error}"
            return False, route_before, _safe_get_route(vehID), error

    try:
        traci.vehicle.setColor(vehID, ROUTE_CHANGE_COLOR)
    except traci.exceptions.TraCIException as exc:
        print(f"[ROUTE_CHANGE_COLOR_WARNING] vehID={vehID} error={exc}")

    return True, route_before, route_after, None

def _execute_generated_vehicle_route_change(
    *,
    target_vehID: str,
    current_new_vehicle_count: int,
    vehInfo_by_target_vehID: VehicleInfo,
    agent_by_target_vehID: Agent,
    from_edgeID: str,
    new_shelterID: str,
    to_edgeID: str,
) -> tuple[int, bool, str | None, tuple[str, ...], tuple[str, ...], str | None]:
    """
    車両再生成型の経路変更を実行する。

    Returns:
        updated_count, success, new_vehID, route_before, route_after, error
    """
    if not (from_edgeID and new_shelterID and to_edgeID):
        return (
            current_new_vehicle_count,
            False,
            None,
            _safe_get_route(target_vehID),
            tuple(),
            "empty route-change candidate",
        )

    route_before = _safe_get_route(target_vehID)
    agent_ids_before = set(agent_by_vehID_dict)
    vehinfo_ids_before = set(vehInfo_by_vehID_dict)

    try:
        updated_count = generate_new_veh_based_on_route_time(
            target_vehID=target_vehID,
            NEW_VEHICLE_COUNT=current_new_vehicle_count,
            agent_list=agent_list,
            vehInfo_list=vehInfo_list,
            vehInfo_by_target_vehID=vehInfo_by_target_vehID,
            agent_by_target_vehID=agent_by_target_vehID,
            from_edgeID=from_edgeID,
            new_shelterID=new_shelterID,
            to_edgeID=to_edgeID,
            color_mode="",
            agent_by_vehID_dict=agent_by_vehID_dict,
            vehInfo_by_vehID_dict=vehInfo_by_vehID_dict,
        )
    except Exception as exc:
        return (
            current_new_vehicle_count,
            False,
            None,
            route_before,
            tuple(),
            str(exc),
        )

    new_agent_ids = set(agent_by_vehID_dict) - agent_ids_before
    new_vehinfo_ids = set(vehInfo_by_vehID_dict) - vehinfo_ids_before
    new_vehicle_ids = sorted(new_agent_ids & new_vehinfo_ids)

    if updated_count <= current_new_vehicle_count:
        return updated_count, False, None, route_before, tuple(), "new vehicle count did not increase"
    if len(new_vehicle_ids) != 1:
        return (
            updated_count,
            False,
            None,
            route_before,
            tuple(),
            f"expected one generated vehicle, got {new_vehicle_ids}",
        )

    new_vehID = new_vehicle_ids[0]
    route_after = _safe_get_route(new_vehID)
    return updated_count, True, new_vehID, route_before, route_after, None


def _execute_route_maneuver_decision(
    *,
    current_vehID: str,
    logical_vehicle_id: str,
    current_edgeID: str,
    current_time: float,
    decision: RouteManeuverDecision,
    reason: RouteChangeReason,
    vehInfo_by_current_vehID: VehicleInfo,
    agent_by_current_vehID: Agent,
    current_new_vehicle_count: int,
    observed_event_ids: tuple[str, ...] = tuple(),
    follow_random_value: float | None = None,
) -> tuple[int, bool]:
    """選択済みmaneuver_typeと実行方法を1対1に対応させる。"""
    candidate = decision.best_candidate
    if candidate is None or not decision.approved:
        return current_new_vehicle_count, False

    route_change_state_by_logical_vehicle_id[
        logical_vehicle_id
    ] = RouteChangeState.EXECUTING

    if candidate.maneuver_type == "forward_reroute":
        route_edges = tuple(candidate.route_edges_for_sumo)
        if (
            candidate.from_edge_id != current_edgeID
            or not route_edges
            or route_edges[0] != current_edgeID
        ):
            _mark_failed_route_change(
                logical_vehicle_id=logical_vehicle_id,
                sumo_vehicle_id=current_vehID,
                decision_time=current_time,
                reason=reason,
                change_type="route_change",
                from_edge_id=candidate.from_edge_id,
                target_shelter_id=candidate.shelter_id,
                route_before=_safe_get_route(current_vehID),
                failure_reason=(
                    "invalid forward-reroute contract: "
                    f"from_edge={candidate.from_edge_id}, "
                    f"current_edge={current_edgeID}, "
                    f"route_edges={route_edges}"
                ),
                observed_event_ids=observed_event_ids,
                follow_random_value=follow_random_value,
            )
            return current_new_vehicle_count, False

        success, route_before, route_after, error = _execute_set_route_edges(
            vehID=current_vehID,
            current_edgeID=current_edgeID,
            route_edges_for_sumo=route_edges,
            target_destination_edge=candidate.edge_id,
            expected_target_shelter_id=candidate.shelter_id,
        )
        if success:
            # 改訂(B4)
            _forward_target_update(
                agent_by_current_vehID, vehInfo_by_current_vehID,
                route_after, candidate.shelter_id,
            )
            _mark_successful_route_change(
                logical_vehicle_id=logical_vehicle_id,
                sumo_vehicle_id_before=current_vehID,
                sumo_vehicle_id_after=current_vehID,
                agent=agent_by_current_vehID,
                decision_time=current_time,
                execution_time=current_time,
                reason=reason,
                change_type="route_change",
                from_edge_id=candidate.from_edge_id,
                target_shelter_id=candidate.shelter_id,
                route_before=route_before,
                route_after=route_after,
                observed_event_ids=observed_event_ids,
                follow_random_value=follow_random_value,
            )
            return current_new_vehicle_count, True

        _mark_failed_route_change(
            logical_vehicle_id=logical_vehicle_id,
            sumo_vehicle_id=current_vehID,
            decision_time=current_time,
            reason=reason,
            change_type="route_change",
            from_edge_id=candidate.from_edge_id,
            target_shelter_id=candidate.shelter_id,
            route_before=route_before,
            failure_reason=error or "setRoute failed",
            observed_event_ids=observed_event_ids,
            follow_random_value=follow_random_value,
        )
        return current_new_vehicle_count, False

    if candidate.maneuver_type == "uturn":
        if candidate.route_edges_for_sumo:
            _mark_failed_route_change(
                logical_vehicle_id=logical_vehicle_id,
                sumo_vehicle_id=current_vehID,
                decision_time=current_time,
                reason=reason,
                change_type="uturn",
                from_edge_id=candidate.from_edge_id,
                target_shelter_id=candidate.shelter_id,
                route_before=_safe_get_route(current_vehID),
                failure_reason=(
                    "U-turn candidate unexpectedly contains "
                    "route_edges_for_sumo"
                ),
                observed_event_ids=observed_event_ids,
                follow_random_value=follow_random_value,
            )
            return current_new_vehicle_count, False

        (
            updated_count,
            success,
            new_vehID,
            route_before,
            route_after,
            error,
        ) = _execute_generated_vehicle_route_change(
            target_vehID=current_vehID,
            current_new_vehicle_count=current_new_vehicle_count,
            vehInfo_by_target_vehID=vehInfo_by_current_vehID,
            agent_by_target_vehID=agent_by_current_vehID,
            from_edgeID=candidate.from_edge_id,
            new_shelterID=candidate.shelter_id,
            to_edgeID=candidate.edge_id,
        )
        if success:
            _mark_successful_route_change(
                logical_vehicle_id=logical_vehicle_id,
                sumo_vehicle_id_before=current_vehID,
                sumo_vehicle_id_after=new_vehID,
                agent=agent_by_current_vehID,
                decision_time=current_time,
                execution_time=current_time,
                reason=reason,
                change_type="uturn",
                from_edge_id=candidate.from_edge_id,
                target_shelter_id=candidate.shelter_id,
                route_before=route_before,
                route_after=route_after,
                observed_event_ids=observed_event_ids,
                follow_random_value=follow_random_value,
            )
            return updated_count, True

        _mark_failed_route_change(
            logical_vehicle_id=logical_vehicle_id,
            sumo_vehicle_id=current_vehID,
            decision_time=current_time,
            reason=reason,
            change_type="uturn",
            from_edge_id=candidate.from_edge_id,
            target_shelter_id=candidate.shelter_id,
            route_before=route_before,
            failure_reason=error or "vehicle regeneration failed",
            observed_event_ids=observed_event_ids,
            follow_random_value=follow_random_value,
        )
        return updated_count, False

    _mark_failed_route_change(
        logical_vehicle_id=logical_vehicle_id,
        sumo_vehicle_id=current_vehID,
        decision_time=current_time,
        reason=reason,
        from_edge_id=candidate.from_edge_id,
        target_shelter_id=candidate.shelter_id,
        route_before=_safe_get_route(current_vehID),
        failure_reason=f"unknown maneuver_type={candidate.maneuver_type}",
        observed_event_ids=observed_event_ids,
        follow_random_value=follow_random_value,
    )
    return current_new_vehicle_count, False

def _assert_route_change_consistency() -> None:
    successful_events = [event for event in route_change_events if event.success]
    assert ROUTE_CHANGE_EVENT_COUNT == len(successful_events)
    assert ROUTE_CHANGED_VEHICLE_COUNT == len(
        {event.logical_vehicle_id for event in successful_events}
    )
    assert (
        NORMALCY_BIAS_ROUTE_CHANGE_COUNT
        + MAJORITY_BIAS_ROUTE_CHANGE_COUNT
        + ROUTE_CHANGE_COUNT_AFTER_SHELTER_CAPACITY_FULL
        == ROUTE_CHANGE_EVENT_COUNT
    )

def run():
    while traci.simulation.getTime() < END_SIMULATION_TIME:
        traci.simulationStep()
        if _REV.log_sections:
            _rev.RAW.maybe_log_sections(traci.simulation.getTime(), traci)
        control_vehicles()
        if _REV.log_information:
            _log_information_round(traci.simulation.getTime())
    _close_information_log()
    _write_decisions()
    traci.close()
    sys.stdout.flush()

# 改訂(B2、12/10 に 1-1-4 へ移植):通信方式。legacy は元の車両ごとの通信(v2v_communication)。
COMMUNICATION_INTERVAL = 10.0
ROUND_BASED_COMMUNICATION = _REV.round_based_communication
LAST_COMMUNICATION_ROUND_RESULT = None


# 改訂(M3): 情報伝達の記録(log_information = true のときだけ。シミュレーションの状態は変えない)
#   通信ラウンドの時刻(10 s ごと)に、全車両について 1 行ずつ JSON で書く:
#   {"t": 時刻, "mode": 通信方式,
#    "v": [[sumo_id, edge, lane_pos, x, y, comm, info_t, n_routes, direct, comp], ...],
#    "comps": [連結成分の大きさ, ...]}
#     info_t   : 持っている経路情報の元の時刻(避難所で受け取った時刻)。なければ null
#     n_routes : その情報に入っている経路の数(2 未満なら判断に入らない)
#     direct   : このラウンドで避難所から直接受け取ったか(round 単位の通信のときだけ)
#     comp     : このラウンドの連結成分の番号(round 単位の通信のときだけ)
# =========================
_INFORMATION_LOG = None


def _information_log_path() -> str:
    if _REV.information_output:
        return _REV.information_output
    return str(Path(_REV.raw_output).resolve().parent / "information.jsonl.gz")


def _log_information_round(current_time: float) -> None:
    global _INFORMATION_LOG
    if not _is_interval_step(current_time, COMMUNICATION_INTERVAL):
        return
    if _INFORMATION_LOG is None:
        import gzip
        path = _information_log_path()
        Path(path).parent.mkdir(parents=True, exist_ok=True)
        _INFORMATION_LOG = gzip.open(path, "wt", encoding="utf-8")
        print(f"[INFORMATION_LOG] path={path}")

    comp_by_vehicle: dict[str, int] = {}
    comps: list[int] = []
    result = LAST_COMMUNICATION_ROUND_RESULT if ROUND_BASED_COMMUNICATION else None
    communication_round = int(round(current_time / COMMUNICATION_INTERVAL))
    if result is not None and getattr(result, "communication_round", None) == communication_round:
        for idx, comp in enumerate(result.connected_components):
            comps.append(len(comp))
            for vid in comp:
                comp_by_vehicle[vid] = idx

    rows = []
    for vid in traci.vehicle.getIDList():
        vi = vehInfo_by_vehID_dict.get(vid)
        if vi is None:
            continue
        try:
            edge = traci.vehicle.getRoadID(vid)
            lane_pos = traci.vehicle.getLanePosition(vid)
            x, y = traci.vehicle.getPosition(vid)
        except Exception:
            continue
        info = vi.get_avg_evac_time_by_route_by_recive_time() or {}
        info_t, n_routes = None, 0
        if info:
            latest = max(info)
            n_routes = len(info.get(latest) or {})
            if n_routes:
                info_t = float(latest)
        direct = None
        if ROUND_BASED_COMMUNICATION and hasattr(vi, "get_forwardable_information_records"):
            direct = bool(vi.get_forwardable_information_records(
                communication_round, information_kinds={"route_average_time"}))
        rows.append([vid, edge, round(lane_pos, 1), round(x, 1), round(y, 1),
                     bool(vi.get_vehicle_comm_enabled_flag()), info_t, n_routes,
                     direct, comp_by_vehicle.get(vid)])
    info_rec = {"t": float(current_time), "mode": _REV.communication_mode, "v": rows, "comps": comps}
    if _REV.route_info_ttl_s is not None:
        # v3(C):このラウンドで期限切れのため送らなかった / 送った経路情報の件数と、送ったものの古さの最大値
        import evacsim.agents.VehicleInfo_round as _vi
        info_rec["ttl"] = {"ttl_s": _REV.route_info_ttl_s, **_vi.ROUND_TTL_STATS}
    _INFORMATION_LOG.write(json.dumps(info_rec, separators=(",", ":")) + "\n")


def _close_information_log() -> None:
    global _INFORMATION_LOG
    if _INFORMATION_LOG is not None:
        _INFORMATION_LOG.close()
        _INFORMATION_LOG = None


# =========================
# 改訂(B2): round 単位の通信(jip/v2v-only eda485c の runner から取り込み)
# communication_mode = v2v_dtn / v2v_only のときだけ使う。
# =========================
def _build_candidate_neighbors(
    active_vehicle_ids: tuple[str, ...],
    *,
    step_cache,
) -> dict[str, tuple[str, ...]]:
    """通信ラウンド開始時点の近傍候補を全車両分まとめて取得する。"""
    active_vehicle_id_set = set(active_vehicle_ids)
    candidates: dict[str, tuple[str, ...]] = {}

    for vehicle_id in active_vehicle_ids:
        try:
            around_vehicle_ids = get_around_vehIDs(
                target_vehID=vehicle_id,
                custome_edge_list=custome_edge_list,
                step_cache=step_cache,
            )
        except Exception as exc:
            print(
                "[COMMUNICATION_NEIGHBOR_WARNING]",
                f"vehicle_id={vehicle_id}",
                f"error={exc}",
            )
            around_vehicle_ids = ()

        candidates[vehicle_id] = tuple(
            sorted(
                other_vehicle_id
                for other_vehicle_id in around_vehicle_ids
                if other_vehicle_id in active_vehicle_id_set
                and other_vehicle_id != vehicle_id
            )
        )

    return candidates


def process_communication_round(
    *,
    active_vehicle_ids: tuple[str, ...],
    current_time: float,
    step_cache,
    tsunami_detected_vehicle_ids: tuple[str, ...] = (),
):
    """
    1通信ラウンドを順序非依存で処理する(eda485c と同じ)。

    1. 全車両のV2Shelter直接取得情報を確定
    2. 必要なら津波前兆の直接検知情報を確定
    3. 通信開始時点のスナップショットからV2V共有結果を一括計算
    """
    from evacsim.sim.communication import (  # round 実装(差し替え済み)
        CommunicationMode,
        execute_v2v_communication_round_traci,
        record_direct_tsunami_precursor_info,
    )

    communication_mode = CommunicationMode(_REV.communication_mode)
    communication_round = int(
        round(current_time / COMMUNICATION_INTERVAL)
    )

    shelter_edge_ids = set(edgeID_by_shelterID.values())
    shelter_id_by_vehicle_id: dict[str, str] = {}
    eligible_vehicle_ids: list[str] = []

    for vehicle_id in active_vehicle_ids:
        vehicle_info = vehInfo_by_vehID_dict.get(vehicle_id)
        if vehicle_info is None or vehicle_id not in agent_by_vehID_dict:
            continue
        if not vehicle_info.get_vehicle_comm_enabled_flag():
            continue
        if vehicle_info.get_arrival_flag():
            continue

        try:
            current_edge_id = get_vehicle_road_id_cached(
                vehicle_id,
                step_cache=step_cache,
            )
        except Exception:
            continue
        if current_edge_id in shelter_edge_ids:
            # 到着処理より前に通信を実行しているため、到着エッジ上の車両は除外する。
            continue

        shelter_id = vehicle_info.get_target_shelter()
        if not shelter_id:
            continue

        eligible_vehicle_ids.append(vehicle_id)
        shelter_id_by_vehicle_id[vehicle_id] = shelter_id

    eligible_vehicle_ids_tuple = tuple(sorted(eligible_vehicle_ids))

    # Phase 1: 直接取得情報を先に全車両分確定する。
    for vehicle_id in eligible_vehicle_ids_tuple:
        vehicle_info = vehInfo_by_vehID_dict[vehicle_id]
        v2shelter_communication(
            target_vehID=vehicle_id,
            shelterID=shelter_id_by_vehicle_id[vehicle_id],
            vehInfo_list=vehInfo_list,
            shelter_list=shelter_list,
            COMMUNICATION_RANGE=COMM_RANGE,
            target_vehInfo=vehicle_info,
            vehInfo_by_vehID_dict=vehInfo_by_vehID_dict,
            step_cache=step_cache,
            current_time=current_time,
            communication_round=communication_round,
        )

    eligible_vehicle_id_set = set(eligible_vehicle_ids_tuple)
    for vehicle_id in tsunami_detected_vehicle_ids:
        if vehicle_id not in eligible_vehicle_id_set:
            continue
        record_direct_tsunami_precursor_info(
            vehInfo_by_vehID_dict[vehicle_id],
            detected_time=current_time,
            communication_round=communication_round,
            source_id=vehicle_id,
        )

    candidate_neighbors_by_vehicle_id = _build_candidate_neighbors(
        eligible_vehicle_ids_tuple,
        step_cache=step_cache,
    )

    # Phase 2/3: スナップショット計算と一括反映。
    return execute_v2v_communication_round_traci(
        active_vehicle_ids=eligible_vehicle_ids_tuple,
        vehicle_info_by_id=vehInfo_by_vehID_dict,
        communication_range=COMM_RANGE,
        communication_mode=communication_mode,
        communication_round=communication_round,
        current_time=current_time,
        candidate_neighbors_by_vehicle_id=(
            candidate_neighbors_by_vehicle_id
        ),
        step_cache=step_cache,
    )


def control_vehicles():
    vehIDs = tuple(traci.vehicle.getIDList())
    current_time = traci.simulation.getTime()
    is_step_10 = _is_interval_step(current_time, 10.0)
    step_cache = create_step_cache(current_time=current_time)

    global NEW_VEHICLE_COUNT
    global LAST_COMMUNICATION_ROUND_RESULT

    # 改訂(B2): round 単位の通信は車両ループより前にラウンドごとに 1 回だけ行う(1-1-2 と同じ)。
    if ROUND_BASED_COMMUNICATION and _is_interval_step(
        current_time, COMMUNICATION_INTERVAL
    ):
        LAST_COMMUNICATION_ROUND_RESULT = process_communication_round(
            active_vehicle_ids=vehIDs,
            current_time=float(current_time),
            step_cache=step_cache,
        )

    # 改訂(§3.3):自車の過去 N 秒の平均速度のための記録(own_recent のときだけ)
    update_own_speed_tracker(vehIDs, float(current_time))

    for current_vehID in vehIDs:
        vehInfo_by_current_vehID: VehicleInfo | None = vehInfo_by_vehID_dict.get(current_vehID)
        agent_by_current_vehID: Agent | None = agent_by_vehID_dict.get(current_vehID)

        if vehInfo_by_current_vehID is None or agent_by_current_vehID is None:
            continue

        logical_vehicle_id = _get_logical_vehicle_id(current_vehID)
        route_change_state_by_logical_vehicle_id.setdefault(
            logical_vehicle_id,
            RouteChangeState.NOT_EVALUATED,
        )
        if _REV.save_raw:
            _rev.RAW.note_vehicle(logical_vehicle_id, current_vehID, current_time, traci)

        shelter_for_current_vehID: Shelter = find_shelter_by_edgeID_connect_target_shelter(
            vehInfo_by_current_vehID.get_edgeID_connect_target_shelter(),
            shelter_list,
        )
        current_edgeID: str = get_vehicle_road_id_cached(
            current_vehID,
            step_cache=step_cache,
        )
        if _PJ is not None:   # v3(B):走った edge(内部 edge を除く)と判断中の edge
            _PJ.note_edge(logical_vehicle_id, current_edgeID)
            _PJ_DECISION_EDGE[logical_vehicle_id] = current_edgeID
        current_position = None

        if not agent_by_current_vehID.get_created_time_flg():
            agent_by_current_vehID.set_created_time(current_time)
            agent_by_current_vehID.set_created_time_flg(True)

        # 到着処理
        if current_edgeID in {"E13", "E16"} and not vehInfo_by_current_vehID.get_arrival_flag():
            handle_arrival(
                current_vehID=current_vehID,
                vehInfo_by_current_vehID=vehInfo_by_current_vehID,
                agent_by_current_vehID=agent_by_current_vehID,
                shelter_for_current_vehID=shelter_for_current_vehID,
                shelter_list=shelter_list,
                arrival_time_list=arrival_time_list,
                arrival_time_by_vehID_dict=arrival_time_by_vehID_dict,
                elapsed_time_list=elapsed_time_list,
            )
            continue

        # 避難所近傍の速度制御
        if not vehInfo_by_current_vehID.get_decline_edge_arrival_flag():
            traci.vehicle.setLaneChangeMode(current_vehID, 1024)
            pre_edgeID_near_shelter_flag = is_pre_edgeID_near_shelter(
                current_edgeID=current_edgeID,
                edgeID_near_shelter=vehInfo_by_current_vehID.get_edgeID_connect_target_shelter(),
                custome_edge_list=custome_edge_list,
            )
            if pre_edgeID_near_shelter_flag:
                local_density = get_local_density(vehID=current_vehID, radius=50.0)
                apply_gap_density_speed_control(
                    vehID=current_vehID,
                    local_density=local_density,
                    v_free=6.0,
                    v_min=2.5,
                    gap_min=7.0,
                    tau=1.8,
                    alpha=0.5,
                    slow_time=1.0,
                )

        # V2V / V2Shelter 通信(legacy。round 単位の通信では上で実行済み)
        if (
            not ROUND_BASED_COMMUNICATION
            and vehInfo_by_current_vehID.get_vehicle_comm_enabled_flag()
            and not vehInfo_by_current_vehID.get_arrival_flag()
            and is_step_10
        ):
            if current_position is None:
                current_position = get_vehicle_position_cached(
                    current_vehID,
                    step_cache=step_cache,
                )
            
            around_vehIDs: list = get_around_vehIDs(
                target_vehID=current_vehID,
                custome_edge_list=custome_edge_list,
                step_cache=step_cache,
            )
            v2v_communication(
                target_vehID=current_vehID,
                target_vehInfo=vehInfo_by_current_vehID,
                around_vehIDs=around_vehIDs,
                agent_list=agent_list,
                vehInfo_list=vehInfo_list,
                COMMUNICATION_RANGE=COMM_RANGE,
                target_position=current_position,
                agent_by_vehID_dict=agent_by_vehID_dict,
                vehInfo_by_vehID_dict=vehInfo_by_vehID_dict,
                step_cache=step_cache,
            )
            v2shelter_communication(
                target_vehID=current_vehID,
                shelterID=vehInfo_by_current_vehID.get_target_shelter(),
                vehInfo_list=vehInfo_list,
                shelter_list=shelter_list,
                COMMUNICATION_RANGE=COMM_RANGE,
                target_vehInfo=vehInfo_by_current_vehID,
                target_position=current_position,
                vehInfo_by_vehID_dict=vehInfo_by_vehID_dict,
                step_cache=step_cache,
            )

        if vehInfo_by_current_vehID.get_arrival_flag():
            continue

        # 現行モデルでは、論理車両単位で経路変更は一度だけ。
        if _PJ is None:
            if _route_change_already_completed(logical_vehicle_id):
                assert agent_by_current_vehID.get_evacuation_route_changed_flg(), (
                    "completed logical vehicle must keep route-changed flag: "
                    f"logical_vehicle_id={logical_vehicle_id}, sumo_vehicle_id={current_vehID}"
                )
                continue
        elif _PJ.point_used(logical_vehicle_id, current_edgeID):
            # v3(B):この判断地点ではすでに変更した
            continue

        if not is_step_10:
            continue

        if  len(next(iter(
                    vehInfo_by_current_vehID
                    .get_avg_evac_time_by_route_by_recive_time()
                    .values()
                    )
                )
            )<2:
            if _REV.log_decisions and current_edgeID in PRE_X_DECISION_EDGES:
                _log_decision({"kind": "pre_x_no_info", "veh": logical_vehicle_id,
                               "edge": current_edgeID,
                               "theta": float(agent_by_current_vehID.get_route_change_threshold())})
            continue
        # v3(C):持っている最新の表が期限切れなら「情報なし」(分岐前・分岐後・同調すべて)
        if _REV.route_info_ttl_s is not None and not _route_info_fresh(
                vehInfo_by_current_vehID, current_time, logical_vehicle_id, current_edgeID):
            continue
        # 改訂(B1): fix_origin_edge のとき E0 も含める(元は {"E1"})
        if current_edgeID in PRE_X_DECISION_EDGES:

            route_info_with_receive_time = (
                vehInfo_by_current_vehID
                .get_avg_evac_time_by_route_by_recive_time()
            )

            # 経路情報がない場合
            if not route_info_with_receive_time:
                    continue

            # 最新時刻の経路情報を取得
            latest_receive_time = max(route_info_with_receive_time)
            latest_route_info = route_info_with_receive_time.get(
                latest_receive_time,
                {},
            )

            # 現在経路と代替経路の2経路分が必要
            if len(latest_route_info) < 2:
                continue

            # 分岐前のE1でのみ、受信した平均所要時間を使って判断
            # 改訂(B1): fix_origin_edge のとき E0 も同じ判断をする(元は == "E1")
            if current_edgeID in PRE_X_DECISION_EDGES:
                current_route = tuple(
                    traci.vehicle.getRoute(current_vehID)
                )

                if _REV.fix_pre_x_alternatives:
                    # 改訂(B3): 現在の経路と分岐する経路のうち、共有された
                    # 平均値を持つものから最小のものを代替経路とする。
                    selected_alternative = _rev.select_pre_x_alternative(
                        current_route=current_route,
                        current_edge_id=current_edgeID,
                        latest_route_info=latest_route_info,
                        edge_id_by_shelter_id=edgeID_by_shelterID,
                    )
                    if selected_alternative is None:
                        continue
                    (
                        alternative_route_edges,
                        alternative_route_avg_time,
                        alternative_shelter_id,
                    ) = selected_alternative
                    current_route_avg_time = get_avg_time_by_route(
                        route_info_with_receive_time=(
                            route_info_with_receive_time
                        ),
                        target_route=current_route,
                    )
                else:
                    target_shelterID = (
                        agent_by_current_vehID.get_target_shelter()
                    )

                    if target_shelterID == "ShelterA_1":
                        alternative_route_id = "E0_E13_0"
                        alternative_shelter_id = "ShelterA_2"
                    elif target_shelterID == "ShelterA_2":
                        alternative_route_id = "E0_E16_0"
                        alternative_shelter_id = "ShelterA_1"
                    else:
                        continue

                    alternative_route_edges = tuple(
                        traci.route.getEdges(
                            alternative_route_id
                        )
                    )

                    current_route_avg_time = get_avg_time_by_route(
                        route_info_with_receive_time=(
                            route_info_with_receive_time
                        ),
                        target_route=current_route,
                    )

                    alternative_route_avg_time = get_avg_time_by_route(
                        route_info_with_receive_time=(
                            route_info_with_receive_time
                        ),
                        target_route=alternative_route_edges,
                    )

                # どちらかの平均所要時間を取得できない場合
                if (
                    current_route_avg_time is None
                    or alternative_route_avg_time is None
                ):
                    continue

                time_gap = (
                    current_route_avg_time
                    - alternative_route_avg_time
                )

                route_change_threshold = float(
                    agent_by_current_vehID
                    .get_route_change_threshold()
                )

                if _REV.log_decisions:
                    _log_decision({
                        "kind": "pre_x", "veh": logical_vehicle_id, "edge": current_edgeID,
                        "info_time": latest_receive_time,
                        "info": {"|".join(r): round(float((v or {}).get("avg_time", float("nan"))), 1)
                                 for r, v in latest_route_info.items()},
                        "cur_route": "|".join(current_route), "t_cur": current_route_avg_time,
                        "alt_route": "|".join(alternative_route_edges), "t_alt": alternative_route_avg_time,
                        "gain": time_gap, "theta": route_change_threshold,
                        "approved": bool(time_gap > route_change_threshold),
                    })
                # 代替経路の時間短縮量が閾値以下なら変更しない
                if time_gap <= route_change_threshold:
                    continue

                # 経路変更を決意
                route_change_state_by_logical_vehicle_id[
                    logical_vehicle_id
                ] = RouteChangeState.DECIDED

                # 代替経路に現在エッジが含まれない場合
                if current_edgeID not in alternative_route_edges:
                    _mark_failed_route_change(
                        logical_vehicle_id=logical_vehicle_id,
                        sumo_vehicle_id=current_vehID,
                        decision_time=current_time,
                        reason="normalcy",
                        change_type="route_change",
                        from_edge_id=current_edgeID,
                        target_shelter_id=alternative_shelter_id,
                        route_before=current_route,
                        failure_reason=(
                            "current edge is not included "
                            "in alternative route"
                        ),
                    )
                    continue

                current_edge_index = (
                    alternative_route_edges.index(
                        current_edgeID
                    )
                )

                route_edges_for_sumo = (
                    alternative_route_edges[
                        current_edge_index:
                    ]
                )

                if not route_edges_for_sumo:
                    _mark_failed_route_change(
                        logical_vehicle_id=logical_vehicle_id,
                        sumo_vehicle_id=current_vehID,
                        decision_time=current_time,
                        reason="normalcy",
                        change_type="route_change",
                        from_edge_id=current_edgeID,
                        target_shelter_id=alternative_shelter_id,
                        route_before=current_route,
                        failure_reason=(
                            "route_edges_for_sumo is empty"
                        ),
                    )
                    continue

                # v3(B):走った edge に戻る候補は使わない
                if _PJ is not None and not _PJ.candidate_allowed(
                        logical_vehicle_id, maneuver_type="forward_reroute",
                        route_edges_for_sumo=route_edges_for_sumo):
                    if _REV.log_decisions:
                        _log_decision({"kind": "pre_x_excluded_traveled", "veh": logical_vehicle_id,
                                       "edge": current_edgeID})
                    continue

                route_change_state_by_logical_vehicle_id[
                    logical_vehicle_id
                ] = RouteChangeState.EXECUTING

                # 既存の共通関数を使って経路変更
                (
                    success,
                    route_before,
                    route_after,
                    error,
                ) = _execute_set_route_edges(
                    vehID=current_vehID,
                    current_edgeID=current_edgeID,
                    route_edges_for_sumo=route_edges_for_sumo,
                )

                if success:
                    # Agent側の目的避難所を更新
                    set_target_shelter = getattr(
                        agent_by_current_vehID,
                        "set_target_shelter",
                        None,
                    )

                    if callable(set_target_shelter):
                        set_target_shelter(
                            alternative_shelter_id
                        )
                    # 改訂(B4):Agent の入口と VehicleInfo も更新する
                    _forward_target_update(
                        agent_by_current_vehID, vehInfo_by_current_vehID,
                        route_after, alternative_shelter_id,
                    )

                    # 成功イベントとして記録
                    # この中でカウンタが自動更新される
                    _mark_successful_route_change(
                        logical_vehicle_id=logical_vehicle_id,
                        sumo_vehicle_id_before=current_vehID,
                        sumo_vehicle_id_after=current_vehID,
                        agent=agent_by_current_vehID,
                        decision_time=current_time,
                        execution_time=current_time,
                        reason="normalcy",
                        change_type="route_change",
                        from_edge_id=current_edgeID,
                        target_shelter_id=(
                            alternative_shelter_id
                        ),
                        route_before=route_before,
                        route_after=route_after,
                    )

                else:
                    _mark_failed_route_change(
                        logical_vehicle_id=logical_vehicle_id,
                        sumo_vehicle_id=current_vehID,
                        decision_time=current_time,
                        reason="normalcy",
                        change_type="route_change",
                        from_edge_id=current_edgeID,
                        target_shelter_id=(
                            alternative_shelter_id
                        ),
                        route_before=route_before,
                        failure_reason=(
                            error or "setRoute failed"
                        ),
                    )

                # 同じステップで正常性・同調性を再評価しない
                continue

        # ============================================================
        # 1. 避難所満杯情報による変更（正常性・同調性とは排他的）
        # ============================================================
        if (
            has_multiple_shelters(edgeID_by_shelterID)
            and agent_by_current_vehID.get_shelter_full_info_obtained_flg()
        ):
            route_change_state_by_logical_vehicle_id[logical_vehicle_id] = RouteChangeState.DECIDED
            route_before = _safe_get_route(current_vehID)
            from_edgeID, shelterID, to_edge_list = find_alternative_shelter_choice(
                current_target_shelterID=agent_by_current_vehID.get_target_shelter(),
                vehID=current_vehID,
                current_edgeID=current_edgeID,
                vehInfo=vehInfo_by_current_vehID,
                shelter_list=shelter_list,
                agent=agent_by_current_vehID,
            )

            if not (from_edgeID and shelterID and to_edge_list):
                _mark_failed_route_change(
                    logical_vehicle_id=logical_vehicle_id,
                    sumo_vehicle_id=current_vehID,
                    decision_time=current_time,
                    reason="shelter_full",
                    from_edge_id=current_edgeID,
                    target_shelter_id=shelterID or "",
                    route_before=route_before,
                    failure_reason="no valid alternative shelter route",
                )
                continue

            route_change_state_by_logical_vehicle_id[logical_vehicle_id] = RouteChangeState.EXECUTING
            (
                NEW_VEHICLE_COUNT,
                success,
                new_vehID,
                route_before,
                route_after,
                error,
            ) = _execute_generated_vehicle_route_change(
                target_vehID=current_vehID,
                current_new_vehicle_count=NEW_VEHICLE_COUNT,
                vehInfo_by_target_vehID=vehInfo_by_current_vehID,
                agent_by_target_vehID=agent_by_current_vehID,
                from_edgeID=from_edgeID,
                new_shelterID=shelterID,
                to_edgeID=to_edge_list[0],
            )
            if success:
                _mark_successful_route_change(
                    logical_vehicle_id=logical_vehicle_id,
                    sumo_vehicle_id_before=current_vehID,
                    sumo_vehicle_id_after=new_vehID,
                    agent=agent_by_current_vehID,
                    decision_time=current_time,
                    execution_time=current_time,
                    reason="shelter_full",
                    change_type="uturn",
                    from_edge_id=current_edgeID,
                    target_shelter_id=shelterID,
                    route_before=route_before,
                    route_after=route_after,
                )
            else:
                _mark_failed_route_change(
                    logical_vehicle_id=logical_vehicle_id,
                    sumo_vehicle_id=current_vehID,
                    decision_time=current_time,
                    reason="shelter_full",
                    from_edge_id=current_edgeID,
                    target_shelter_id=shelterID,
                    route_before=route_before,
                    change_type="uturn",
                    failure_reason=error or "vehicle regeneration failed",
                )
            continue

        # 正常性・同調性は現在の実装方針どおり、渋滞中のみ評価する。
        # if not is_vehID_in_congested_edge(
        #     vehID=current_vehID,
        #     threshold_speed=THRESHOLD_SPEED,
        # ):
        #     continue
        # 改訂(B1): fix_origin_edge のとき E0 も U ターン・同調の判断に入れない
        if current_edgeID in PRE_X_SKIP_EDGES:
            continue

        if not agent_by_current_vehID.get_encounted_congestion_flg():
            agent_by_current_vehID.set_encounted_congestion_time(current_time)
            agent_by_current_vehID.set_encounted_congestion_flg(True)

        # ============================================================
        # 2. 正常性バイアス
        # ============================================================
        try:
            normalcy_decision = evaluate_route_maneuver_decision(
                current_edgeID=current_edgeID,
                vehInfo=vehInfo_by_current_vehID,
                agent=agent_by_current_vehID,
                shelter=shelter_for_current_vehID,
                shelter_list=shelter_list,
                custome_edge_list=custome_edge_list,
                apply_normalcy_threshold=True,
                debug=DEBUG_ROUTE_MANEUVER,
                logical_vehicle_id=logical_vehicle_id,
            )
        except Exception as exc:
            _mark_failed_route_change(
                logical_vehicle_id=logical_vehicle_id,
                sumo_vehicle_id=current_vehID,
                decision_time=current_time,
                reason="normalcy",
                from_edge_id=current_edgeID,
                target_shelter_id="",
                route_before=_safe_get_route(current_vehID),
                failure_reason=f"route evaluation failed: {exc}",
            )
            # 正常性評価自体が失敗した場合は、同じstepで同調性へ進まない。
            continue

        agent_by_current_vehID.set_route_congestion_info_obtained_time(
            current_time
        )
        agent_by_current_vehID.set_route_congestion_info_obtained_flg(True)

        if normalcy_decision.approved:
            route_change_state_by_logical_vehicle_id[
                logical_vehicle_id
            ] = RouteChangeState.DECIDED

            if current_edgeID in ROUTE_CHANGE_PROHIBITED_EDGES:
                candidate = normalcy_decision.best_candidate
                _mark_failed_route_change(
                    logical_vehicle_id=logical_vehicle_id,
                    sumo_vehicle_id=current_vehID,
                    decision_time=current_time,
                    reason="normalcy",
                    change_type=(
                        "uturn"
                        if candidate and candidate.maneuver_type == "uturn"
                        else "route_change"
                    ),
                    from_edge_id=(
                        candidate.from_edge_id if candidate else current_edgeID
                    ),
                    target_shelter_id=(
                        candidate.shelter_id if candidate else ""
                    ),
                    route_before=_safe_get_route(current_vehID),
                    failure_reason="route change prohibited on current edge",
                )
                continue

            NEW_VEHICLE_COUNT, _ = _execute_route_maneuver_decision(
                current_vehID=current_vehID,
                logical_vehicle_id=logical_vehicle_id,
                current_edgeID=current_edgeID,
                current_time=current_time,
                decision=normalcy_decision,
                reason="normalcy",
                vehInfo_by_current_vehID=vehInfo_by_current_vehID,
                agent_by_current_vehID=agent_by_current_vehID,
                current_new_vehicle_count=NEW_VEHICLE_COUNT,
            )
            # 正常性条件成立後の実行失敗を、同じstepで同調性へ
            # フォールバックしない。
            continue

        route_change_state_by_logical_vehicle_id[
            logical_vehicle_id
        ] = RouteChangeState.EVALUATED_NO_CHANGE

        # ============================================================
        # 3. 同調性バイアス
        #    正常性の個人閾値を超えなかった場合のみ評価する。
        # ============================================================
        if current_edgeID in ROUTE_CHANGE_PROHIBITED_EDGES:
            continue
        # v3(B):同調による変更は論理車両ごとに 1 回(成功したら以後は抽選しない)
        if _PJ is not None and not _PJ.majority_allowed(logical_vehicle_id):
            continue

        already_observed_event_ids = (
            observed_route_change_event_ids_by_logical_vehicle_id[
                logical_vehicle_id
            ]
        )

        observation = count_rc_around_vehicles(
            agent=agent_by_current_vehID,
            vehInfo=vehInfo_by_current_vehID,
            agent_list=agent_list,
            candidate_action="rc",
            agent_by_vehID_dict=agent_by_vehID_dict,
            custome_edge_list=custome_edge_list,
            current_edgeID=current_edgeID,
            current_time=current_time,
            p_follow=P_FOLLOW,
            logical_vehicle_id_by_sumo_vehicle_id=(
                logical_vehicle_id_by_sumo_vehicle_id
            ),
            latest_successful_route_change_event_by_logical_vehicle_id=(
                latest_successful_route_change_event_by_logical_vehicle_id
            ),
            already_observed_event_ids=already_observed_event_ids,
            event_weights=MAJORITY_EVENT_WEIGHTS,
            observation_window=MAJORITY_OBSERVATION_WINDOW,
            distance_threshold=50.0,
            step_cache=step_cache,
        )

        if not observation.new_events:
            continue

        new_event_ids = tuple(observation.new_event_ids)
        # 同じ観測イベントで10秒ごとに再抽選しない。
        already_observed_event_ids.update(new_event_ids)
        majority_bias_evaluation_count_by_logical_vehicle_id[
            logical_vehicle_id
        ] += 1

        follow_random_value = random.random()
        should_follow = (
            follow_random_value < observation.effective_probability
        )
        # 改訂(§9.3):同調の抽選を記録する(従わなかった場合も)
        majority_log_extra = {
            "n_rc": observation.rc_change_count,
            "n_uturn": observation.uturn_change_count,
            "n_eff": observation.effective_observation_count,
            "p_eff": observation.effective_probability,
            "random": follow_random_value,
            "follow_mode": "best_maneuver",
        }
        if _REV.log_decisions:
            _log_decision({
                "kind": "majority_draw", "veh": logical_vehicle_id, "edge": current_edgeID,
                **_ttl_log_extra(vehInfo_by_current_vehID),
                "theta": float(agent_by_current_vehID.get_route_change_threshold()),
                **majority_log_extra, "follow": bool(should_follow),
            })
        if not should_follow:
            majority_bias_rejection_count_by_logical_vehicle_id[
                logical_vehicle_id
            ] += 1
            continue

        route_change_state_by_logical_vehicle_id[
            logical_vehicle_id
        ] = RouteChangeState.DECIDED

        try:
            majority_decision = evaluate_route_maneuver_decision(
                current_edgeID=current_edgeID,
                vehInfo=vehInfo_by_current_vehID,
                agent=agent_by_current_vehID,
                shelter=shelter_for_current_vehID,
                shelter_list=shelter_list,
                custome_edge_list=custome_edge_list,
                apply_normalcy_threshold=False,
                debug=DEBUG_ROUTE_MANEUVER,
                logical_vehicle_id=logical_vehicle_id,
                log_extra=majority_log_extra,
            )
        except Exception as exc:
            _mark_failed_route_change(
                logical_vehicle_id=logical_vehicle_id,
                sumo_vehicle_id=current_vehID,
                decision_time=current_time,
                reason="majority",
                from_edge_id=current_edgeID,
                target_shelter_id="",
                route_before=_safe_get_route(current_vehID),
                failure_reason=f"majority route evaluation failed: {exc}",
                observed_event_ids=new_event_ids,
                follow_random_value=follow_random_value,
            )
            continue

        if not majority_decision.approved:
            _mark_failed_route_change(
                logical_vehicle_id=logical_vehicle_id,
                sumo_vehicle_id=current_vehID,
                decision_time=current_time,
                reason="majority",
                from_edge_id=current_edgeID,
                target_shelter_id="",
                route_before=_safe_get_route(current_vehID),
                failure_reason=(
                    "nonpositive gain"
                    if majority_decision.has_candidate and _REV.majority_require_positive_gain
                    else "no executable route-change maneuver"
                ),
                observed_event_ids=new_event_ids,
                follow_random_value=follow_random_value,
            )
            continue

        NEW_VEHICLE_COUNT, _ = _execute_route_maneuver_decision(
            current_vehID=current_vehID,
            logical_vehicle_id=logical_vehicle_id,
            current_edgeID=current_edgeID,
            current_time=current_time,
            decision=majority_decision,
            reason="majority",
            vehInfo_by_current_vehID=vehInfo_by_current_vehID,
            agent_by_current_vehID=agent_by_current_vehID,
            current_new_vehicle_count=NEW_VEHICLE_COUNT,
            observed_event_ids=new_event_ids,
            follow_random_value=follow_random_value,
        )

    # SHELTER: 避難地の混雑率を計算する
    calculate_avg_evac_time_by_route(shelter_list=shelter_list, current_time=current_time)
    if len(shelter_list) >= 2:
        merge_route_info_within_shelters(shelter_list[0], shelter_list[1])
    merge_arrival_vehs_of_shelter(shelter_list=shelter_list)
    for shelter in shelter_list:
        shelter.update_congestion_rate()

    _assert_route_change_consistency()

def get_base_shelter_id(shelterID: str) -> str:
    """
    ShelterA_1 -> ShelterA
    ShelterA_2 -> ShelterA
    ShelterB_1 -> ShelterB
    ShelterA   -> ShelterA
    """
    parts = shelterID.rsplit("_", 1)

    if len(parts) == 2 and parts[1].isdigit():
        return parts[0]

    return shelterID


def has_multiple_shelters(edgeID_by_shelterID: dict[str, str]) -> bool:
    """
    避難地が2種類以上ある場合 True を返す。
    ShelterA_1 と ShelterA_2 は同じ ShelterA とみなす。
    """
    base_shelter_ids = set()

    for shelterID in edgeID_by_shelterID.keys():
        base_shelter_ids.add(get_base_shelter_id(shelterID))

    return len(base_shelter_ids) >= 2

def extract_category(vehID):
    if "ShelterA_1" in vehID:
        return "A1"
    elif "ShelterA_2" in vehID:
        return "A2"
    elif "ShelterB_1" in vehID:
        return "B1"
    elif "ShelterB_2" in vehID:
        return "B2"
    else:
        return "UNKNOWN"

def get_options():
    optParser = optparse.OptionParser()
    optParser.add_option(
                            "--nogui", action="store_true",
                            default=False, 
                            help="run the commandline version of sumo"
                            )
    options = optParser.parse_args()[0]
    return options

import sys as _sys
if _sys.version_info >= (3, 11):
    import tomllib as _toml_loader
else:
    try:
        import tomli as _toml_loader
    except ImportError as e:
        raise ImportError("Python 3.10以下では `pip install tomli` が必要です。") from e

def load_toml(path: Path) -> dict:
    with path.open("rb") as f:
        return _toml_loader.load(f)

def _req(cfg: dict, key: str, typ=float):
    if key not in cfg:
        raise KeyError(f"Config missing required key: '{key}'")
    return typ(cfg[key])

def parse_runner_args(argv=None):
    parser = argparse.ArgumentParser(
        description="runner_simulator using TOML config",
        add_help=False  # get_options() と競合しないように独自help無効化
    )
    parser.add_argument("--config", required=True, help="Path to TOML config file")
    parser.add_argument("--nogui", action="store_true", help="Run SUMO without GUI")
    parser.add_argument("--early-rate", type=float, help="Override early_rate value from TOML")

    # argvを明示的に渡す（Noneならsys.argv[1:]）
    args, remaining = parser.parse_known_args(argv)
    return args, remaining

if __name__ == "__main__":
    # python3 -m scenarios.dicomo2026.map_one.simulation.runner_simulator --nogui scenarios/its105/configs/config_scenario_1.toml 0.5 1.0
    toml_path = sys.argv[2]
    early_rate:float= float(sys.argv[3]) 
    v2v_capable_vehicle_rate:float=float(sys.argv[4])

    options = get_options()
    if options.nogui:
        sumoBinary = checkBinary('sumo')
    else:
        sumoBinary = checkBinary('sumo-gui')
    cfg = load_toml(Path(toml_path))

    # 実行ごとに異なる32bitのseedを生成する。
    # 固定ではないが、出力されたseedを再設定すれば結果を再現できる。
    # 改訂(B4): seed が指定されたときはそれを使う(未指定は元の動作)。
    RANDOM_SEED: int = (
        secrets.randbits(31) if _REV.seed is None else int(_REV.seed)
    )
    print(
        "[RUN_CONFIG]",
        "layout=1-1-4",
        f"config={toml_path}",
        f"seed={RANDOM_SEED}",
        f"seed_from_option={_REV.seed is not None}",
        f"fix_origin_edge={_REV.fix_origin_edge}",
        f"fix_pre_x_alternatives={_REV.fix_pre_x_alternatives}",
        f"fix_alternative_from_table={_REV.fix_alternative_from_table}",
        f"travel_time_offset={_REV.travel_time_offset}",
        f"vehicle_max_speed={_REV.vehicle_max_speed}",
        f"free_flow_speed={_REV.free_flow_speed}",
        f"avg_window_s={_REV.avg_window_s}",
        f"avg_window_min_samples={_REV.avg_window_min_samples}",
        f"theta_truncate_min={_REV.theta_truncate_min}",
        f"communication_mode={_REV.communication_mode}",
        f"end_simulation_time={END_SIMULATION_TIME}",
        f"save_raw={_REV.save_raw}",
        f"log_sections={_REV.log_sections}",
        f"log_decisions={_REV.log_decisions}",
        f"log_information={_REV.log_information}",
        f"tcur_speed_mode={_REV.tcur_speed_mode}",
        f"tcur_speed_window_s={_REV.tcur_speed_window_s}",
        f"tcur_speed_min_history_s={_REV.tcur_speed_min_history_s}",
        f"tcur_min_speed={_REV.tcur_min_speed}",
        f"tcur_speed_since_x={_REV.tcur_speed_since_x}",
        f"tcur_speed_since_signal={_REV.tcur_speed_since_signal}",
        f"majority_follow_mode={_REV.majority_follow_mode}(1-1-4 は常に best_maneuver 相当)",
        f"majority_require_positive_gain={_REV.majority_require_positive_gain}",
        f"tls_layout={_REV.tls_layout}",
        f"tls_green_s={_REV.tls_green_s}",
        f"tls_yellow_s={_REV.tls_yellow_s}",
        f"fix_forward_target_update={_REV.fix_forward_target_update}",
        f"route_change_policy={_REV.route_change_policy}",
        f"route_info_ttl_s={_REV.route_info_ttl_s}",
        f"tls_x_phase={_REV.tls_x_phase}",
        f"depart_interval_s={_REV.depart_interval_s}",
        f"initial_route_b_share={_REV.initial_route_b_share}",
        f"initial_alt_share={_REV.initial_alt_share}",
        f"require_table_for_candidates={_REV.require_table_for_candidates}",
        f"tcur_signal_wait={_REV.tcur_signal_wait}",
        f"sumo_cfg={SUMO_CFG.name}",
    )

    random.seed(RANDOM_SEED)
    np.random.seed(RANDOM_SEED)


    COMM_RANGE: float = _req(cfg, "comm_range", float)
    NUM_VEHICLES: int = _req(cfg, "num_vehicles", int)
    VEHICLE_INTERVAL: float = _req(cfg, "vehicle_interval", float)
    CHICE_SHORTEST_ROUTE_RATE: float = _req(cfg, "choice_shortest_route_rate", float)
    ACTIVE_ROUTE_CHANGE_THRESHOLD_CENTER: float = _req(cfg, "active_route_change_threshold_center", float)
    ACTIVE_ROUTE_CHANGE_THRESHOLD_SPREAD: float = _req(cfg, "active_route_change_threshold_spread", float)
    CAUTIOUS_ROUTE_CHANGE_THRESHOLD_CENTER: float = _req(cfg, "cautious_route_change_threshold_center", float)
    CAUTIOUS_ROUTE_CHANGE_THRESHOLD_SPREAD: float = _req(cfg, "cautious_route_change_threshold_spread", float)
    NORMALCY_VALUE_ABOUT_ROUTE_CHANGE_CENTER: float = _req(cfg, "normalcy_value_about_route_change_center", float)
    NORMALCY_VALUE_ABOUT_ROUTE_CHANGE_SPREAD: float = _req(cfg, "normalcy_value_about_route_change_spread", float)
    ACTIVE_WRONG_WAY_DRIVING_THRESHOLD_CENTER: float = _req(cfg, "active_wrong_way_driving_threshold_center", float)
    ACTIVE_WRONG_WAY_DRIVING_THRESHOLD_SPREAD: float = _req(cfg, "active_wrong_way_driving_threshold_spread", float)
    CAUTIOUS_WRONG_WAY_DRIVING_THRESHOLD_CENTER: float = _req(cfg, "cautious_wrong_way_driving_threshold_center", float)
    CAUTIOUS_WRONG_WAY_DRIVING_THRESHOLD_SPREAD: float = _req(cfg, "cautious_wrong_way_driving_threshold_spread", float)
    ACTIVE_VEHICLE_ABANDANTMENT_THRESHOLD_CENTER: float = _req(cfg, "active_vehicle_abandantment_threshold_center", float)
    ACTIVE_VEHICLE_ABANDANTMENT_TTHRESHOLD_SPREAD: float = _req(cfg, "active_vehicle_abandantment_threshold_spread", float)
    CAUTIOUS_VEHICLE_ABANDANTMENT_TTHRESHOLD_CENTER: float = _req(cfg, "cautious_vehicle_abandantment_threshold_center", float)
    CAUTIOUS_VEHICLE_ABANDANTMENT_TTHRESHOLD_SPREAD: float = _req(cfg, "cautious_vehicle_abandantment_threshold_spread", float)

    MIN_MOTIVATION_START: float = _req(cfg, "min_motivation_start", float)
    MIN_MOTIVATION_END: float = _req(cfg, "min_motivation_end", float)
    ACTIVE_NORMALCY_VALUE_ABOUT_TSUNAMI_PRECURSOR_INFO_CENTER: float = _req(cfg, "active_normalcy_value_about_tsunami_precursor_info_center", float)
    ACTIVE_NORMALCY_VALUE_ABOUT_TSUNAMI_PRECURSOR_INFO_SPREAD: float = _req(cfg, "active_normalcy_value_about_tsunami_precursor_info_spread", float)
    CAUTIOUS_NORMALCY_VALUE_ABOUT_TSUNAMI_PRECURSOR_INFO_CENTER: float = _req(cfg, "cautious_normalcy_value_about_tsunami_precursor_info_center", float)
    CAUTIOUS_NORMALCY_VALUE_ABOUT_TSUNAMI_PRECURSOR_INFO_SPREAD: float = _req(cfg, "cautious_normalcy_value_about_tsunami_precursor_info_spread", float)
    ACTIVE_NORMALCY_VALUE_ABOUT_ROUTE_CONGESTION_INFO_CENTER: float = _req(cfg, "active_normalcy_value_about_route_congestion_info_center", float)
    ACTIVE_NORMALCY_VALUE_ABOUT_ROUTE_CONGESTION_INFO_SPREAD: float = _req(cfg, "active_normalcy_value_about_route_congestion_info_spread", float)
    CAUTIOUS_NORMALCY_VALUE_ABOUT_ROUTE_CONGESTION_INFO_CENTER: float = _req(cfg, "cautious_normalcy_value_about_route_congestion_info_center", float)
    CAUTIOUS_NORMALCY_VALUE_ABOUT_ROUTE_CONGESTION_INFO_SPREAD: float = _req(cfg, "cautious_normalcy_value_about_route_congestion_info_spread", float)
    ACTIVE_NORMALCY_VALUE_ABOUT_SHELTER_FULL_INFO_CENTER: float = _req(cfg, "active_normalcy_value_about_shelter_full_info_center", float)
    ACTIVE_NORMALCY_VALUE_ABOUT_SHELTER_FULL_INFO_SPREAD: float = _req(cfg, "active_normalcy_value_about_shelter_full_info_spread", float)
    CAUTIOUS_NORMALCY_VALUE_ABOUT_SHELTER_FULL_INFO_CENTER: float = _req(cfg, "cautious_normalcy_value_about_shelter_full_info_center", float)
    CAUTIOUS_NORMALCY_VALUE_ABOUT_SHELTER_FULL_INFO_SPREAD: float = _req(cfg, "cautious_normalcy_value_about_shelter_full_info_spread", float)
    ACTIVE_MAJORITY_INCREASE_VALUE_CENTER: float = _req(cfg, "active_majority_increase_value_center", float)
    ACTIVE_MAJORITY_INCREASE_VALUE_SPREAD: float = _req(cfg, "active_majority_increase_value_spread", float)
    CAUTIOUS_MAJORITY_INCREASE_VALUE_CENTER: float = _req(cfg, "cautious_majority_increase_value_center", float)
    CAUTIOUS_MAJORITY_INCREASE_VALUE_SPREAD: float = _req(cfg, "cautious_majority_increase_value_spread", float)
    ACTIVE_MAJORITY_DECREASE_VALUE_CENTER: float = _req(cfg, "active_majority_decrease_value_center", float)
    ACTIVE_MAJORITY_DECREASE_VALUE_SPREAD: float = _req(cfg, "active_majority_decrease_value_spread", float)
    CAUTIOUS_MAJORITY_DECREASE_VALUE_CENTER: float = _req(cfg, "cautious_majority_decrease_value_center", float)
    CAUTIOUS_MAJORITY_DECREASE_VALUE_SPREAD: float = _req(cfg, "cautious_majority_decrease_value_spread", float)
    ACTIVE_SHELTER_OCCUPANCY_RATE_THRESHOLD_START: float = _req(cfg, "active_shelter_occupancy_rate_threshold_start", float)
    ACTIVE_SHELTER_OCCUPANCY_RATE_THRESHOLD_END: float = _req(cfg, "active_shelter_occupancy_rate_threshold_end", float)
    CAUTIOUS_SHELTER_OCCUPANCY_RATE_THRESHOLD_START: float = _req(cfg, "cautious_shelter_occupancy_rate_threshold_start", float)
    CAUTIOUS_SHELTER_OCCUPANCY_RATE_THRESHOLD_END: float = _req(cfg, "cautious_shelter_occupancy_rate_threshold_end", float)
    SHELTER_CAPACITY_THRESHOLD: float = _req(cfg, "shelter_capacity_threshold", float)
    TSUNAMI_SIGN_START_TIME: float = _req(cfg, "tsunami_sign_start_time", float)
    TSUNAMI_SIGN_END_TIME: float = _req(cfg, "tsunami_sign_end_time", float)
    DRIVER_VISIBILITY_DISTANCE: float = _req(cfg, "driver_visibility_distance", float)
    ALPHA: float = _req(cfg, "alpha", float)
    P_FOLLOW: float = _req(cfg, "p_follow", float)

    traci.start(
                [sumoBinary,
                    "-c", str(SUMO_CFG),
                    "--tripinfo-output", "tripinfo.xml",
                    # "--tls.all-off", "true" ,
                    "--time-to-teleport", "1000",
                    "--seed", str(RANDOM_SEED),
                ],
                # traceFile="traci_log.txt",
                # traceGetters=False,

                )
    # 改訂(§11):信号を X・Y・Z だけにした net の秒数を設定する
    if _REV.tls_layout == "paper_xyz":
        from evacsim.sim.paper_tls import apply_paper_tls
        apply_paper_tls(PAPER_TLS_IDS, _REV.tls_green_s, _REV.tls_yellow_s)
        if _REV.tls_x_phase != "e20_with_a":
            _x_logic = [lg for lg in traci.trafficlight.getAllProgramLogics("918333600")
                        if lg.programID == traci.trafficlight.getProgram("918333600")][0]
            print(f"[RUN_CONFIG_NOTE] tls_x_phase={_REV.tls_x_phase} x_states="
                  + ",".join(ph.state for ph in _x_logic.phases))
    # 改訂: 車両の最高速度(原稿 Table 1)。全車両が DEFAULT_VEHTYPE で生成される
    if _REV.vehicle_max_speed is not None:
        traci.vehicletype.setMaxSpeed("DEFAULT_VEHTYPE", float(_REV.vehicle_max_speed))
        print(f"[RUN_CONFIG_NOTE] DEFAULT_VEHTYPE maxSpeed={traci.vehicletype.getMaxSpeed('DEFAULT_VEHTYPE')}")

    # 避難地の情報をもとに、Shelter一覧を生成
    shelter_capacity_by_ID:dict = {"ShelterA_1": 200, "ShelterA_2": 200}
    # モジュール共通の対応表を利用する。
    # 経路変更時のparkingArea逆引きと、初期化時の避難所対応を一致させる。
    edgeID_by_shelterID = dict(EDGE_ID_BY_SHELTER_ID)
    shelter_choice_prob_list = [CHICE_SHORTEST_ROUTE_RATE, 0.1]
    for shelterID, near_edgeID in edgeID_by_shelterID.items():
        shelter_list:list[Shelter] = init_shelter(
                                                    shelterID=shelterID, 
                                                    shelter_capacity_by_ID=shelter_capacity_by_ID, 
                                                    near_edgeID=near_edgeID, 
                                                    shelter_list=shelter_list
                                                    )
        
    custome_edge_list:list = init_custome_edge()
    vehicle_start_edges:list = get_vehicle_start_edges(custome_edge_list=custome_edge_list)
    vehicle_end_edges:list = get_vehicle_end_edges(custome_edge_list=custome_edge_list)
    # 車両の開始エッジと終了エッジの組み合わせを辞書にする
    get_vehicle_end_list_by_start_edge_dict(vehicle_start_edges=vehicle_start_edges, vehicle_end_edges=vehicle_end_edges)
    # 全経路で総当たりをし、通行可能経路を取得しておく。
    import_connected_edges_from_json(file_path=str(DATA_DIR / "all_edgeIDs.json"))
    nearest_end_edgeID_by_start_edgeID_dict:dict = import_start_end_edgeIDs_from_json(file_path=str(DATA_DIR / "start_end_edgeIDs_ishinomaki_one_four_one.json"))
    all_route_edgeID_list_by_routeID:dict = convert_routefile_to_routes_by_id(file_path=str(DATA_DIR / "ishinomaki_one_four_one.rou.xml"))
    routeID_list = list(all_route_edgeID_list_by_routeID.keys())

    for start_end_edges, edges_list in all_route_edgeID_list_by_routeID.items():
        max_route_num = 0
        start_edgeIDs, end_edgeID, routeIndex = start_end_edges.split("_")
        max_route_num = max(max_route_num, int(routeIndex))
    route_prob_list = [0.3, 0.7]
    # route_prob_list = utilities.generate_route_prob_list(max_route_num)
    each_vehnum_to_shelter = int(NUM_VEHICLES / len(nearest_end_edgeID_by_start_edgeID_dict))

    mapping = nearest_end_edgeID_by_start_edgeID_dict

    # 開始エッジごとの目的地確率
    # mapping["E0"] = ["E16", "E13"] の順番に対応
    probabilities_by_start_edge = {
        "E0": [1-CHICE_SHORTEST_ROUTE_RATE, CHICE_SHORTEST_ROUTE_RATE],
    }
    # 改訂 v3(12/14):最初に避難所 B へ向かう割合(未指定なら設定ファイルの値。乱数の使い方は同じ)
    if _REV.initial_route_b_share is not None:
        probabilities_by_start_edge["E0"] = [1.0 - _REV.initial_route_b_share, _REV.initial_route_b_share]

    # 開始エッジごとの生成台数
    vehicle_count_by_start_edge = {
        "E0": NUM_VEHICLES,
    }

    vehID_list = []

    start_interval = 4.0
    end_interval = 3.0

    for start_edgeID, end_edgeID_list in mapping.items():
        assigned_vehicle_num = vehicle_count_by_start_edge.get(start_edgeID, 0)

        if assigned_vehicle_num <= 0:
            print(f"No vehicles generated from start_edgeID={start_edgeID}")
            continue
        if len(end_edgeID_list) == 0:
            raise ValueError(f"end_edgeID_list is empty for start_edgeID={start_edgeID}")
        probabilities = probabilities_by_start_edge.get(
            start_edgeID,
            [1.0 / len(end_edgeID_list)] * len(end_edgeID_list)
        )

        if len(probabilities) != len(end_edgeID_list):
            raise ValueError(
                f"Probability length mismatch for {start_edgeID}: "
                f"len(probabilities)={len(probabilities)} vs "
                f"len(end_edgeID_list)={len(end_edgeID_list)}. "
                f"end_edgeID_list={end_edgeID_list}, probabilities={probabilities}"
            )

        prob_sum = sum(probabilities)
        if prob_sum <= 0:
            raise ValueError(
                f"Invalid probabilities for start_edgeID={start_edgeID}: "
                f"{probabilities}"
            )

        probabilities = [p / prob_sum for p in probabilities]

        vehicle_intervals = np.linspace(
            start_interval,
            end_interval,
            num=int(assigned_vehicle_num)
        )
        # 改訂 v3(12/14):出発間隔を一定にする(未指定なら元の 4.0 → 3.0 s の直線)
        if _REV.depart_interval_s is not None:
            vehicle_intervals = np.full(int(assigned_vehicle_num), float(_REV.depart_interval_s))

        DEPART_TIME = 0.0

        # 改訂 v3g(12/18):initial_alt_share のとき、初期経路を routeID で明示し台数を固定する
        initial_route_ids = None
        if _REV.initial_alt_share is not None:
            initial_route_ids = _rev.initial_route_sequence(
                "1-1-4", _REV.initial_alt_share, int(assigned_vehicle_num), _REV.seed)
            print(f"[INITIAL_ROUTES] {_rev.initial_route_counts('1-1-4', _REV.initial_alt_share, int(assigned_vehicle_num))}")

        for vehicle_index in range(int(assigned_vehicle_num)):
            if initial_route_ids is not None:
                initial_route_edges = list(traci.route.getEdges(initial_route_ids[vehicle_index]))
                selected_end_edgeID = initial_route_edges[-1]
                target_shelterID = find_shelterID_by_edgeID_by_shelterID(
                    edgeID=selected_end_edgeID,
                    edgeID_by_shelterID=edgeID_by_shelterID
                )
                if target_shelterID is None:
                    raise ValueError(f"No shelter for initial route {initial_route_ids[vehicle_index]}")
                VEHICLE_NUM, ROUTE_NUM, vehID_list_by_shelter, DEPART_TIME = \
                    generate_init_vehID_with_route_edges(
                        from_edgeID=start_edgeID,
                        to_edgeID=selected_end_edgeID,
                        shelterID=target_shelterID,
                        generate_interval=float(vehicle_intervals[vehicle_index]),
                        generate_route_count=ROUTE_NUM,
                        generate_veh_count=VEHICLE_NUM,
                        depart_time=DEPART_TIME,
                        route_edges=initial_route_edges,
                    )
                vehID_list.extend(vehID_list_by_shelter)
                continue

            selected_end_edgeID = choose_edge_by_probability(
                edgeID_list=end_edgeID_list,
                probabilities=probabilities
            )

            target_shelterID = find_shelterID_by_edgeID_by_shelterID(
                edgeID=selected_end_edgeID,
                edgeID_by_shelterID=edgeID_by_shelterID
            )

            if target_shelterID is None:
                raise ValueError(
                    f"No shelter found for selected_end_edgeID={selected_end_edgeID}. "
                    f"edgeID_by_shelterID={edgeID_by_shelterID}"
                )
            VEHICLE_NUM, ROUTE_NUM, vehID_list_by_shelter, DEPART_TIME = \
                generate_simple_init_vehID(
                    from_edgeID=start_edgeID,
                    to_edgeID=selected_end_edgeID,
                    shelterID=target_shelterID,
                    generate_interval=float(vehicle_intervals[vehicle_index]),
                    generate_route_count=ROUTE_NUM,
                    generate_veh_count=VEHICLE_NUM,
                    depart_time=DEPART_TIME
                )

            vehID_list.extend(vehID_list_by_shelter)

    # カテゴリのカウント
    counter = Counter(extract_category(v) for v in vehID_list)

    # 合計と割合を表示
    total = sum(counter.values())
    print("出現数:", dict(counter))
    print("割合:")
    print(f"  Total: {total}")
    for cat in ["A1", "A2", "B1", "B2"]:
        count = counter.get(cat, 0)
        print(f"  {cat}: {count} ({count / total:.2%})")
    # 車両情報の初期化
    # ここで調整がいる
    vehInfo_list:list[VehicleInfo] = init_vehicleInfo_list_base(vehIDs=vehID_list, shelter_list=shelter_list, v2v_capable_vehicle_rate=v2v_capable_vehicle_rate) 

    # Agentの初期化
    # 乗り捨てに関する初期化
    agent_list: list[Agent] = init_agent_list(
        vehIDs=vehID_list,
        edgeID_by_shelterID=edgeID_by_shelterID,
        ATTR_RATE=early_rate,

        ACTIVE_ROUTE_CHANGE_THRESHOLD_CENTER=ACTIVE_ROUTE_CHANGE_THRESHOLD_CENTER,
        ACTIVE_ROUTE_CHANGE_THRESHOLD_SPREAD=ACTIVE_ROUTE_CHANGE_THRESHOLD_SPREAD,
        CAUTIOUS_ROUTE_CHANGE_THRESHOLD_CENTER=CAUTIOUS_ROUTE_CHANGE_THRESHOLD_CENTER,
        CAUTIOUS_ROUTE_CHANGE_THRESHOLD_SPREAD=CAUTIOUS_ROUTE_CHANGE_THRESHOLD_SPREAD,

        NORMALCY_VALUE_ABOUT_ROUTE_CHANGE_CENTER=NORMALCY_VALUE_ABOUT_ROUTE_CHANGE_CENTER,
        NORMALCY_VALUE_ABOUT_ROUTE_CHANGE_SPREAD=NORMALCY_VALUE_ABOUT_ROUTE_CHANGE_SPREAD,

        ACTIVE_WRONG_WAY_DRIVING_THRESHOLD_CENTER=ACTIVE_WRONG_WAY_DRIVING_THRESHOLD_CENTER,
        ACTIVE_WRONG_WAY_DRIVING_THRESHOLD_SPREAD=ACTIVE_WRONG_WAY_DRIVING_THRESHOLD_SPREAD,
        CAUTIOUS_WRONG_WAY_DRIVING_THRESHOLD_CENTER=CAUTIOUS_WRONG_WAY_DRIVING_THRESHOLD_CENTER,
        CAUTIOUS_WRONG_WAY_DRIVING_THRESHOLD_SPREAD=CAUTIOUS_WRONG_WAY_DRIVING_THRESHOLD_SPREAD,

        ACTIVE_VEHICLE_ABANDANTMENT_THRESHOLD_CENTER=ACTIVE_VEHICLE_ABANDANTMENT_THRESHOLD_CENTER,
        ACTIVE_VEHICLE_ABANDANTMENT_TTHRESHOLD_SPREAD=ACTIVE_VEHICLE_ABANDANTMENT_TTHRESHOLD_SPREAD,
        CAUTIOUS_VEHICLE_ABANDANTMENT_TTHRESHOLD_CENTER=CAUTIOUS_VEHICLE_ABANDANTMENT_TTHRESHOLD_CENTER,
        CAUTIOUS_VEHICLE_ABANDANTMENT_TTHRESHOLD_SPREAD=CAUTIOUS_VEHICLE_ABANDANTMENT_TTHRESHOLD_SPREAD,

        MIN_MOTIVATION_START=MIN_MOTIVATION_START,
        MIN_MOTIVATION_END=MIN_MOTIVATION_END,

        ACTIVE_NORMALCY_VALUE_ABOUT_TSUNAMI_PRECURSOR_INFO_CENTER=ACTIVE_NORMALCY_VALUE_ABOUT_TSUNAMI_PRECURSOR_INFO_CENTER,
        ACTIVE_NORMALCY_VALUE_ABOUT_TSUNAMI_PRECURSOR_INFO_SPREAD=ACTIVE_NORMALCY_VALUE_ABOUT_TSUNAMI_PRECURSOR_INFO_SPREAD,
        CAUTIOUS_NORMALCY_VALUE_ABOUT_TSUNAMI_PRECURSOR_INFO_CENTER=CAUTIOUS_NORMALCY_VALUE_ABOUT_TSUNAMI_PRECURSOR_INFO_CENTER,
        CAUTIOUS_NORMALCY_VALUE_ABOUT_TSUNAMI_PRECURSOR_INFO_SPREAD=CAUTIOUS_NORMALCY_VALUE_ABOUT_TSUNAMI_PRECURSOR_INFO_SPREAD,

        ACTIVE_NORMALCY_VALUE_ABOUT_ROUTE_CONGESTION_INFO_CENTER=ACTIVE_NORMALCY_VALUE_ABOUT_ROUTE_CONGESTION_INFO_CENTER,
        ACTIVE_NORMALCY_VALUE_ABOUT_ROUTE_CONGESTION_INFO_SPREAD=ACTIVE_NORMALCY_VALUE_ABOUT_ROUTE_CONGESTION_INFO_SPREAD,
        CAUTIOUS_NORMALCY_VALUE_ABOUT_ROUTE_CONGESTION_INFO_CENTER=CAUTIOUS_NORMALCY_VALUE_ABOUT_ROUTE_CONGESTION_INFO_CENTER,
        CAUTIOUS_NORMALCY_VALUE_ABOUT_ROUTE_CONGESTION_INFO_SPREAD=CAUTIOUS_NORMALCY_VALUE_ABOUT_ROUTE_CONGESTION_INFO_SPREAD,

        ACTIVE_NORMALCY_VALUE_ABOUT_SHELTER_FULL_INFO_CENTER=ACTIVE_NORMALCY_VALUE_ABOUT_SHELTER_FULL_INFO_CENTER,
        ACTIVE_NORMALCY_VALUE_ABOUT_SHELTER_FULL_INFO_SPREAD=ACTIVE_NORMALCY_VALUE_ABOUT_SHELTER_FULL_INFO_SPREAD,
        CAUTIOUS_NORMALCY_VALUE_ABOUT_SHELTER_FULL_INFO_CENTER=CAUTIOUS_NORMALCY_VALUE_ABOUT_SHELTER_FULL_INFO_CENTER,
        CAUTIOUS_NORMALCY_VALUE_ABOUT_SHELTER_FULL_INFO_SPREAD=CAUTIOUS_NORMALCY_VALUE_ABOUT_SHELTER_FULL_INFO_SPREAD,

        ACTIVE_MAJORITY_INCREASE_VALUE_CENTER=ACTIVE_MAJORITY_INCREASE_VALUE_CENTER,
        ACTIVE_MAJORITY_INCREASE_VALUE_SPREAD=ACTIVE_MAJORITY_INCREASE_VALUE_SPREAD,
        CAUTIOUS_MAJORITY_INCREASE_VALUE_CENTER=CAUTIOUS_MAJORITY_INCREASE_VALUE_CENTER,
        CAUTIOUS_MAJORITY_INCREASE_VALUE_SPREAD=CAUTIOUS_MAJORITY_INCREASE_VALUE_SPREAD,

        ACTIVE_MAJORITY_DECREASE_VALUE_CENTER=ACTIVE_MAJORITY_DECREASE_VALUE_CENTER,
        ACTIVE_MAJORITY_DECREASE_VALUE_SPREAD=ACTIVE_MAJORITY_DECREASE_VALUE_SPREAD,
        CAUTIOUS_MAJORITY_DECREASE_VALUE_CENTER=CAUTIOUS_MAJORITY_DECREASE_VALUE_CENTER,
        CAUTIOUS_MAJORITY_DECREASE_VALUE_SPREAD=CAUTIOUS_MAJORITY_DECREASE_VALUE_SPREAD,

        ACTIVE_SHELTER_OCCUPANCY_RATE_THRESHOLD_START=ACTIVE_SHELTER_OCCUPANCY_RATE_THRESHOLD_START,
        ACTIVE_SHELTER_OCCUPANCY_RATE_THRESHOLD_END=ACTIVE_SHELTER_OCCUPANCY_RATE_THRESHOLD_END,
        CAUTIOUS_SHELTER_OCCUPANCY_RATE_THRESHOLD_START=CAUTIOUS_SHELTER_OCCUPANCY_RATE_THRESHOLD_START,
        CAUTIOUS_SHELTER_OCCUPANCY_RATE_THRESHOLD_END=CAUTIOUS_SHELTER_OCCUPANCY_RATE_THRESHOLD_END,
    )

    vehInfo_by_vehID_dict = {vehInfo.get_vehID(): vehInfo for vehInfo in vehInfo_list}
    agent_by_vehID_dict = {agent.get_vehID(): agent for agent in agent_list}

    run()

    print(f"mean elapsed_time: {np.mean(elapsed_time_list)}")
    if len(arrival_time_by_vehID_dict) == NUM_VEHICLES:
        print("OK all vehs arrived ")
    else:
        print(f"NG all vehs not arrived {len(arrival_time_by_vehID_dict)}")
    check_vehicle_abandonment_count = 0

    avg_congestion_duration = 0.0
    total_congestion_duration = 0.0
    for agent in agent_list:
        agent_encounted_congestion_time = agent.get_encounted_congestion_time()
        agent_arrival_time = agent.get_arrival_time()
        total_congestion_duration += max(0.0, agent_arrival_time - agent_encounted_congestion_time) if agent_encounted_congestion_time is not None and agent_arrival_time is not None else 0.0 
        
        if agent.get_vehicle_abandoned_flg():
            check_vehicle_abandonment_count += 1
    avg_congestion_duration = total_congestion_duration / len(agent_list) if len(agent_list) > 0 else 0.0
    if avg_congestion_duration > 0:
        print(f"平均渋滞継続時間: {avg_congestion_duration:.2f}秒")
    if check_vehicle_abandonment_count == PEDESTRIAN_COUNT:
        print("OK all vehicle abandonment were detected")
    else:
        print(f"NG not all vehicle abandonment were detected {check_vehicle_abandonment_count} / {PEDESTRIAN_COUNT}")
    tmp_shelter_vehices = 0
    for shelter in shelter_list:
        print(f"{len(shelter.get_arrival_vehID_list())}")
        
    
    print("===== Simlation Result Summary =====")
    print(f"avg_congestion_duration: {avg_congestion_duration:.2f} ")
    print(f"arrival_time_by_vehID_dict:{arrival_time_by_vehID_dict}")
    print(f"vehicle_abandant_time_by_pedestrianID_dict:{vehicle_abandant_time_by_pedestrianID_dict}")
    print(f"walking_distance_by_pedestrianID_dict:{walking_distance_by_pedestrianID_dict}")
    print(f"route_change_time_by_vehID_dict:{route_change_time_by_vehID_dict}")
    print(f"pedestrian_count:{PEDESTRIAN_COUNT}")
    print(f"route_changed_vehicle_count:{ROUTE_CHANGED_VEHICLE_COUNT}")
    print(f"route_change_event_count:{ROUTE_CHANGE_EVENT_COUNT}")
    # print(f"route_change_events:{route_change_events}")
    print(f"rate_vehicle_abandonment:{VEHICLE_ABANDONMENT_SUCCESS_COUNT / VEHICLE_NUM * 100:.2f}%")
    print(f"wrong_way_driving_count:{WRONG_WAY_SUCCESS_COUNT}")
    print(f"vehicle_abandonment_count:{VEHICLE_ABANDONMENT_SUCCESS_COUNT}")
    print(f"normalcy_bias_route_change_count:{NORMALCY_BIAS_ROUTE_CHANGE_COUNT}")
    print(f"majority_bias_route_change_count:{MAJORITY_BIAS_ROUTE_CHANGE_COUNT}")
    print(f"lane_changed_vehicle_count:{LANE_CHANGED_VEHICLE_COUNT}")
    print(f"info_obtained_lanechange_count:{OBTAIN_INFO_LANE_CHANGE_COUNT}")
    print(f"elapsed_time_lanechange_count:{ELAPSED_TIME_LANE_CHANGE_COUNT}")
    print(f"majority_bias_lanechange_count:{POSITIVE_MAJORITY_BIAS_COUNT}")

    # 改訂(B5/M1): 1 回分の生データを保存する(save_raw / log_sections のときだけ)
    _rev.RAW.write(
        layout="1-1-4",
        seed=RANDOM_SEED,
        arrival_time_by_vehID=arrival_time_by_vehID_dict,
        route_change_events=route_change_events,
        logical_vehicle_id_by_sumo_vehicle_id=logical_vehicle_id_by_sumo_vehicle_id,
        counters={
            "route_changed_vehicle_count": ROUTE_CHANGED_VEHICLE_COUNT,
            "route_change_event_count": ROUTE_CHANGE_EVENT_COUNT,
            "normalcy_bias_route_change_count": NORMALCY_BIAS_ROUTE_CHANGE_COUNT,
            "majority_bias_route_change_count": MAJORITY_BIAS_ROUTE_CHANGE_COUNT,
            "shelter_full_route_change_count": ROUTE_CHANGE_COUNT_AFTER_SHELTER_CAPACITY_FULL,
            "new_vehicle_count": NEW_VEHICLE_COUNT,
        },
        num_vehicles=NUM_VEHICLES,
        extra={"end_simulation_time": END_SIMULATION_TIME, "config": str(toml_path), **_v3_raw_extra()},
    )
