"""Route-change execution and event accounting (A3, A4, B19, D9).

Ported from jip_rev scenarios/jip_rev/code/scenarios/JIP/1-1-2/simulation/runner_simulator.py
at commit 35f9c7e (functions RouteChangeEvent, _record_route_change_event, _refresh_route_change_counters,
_mark_successful_route_change, _mark_failed_route_change, _execute_set_route_edges,
_execute_generated_vehicle_route_change, _assert_route_change_consistency).

Changes for ZSN2027 (scenarios/zsn2027/CODE_ORIGIN.md):
  - module globals of the runner are held by a RouteChangeManager instance.
  - reasons: "motivation" (式1 で rc を決意) and "shelter_full" (A16 の強制変更, D9). jip_rev の
    "normalcy" / "majority" は JIP のモデル用なので使わない。
  - _execute_set_route_edges: the entrance edge → shelter mapping comes from config (jip_rev: E16/E13 fixed).
  - _execute_generated_vehicle_route_change: generate_new_veh_based_on_route_time returns the new
    vehicle ID (A4), so it is used directly instead of diffing the agent dictionaries.
  - "1 台 1 回" applies to the motivated route change only; the forced change at a full shelter (D9)
    is allowed after a motivated change (the vehicle cannot enter the full shelter).
  - the per-junction policy (_PJ) and decision logging of jip_rev are not ported (not used, D18).
"""

from __future__ import annotations

from dataclasses import asdict, dataclass
from typing import Callable, Literal

import traci

from zsn2027sim.diagnostics import dprint, note_exception
from zsn2027sim.sim.vehicle_generation import generate_new_veh_based_on_route_time

RouteChangeReason = Literal["motivation", "shelter_full"]
RouteChangeType = Literal["route_change", "uturn"]
ROUTE_CHANGE_COLOR = (60, 180, 120)


@dataclass(frozen=True)
class RouteChangeEvent:
    event_id: str
    logical_vehicle_id: str
    sumo_vehicle_id_before: str
    sumo_vehicle_id_after: str | None
    decision_time: float
    execution_time: float | None
    reason: str
    change_type: str
    from_edge_id: str
    target_shelter_id: str
    route_before: tuple
    route_after: tuple
    success: bool
    failure_reason: str | None = None
    time_gain: float | None = None
    target_before: str = ""          # v5: 変更前の避難地
    selection: str = ""              # v5: 決意による変更の選び方（table / nearest）


def _safe_get_route(vehID: str) -> tuple:
    try:
        return tuple(traci.vehicle.getRoute(vehID))
    except traci.exceptions.TraCIException:
        return tuple()


class RouteChangeManager:
    def __init__(self, *, shelter_by_entrance_edge: dict, agent_by_vehID_dict: dict,
                 vehInfo_by_vehID_dict: dict, agent_list: list, vehInfo_list: list,
                 max_motivated_changes: int = 1):
        self.shelter_by_entrance_edge = dict(shelter_by_entrance_edge)
        self.agent_by_vehID_dict = agent_by_vehID_dict
        self.vehInfo_by_vehID_dict = vehInfo_by_vehID_dict
        self.agent_list = agent_list
        self.vehInfo_list = vehInfo_list
        self.events: list[RouteChangeEvent] = []
        self.logical_vehicle_id_by_sumo_vehicle_id: dict[str, str] = {}
        self.motivated_changed_logical_ids: set[str] = set()
        self.max_motivated_changes = int(max_motivated_changes)   # 0 = 上限なし（SPEC v5 2.1 節）
        self.motivated_change_count: dict[str, int] = {}
        self.new_vehicle_count = 0

    # ---------------- identities ----------------
    def logical_id(self, sumo_vehicle_id: str) -> str:
        return self.logical_vehicle_id_by_sumo_vehicle_id.setdefault(sumo_vehicle_id, sumo_vehicle_id)

    def motivated_limit_reached(self, logical_vehicle_id: str) -> bool:
        limit = self.max_motivated_changes
        return limit > 0 and self.motivated_change_count.get(logical_vehicle_id, 0) >= limit

    def already_changed_by_motivation(self, logical_vehicle_id: str) -> bool:
        return logical_vehicle_id in self.motivated_changed_logical_ids

    # ---------------- accounting ----------------
    def _new_event_id(self, logical_vehicle_id: str, success: bool) -> str:
        return f"{logical_vehicle_id}:{'success' if success else 'failure'}:{len(self.events)}"

    def mark_success(self, *, logical_vehicle_id: str, sumo_vehicle_id_before: str,
                     sumo_vehicle_id_after: str | None, agent, decision_time: float,
                     execution_time: float, reason: RouteChangeReason, from_edge_id: str,
                     target_shelter_id: str, route_before: tuple, route_after: tuple,
                     change_type: RouteChangeType, time_gain: float | None = None,
                     target_before: str = "", selection: str = "") -> RouteChangeEvent:
        """経路変更が実際に成功した後だけ、状態・イベントを更新する（A4: 新しい Agent にも設定）。"""
        if reason == "motivation":
            if self.motivated_limit_reached(logical_vehicle_id):
                raise AssertionError(f"too many motivated route changes: {logical_vehicle_id}")
            self.motivated_changed_logical_ids.add(logical_vehicle_id)
            self.motivated_change_count[logical_vehicle_id] = self.motivated_change_count.get(logical_vehicle_id, 0) + 1

        agents = [agent]
        if sumo_vehicle_id_after:
            self.logical_vehicle_id_by_sumo_vehicle_id[sumo_vehicle_id_after] = logical_vehicle_id
            new_agent = self.agent_by_vehID_dict.get(sumo_vehicle_id_after)
            if new_agent is None:
                raise AssertionError(f"generated vehicle {sumo_vehicle_id_after} has no Agent")
            agents.append(new_agent)
        for target in agents:
            target.set_evacuation_route_changed_flg(True)
            target.set_agent_action_name("rc")
            if change_type == "uturn":
                target.set_route_change_uturn_flg(True)

        event = RouteChangeEvent(
            event_id=self._new_event_id(logical_vehicle_id, True),
            logical_vehicle_id=logical_vehicle_id,
            sumo_vehicle_id_before=sumo_vehicle_id_before,
            sumo_vehicle_id_after=sumo_vehicle_id_after,
            decision_time=decision_time,
            execution_time=execution_time,
            reason=reason,
            change_type=change_type,
            from_edge_id=from_edge_id,
            target_shelter_id=target_shelter_id,
            route_before=tuple(route_before),
            route_after=tuple(route_after),
            success=True,
            time_gain=time_gain,
            target_before=target_before,
            selection=selection,
        )
        self.events.append(event)
        return event

    def mark_failure(self, *, logical_vehicle_id: str, sumo_vehicle_id: str, decision_time: float,
                     reason: RouteChangeReason, from_edge_id: str, target_shelter_id: str,
                     route_before: tuple, failure_reason: str, change_type: RouteChangeType = "route_change",
                     time_gain: float | None = None, target_before: str = "",
                     selection: str = "") -> RouteChangeEvent:
        """失敗はイベントとして残すが、変更済みフラグ・成功数は更新しない（B19）。"""
        event = RouteChangeEvent(
            event_id=self._new_event_id(logical_vehicle_id, False),
            logical_vehicle_id=logical_vehicle_id,
            sumo_vehicle_id_before=sumo_vehicle_id,
            sumo_vehicle_id_after=None,
            decision_time=decision_time,
            execution_time=None,
            reason=reason,
            change_type=change_type,
            from_edge_id=from_edge_id,
            target_shelter_id=target_shelter_id,
            route_before=tuple(route_before),
            route_after=tuple(route_before),
            success=False,
            failure_reason=failure_reason,
            time_gain=time_gain,
            target_before=target_before,
            selection=selection,
        )
        self.events.append(event)
        return event

    def counts(self) -> dict:
        ok = [e for e in self.events if e.success]
        return {
            "route_change_events_success": len(ok),
            "route_change_events_failed": sum(1 for e in self.events if not e.success),
            "route_changed_vehicles": len({e.logical_vehicle_id for e in ok}),
            "route_change_by_motivation": sum(1 for e in ok if e.reason == "motivation"),
            "route_change_by_motivation_forward": sum(1 for e in ok if e.reason == "motivation" and e.change_type == "route_change"),
            "route_change_by_motivation_uturn": sum(1 for e in ok if e.reason == "motivation" and e.change_type == "uturn"),
            "route_change_forced_shelter_full": sum(1 for e in ok if e.reason == "shelter_full"),
            "route_change_failures_by_reason": {
                r: sum(1 for e in self.events if not e.success and e.failure_reason == r)
                for r in sorted({e.failure_reason for e in self.events if not e.success})
            },
        }

    def assert_consistency(self) -> None:
        ok = [e for e in self.events if e.success]
        motivated = {e.logical_vehicle_id for e in ok if e.reason == "motivation"}
        assert motivated == self.motivated_changed_logical_ids
        assert sum(1 for e in ok if e.reason == "motivation") == sum(self.motivated_change_count.values())
        if self.max_motivated_changes > 0:
            assert all(n <= self.max_motivated_changes for n in self.motivated_change_count.values())

    def event_rows(self) -> list[dict]:
        rows = []
        for e in self.events:
            row = asdict(e)
            row["route_before"] = " ".join(e.route_before)
            row["route_after"] = " ".join(e.route_after)
            rows.append(row)
        return rows

    # ---------------- executors ----------------
    def execute_set_route_edges(self, *, vehID: str, current_edgeID: str, route_edges_for_sumo) -> tuple:
        """候補経路が現在 edge から始まる場合、車両を作り直さずに残りの経路を差し替える（A3）。
        戻り値: (success, route_before, route_after, error, shelter_id)"""
        route_before = _safe_get_route(vehID)
        route_edges = list(route_edges_for_sumo)
        if not route_edges:
            return False, route_before, route_before, "route_edges_for_sumo is empty", None
        if current_edgeID not in route_edges:
            return False, route_before, route_before, f"current edge {current_edgeID} is not in candidate route", None
        remaining_route = route_edges[route_edges.index(current_edgeID):]
        if not remaining_route or remaining_route[0] != current_edgeID:
            return False, route_before, route_before, "candidate route does not start at current edge", None
        shelter_id = self.shelter_by_entrance_edge.get(remaining_route[-1])
        if shelter_id is None:
            return False, route_before, route_before, "candidate route does not end at a known shelter", None
        try:
            traci.vehicle.setRoute(vehID, remaining_route)
            traci.vehicle.setParkingAreaStop(vehID=vehID, stopID=shelter_id, duration=100000)
        except traci.exceptions.TraCIException as exc:
            note_exception("set_route_edges", exc)
            return False, route_before, route_before, str(exc), None
        route_after = _safe_get_route(vehID)
        if route_before and route_after == route_before:
            return False, route_before, route_after, "route did not change", None
        try:
            traci.vehicle.setColor(vehID, ROUTE_CHANGE_COLOR)
        except traci.exceptions.TraCIException as exc:
            dprint(f"[ROUTE_CHANGE_COLOR_WARNING] vehID={vehID} error={exc}")
        return True, route_before, route_after, None, shelter_id

    def execute_generated_vehicle_route_change(self, *, target_vehID: str, vehInfo_by_target_vehID,
                                               agent_by_target_vehID, from_edgeID: str,
                                               new_shelterID: str, to_edgeID: str) -> tuple:
        """車両を作り直す（U ターン）経路変更。戻り値: (success, new_vehID, route_before, route_after, error)"""
        route_before = _safe_get_route(target_vehID)
        if not (from_edgeID and new_shelterID and to_edgeID):
            return False, None, route_before, tuple(), "empty route-change candidate"
        try:
            updated_count, new_vehID = generate_new_veh_based_on_route_time(
                target_vehID=target_vehID,
                NEW_VEHICLE_COUNT=self.new_vehicle_count,
                agent_list=self.agent_list,
                vehInfo_list=self.vehInfo_list,
                vehInfo_by_target_vehID=vehInfo_by_target_vehID,
                agent_by_target_vehID=agent_by_target_vehID,
                from_edgeID=from_edgeID,
                new_shelterID=new_shelterID,
                to_edgeID=to_edgeID,
                color_mode="",
                agent_by_vehID_dict=self.agent_by_vehID_dict,
                vehInfo_by_vehID_dict=self.vehInfo_by_vehID_dict,
            )
        except traci.exceptions.TraCIException as exc:
            note_exception("generate_uturn_vehicle", exc)
            return False, None, route_before, tuple(), str(exc)
        self.new_vehicle_count = updated_count
        if new_vehID is None:
            return False, None, route_before, tuple(), "no route for the U-turn vehicle"
        return True, new_vehID, route_before, _safe_get_route(new_vehID), None
