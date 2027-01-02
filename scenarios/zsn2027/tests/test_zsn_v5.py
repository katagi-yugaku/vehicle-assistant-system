"""SPEC_v5_penetration.md の実装（SUMO を使わない test と、最後に SUMO を使う test）。"""

from __future__ import annotations

import csv
import json
import os
import subprocess
import sys
from types import SimpleNamespace

import pytest

from conftest import BASE_CONFIG, CODE_DIR, LEGACY_CONFIG, REPO_DIR, ZSN_DIR, slow
from zsn2027sim import runner
from zsn2027sim.config import ConfigError, load_config
from zsn2027sim.core import behavior_model as bm
from zsn2027sim.seeds import derive_seed
from zsn2027sim.sim import nearest_shelter, road_scan, sections, shoulder
from zsn2027sim.sim.jam_state import WindowCongestion
from zsn2027sim.sim.route_change import RouteChangeManager

V5_KEYS = {
    "route_evaluation.nearest_fallback_without_table": (True, False),
    "route_evaluation.forced_uturn_marks_full": (True, False),
    "route_evaluation.require_positive_gain": (True, False),
    "behavior.action_selection": ("first_crossing", "theta_order"),
    "behavior.reset_after_action": (True, False),
    "behavior.max_route_changes": (1, 1),                                 # 6.10 節: 2027-01-02 に 1 へ戻した
    "behavior.carry_over_motivation": (True, False),
    "network.sumocfg_tls_off": ("ishinomaki_two_shelter_v2_allway.sumocfg", ""),
    "behavior.uturn_blocked_by_wrong_way": (True, False),
    "behavior.wrong_way_start_clear_distance": (50.0, 0.0),
    "behavior.route_change_while_wrong_way": (False, True),
    "congestion_detection.mode": ("window", "instant"),
    "slope_control.shelters": (["ShelterA_1", "ShelterB_1"], ["ShelterA_1", "ShelterB_1"]),   # 2027-01-02: 両方に戻した
    "behavior.abandoned_after_block": ("shoulder", "remove"),
    "behavior.abandoned_pass_blocked_by_wrong_way": (True, False),
    "information.full_motivation_current_target_only": (True, False),
    "condition.car_dependent_rate": (0.0, 0.0),
}


def test_new_keys_in_base_and_legacy_config():
    base, legacy = load_config(BASE_CONFIG), load_config(LEGACY_CONFIG)
    for key, (new, old) in V5_KEYS.items():
        section, name = key.split(".")
        assert (base[section][name], legacy[section][name]) == (new, old), key


def test_legacy_config_differs_from_20270101_1400_only_by_new_keys():
    """元の file の行は、順番も含めてすべて残っている（注釈だけ変わった 1 行を除く）。"""
    def settings(path):
        return [line.split("#")[0].strip() for line in path.read_text(encoding="utf-8").splitlines()
                if line.split("#")[0].strip()]
    old, new = settings(ZSN_DIR / "configs" / "base_20270101-1400.toml"), iter(settings(LEGACY_CONFIG))
    assert all(any(line == other for other in new) for line in old)


@pytest.mark.parametrize("override", ['behavior.action_selection="other"', 'congestion_detection.mode="other"',
                                      "behavior.max_route_changes=-1", "motivation.base.table_max_time=7000",
                                      'slope_control.shelters=["ShelterX"]', "condition.car_dependent_rate=1.5",
                                      'behavior.abandoned_after_block="other"', "behavior.abandoned_pass_speed=0"])
def test_invalid_values_are_errors(override):
    with pytest.raises(ConfigError):
        load_config(BASE_CONFIG, [override])


# ---------------- 2.1 節: 最も早く超えた行動 ----------------

THETA = {"rc": 100.0, "ww": 300.0, "va": 200.0}


def test_first_crossing_interpolates_between_decisions():
    tracker = bm.CrossingTracker()
    assert tracker.update(0.0, {"rc": 0.0, "ww": 200.0, "va": 0.0}, THETA) == {}
    crossing = tracker.update(10.0, {"rc": 125.0, "ww": 600.0, "va": 210.0}, THETA)
    assert crossing == pytest.approx({"rc": 8.0, "ww": 2.5, "va": 200.0 / 21.0})
    order = []
    bm.choose_and_execute({"rc": 125.0, "ww": 600.0, "va": 210.0}, THETA, ["rc", "ww", "va"],
                          lambda a: (order.append(a), (False, "x"))[1], crossing_time=crossing)
    assert order == ["ww", "rc", "va"]                                  # θ の順（rc, va, ww）ではない


def test_first_crossing_keeps_first_time_and_forgets_below_threshold():
    tracker = bm.CrossingTracker()
    high, low = {"rc": 150.0, "ww": 0.0, "va": 0.0}, {"rc": 50.0, "ww": 0.0, "va": 0.0}
    assert tracker.update(10.0, high, THETA) == {"rc": 10.0}            # 前の判断がない
    assert tracker.update(20.0, high, THETA) == {"rc": 10.0}            # 超えたまま（棄却された）
    assert tracker.update(30.0, low, THETA) == {}
    assert tracker.update(40.0, high, THETA) == {"rc": 35.0}


def test_same_crossing_time_is_ordered_by_theta():
    order = []
    S = {"rc": 999.0, "ww": 999.0, "va": 999.0}
    bm.choose_and_execute(S, THETA, ["rc", "ww", "va"], lambda a: (order.append(a), (False, "x"))[1],
                          crossing_time={"rc": 5.0, "ww": 5.0, "va": 5.0})
    assert order == ["rc", "va", "ww"]


def test_reset_clears_encounter_but_keeps_knowledge(monkeypatch):
    from zsn2027sim.agents.Agent import Agent
    monkeypatch.setattr(runner, "CFG", load_config(BASE_CONFIG, ["behavior.carry_over_motivation=false"]))
    jam = WindowCongestion(window_s=90, enter_speed=2, exit_speed=3, min_vehicles_ahead=6)
    monkeypatch.setattr(runner, "JAM", jam)
    monkeypatch.setattr(runner, "CROSSINGS", {"v": bm.CrossingTracker()})
    nan = float("nan")
    agent = Agent("v", "ShelterA_1", *([nan] * 10))
    agent.set_encounted_congestion_time(100.0)
    agent.set_encounted_congestion_flg(True)
    agent.set_tsunami_info_obtained_flg(True)
    agent.set_tsunami_info_obtained_time(50.0)
    agent.zsn_full_times = {"ShelterA_1": 120.0}
    agent.zsn_self_observed_full = {"ShelterA_1"}
    runner.reset_motivation_after_action(agent, 500.0)
    assert agent.get_encounted_congestion_flg() is False                 # 次に渋滞に巻き込まれた時刻から数え直す
    assert agent.get_tsunami_info_obtained_flg() is True and agent.get_tsunami_info_obtained_time() == 500.0
    assert agent.zsn_full_times == {"ShelterA_1": 500.0} and agent.zsn_self_observed_full == {"ShelterA_1"}
    assert runner.CROSSINGS == {}


@pytest.mark.parametrize("left_at,expected", [(None, 400.0), (420.0, 320.0)])
def test_carry_over_counts_only_time_inside_congestion(monkeypatch, left_at, expected):
    """6.10 節: 渋滞の中にいた時間を引き継ぐ。渋滞を抜けてから行動したなら、外の時間は入れない。情報の時刻は変えない。"""
    from zsn2027sim.agents.Agent import Agent
    monkeypatch.setattr(runner, "CFG", load_config(BASE_CONFIG))
    monkeypatch.setattr(runner, "JAM", None)
    monkeypatch.setattr(runner, "CROSSINGS", {})
    monkeypatch.setattr(runner, "CARRIED", {})
    monkeypatch.setattr(runner, "LEFT_JAM", {} if left_at is None else {"7": left_at})
    agent = Agent("init_ShelterA_1_7", "ShelterA_1", *([float("nan")] * 10))
    agent.set_encounted_congestion_time(100.0)
    agent.set_encounted_congestion_flg(True)
    agent.set_tsunami_info_obtained_flg(True)
    agent.set_tsunami_info_obtained_time(50.0)
    runner.reset_motivation_after_action(agent, 500.0)
    assert runner.CARRIED == {"7": expected} and runner.LEFT_JAM == {}
    assert agent.get_encounted_congestion_flg() is False and agent.get_tsunami_info_obtained_time() == 50.0
    runner.reset_motivation_after_action(agent, 600.0)                   # 次の渋滞の前にまた行動（強制 U ターン）しても残る
    assert runner.CARRIED == {"7": expected}


def test_carry_over_requires_reset():
    with pytest.raises(ConfigError):
        load_config(BASE_CONFIG, ["behavior.reset_after_action=false"])


# ---------------- 2.1 節: 経路変更の回数 ----------------

def _manager(limit):
    agents = {"v": SimpleNamespace(set_evacuation_route_changed_flg=lambda v: None, set_agent_action_name=lambda v: None,
                                   set_route_change_uturn_flg=lambda v: None)}
    return RouteChangeManager(shelter_by_entrance_edge={}, agent_by_vehID_dict=agents, vehInfo_by_vehID_dict={},
                              agent_list=[], vehInfo_list=[], max_motivated_changes=limit), agents["v"]


def _change(manager, agent):
    manager.mark_success(logical_vehicle_id="v", sumo_vehicle_id_before="v", sumo_vehicle_id_after=None, agent=agent,
                         decision_time=1.0, execution_time=1.0, reason="motivation", from_edge_id="E1",
                         target_shelter_id="B", route_before=(), route_after=(), change_type="route_change")


def test_route_change_limit():
    manager, agent = _manager(0)
    for _ in range(3):
        assert not manager.motivated_limit_reached("v")
        _change(manager, agent)
    manager.assert_consistency()
    manager, agent = _manager(1)
    _change(manager, agent)
    assert manager.motivated_limit_reached("v")
    with pytest.raises(AssertionError):
        _change(manager, agent)


# ---------------- 2 節: 変更先の候補 ----------------

@pytest.fixture
def choice(monkeypatch):
    """_choose_motivated_candidate の分岐だけを確かめる。tables = 表を持つ入口の道路、full = 満杯と知っている避難地。"""
    monkeypatch.setattr(runner, "CFG", load_config(BASE_CONFIG))
    state = SimpleNamespace(tables=set(), full=set(), gain=10.0, nearest=[])
    monkeypatch.setattr(runner, "has_table_to", lambda info, edge: edge in state.tables)
    monkeypatch.setattr(runner, "nearest_executable_candidate",
                        lambda **kw: state.nearest.append(kw) or SimpleNamespace(shelter_id="near"))
    monkeypatch.setattr(runner, "evaluate_route", lambda *a: SimpleNamespace(
        best_candidate=SimpleNamespace(shelter_id="table"), time_gain=state.gain))
    info = SimpleNamespace(get_target_shelter=lambda: "ShelterA_1",
                           has_shelter_full_info=lambda shelterID, threshold: shelterID in state.full)
    agent = SimpleNamespace(zsn_self_observed_full=set())
    state.agent = agent
    state.run = lambda edge="E106": runner._choose_motivated_candidate("v", edge, info, agent, None)
    return state


def test_no_table_goes_to_the_nearest(choice):
    best, gain, selection, _ = choice.run()
    assert (best.shelter_id, gain, selection) == ("near", None, "nearest")
    assert choice.nearest[0]["destinations"] == {"ShelterB_1": "E3"} and choice.nearest[0]["uturn_allowed"] is True
    choice.run("E107")
    assert choice.nearest[1]["uturn_allowed"] is False                   # 決意による U ターンは E107 で許さない


def test_table_to_another_shelter_is_compared_as_before(choice):
    choice.tables = {"E3"}
    assert choice.run()[0].shelter_id == "table" and choice.nearest == []
    choice.tables = {"E2"}                                                # 今の避難地の表だけでは比べられない
    assert choice.run()[2] == "nearest"


def test_table_alternative_must_be_faster(choice):
    choice.tables, choice.gain = {"E3"}, -5.0
    assert choice.run()[0] is None and "not faster" in choice.run()[3]
    runner.CFG["route_evaluation"]["require_positive_gain"] = False
    assert choice.run()[0].shelter_id == "table"


@pytest.mark.parametrize("how", ["information", "own_eyes"])
def test_known_full_is_not_the_nearest_candidate(choice, how):
    if how == "information":
        choice.full = {"ShelterB_1"}
    else:
        choice.agent.zsn_self_observed_full = {"ShelterB_1"}
    choice.run()
    assert choice.nearest == []


def test_fallback_off_is_the_old_behaviour(choice):
    runner.CFG["route_evaluation"]["nearest_fallback_without_table"] = False
    assert choice.run()[2] == "table" and choice.nearest == []


def test_nearest_compares_forward_and_uturn(monkeypatch):
    lengths = {"E1": 100.0, "-E1": 100.0, "a": 500.0, "b": 50.0, "X": 9999.0, "Y": 9999.0}
    routes = {("E1", "X"): ("E1", "a", "X"), ("E1", "Y"): (), ("-E1", "X"): (), ("-E1", "Y"): ("-E1", "b", "Y")}
    monkeypatch.setattr(nearest_shelter, "traci", SimpleNamespace(
        vehicle=SimpleNamespace(getLanePosition=lambda v: 80.0),
        simulation=SimpleNamespace(findRoute=lambda a, b: SimpleNamespace(edges=routes[(a, b)]))))
    monkeypatch.setattr(nearest_shelter, "get_opposite_edgeID_by_edgeID", lambda e: "-" + e)
    monkeypatch.setattr(nearest_shelter._routing, "_get_edge_length", lengths.__getitem__)
    monkeypatch.setattr(nearest_shelter._routing, "FREE_FLOW_SPEED", 10.0)
    find = lambda uturn: nearest_shelter.nearest_executable_candidate(      # noqa: E731
        veh_id="v", current_edge_id="E1", destinations={"SX": "X", "SY": "Y"}, uturn_allowed=uturn)
    best = find(True)
    assert (best.shelter_id, best.maneuver_type, best.from_edge_id) == ("SY", "uturn", "-E1")
    assert best.best_debug_info["distance"] == 80.0 + 50.0
    best = find(False)
    assert (best.shelter_id, best.maneuver_type, best.best_debug_info["distance"]) == ("SX", "forward_reroute", 20.0 + 500.0)


# ---------------- 6.2 節: 渋滞の判定 ----------------

def _drive(jam, speeds, ahead, start=0):
    """1 s ごとの速度の並びを走らせ、渋滞の中にいた秒の集合を返す。"""
    distance, inside = 0.0, set()
    for t, v in enumerate(speeds, start=start):
        distance += v
        jam.record("v", t, distance)
        if jam.update("v", lambda: ahead):
            inside.add(t)
    return inside


def test_window_congestion_start_and_end():
    def jam():
        return WindowCongestion(window_s=90, enter_speed=2.0, exit_speed=3.0, min_vehicles_ahead=6)
    assert min(_drive(jam(), [0.5] * 200, 6)) == 90                     # 出発から 90 s は判定しない
    assert _drive(jam(), [0.5] * 200, 5) == set()                       # 前に 5 台だけ
    assert _drive(jam(), ([0.0] * 51 + [9.0] * 35) * 4, 6) == set()     # 信号で 1 回止まるだけ
    inside = _drive(jam(), [0.0] * 200 + [9.0] * 100, 6)
    assert max(inside) == 200 + 28                                      # 90 s 平均が 3.0 m/s になる直前まで
    j = jam()
    _drive(j, [0.0] * 200, 6)
    j.forget("v")
    assert min(_drive(j, [0.0] * 200, 6, start=200)) == 290             # リセットの後は 90 s の記録からやり直し


def test_reentry_is_counted_only_without_an_action(monkeypatch):
    monkeypatch.setattr(runner, "LEFT_JAM", {})
    monkeypatch.setattr(runner, "REENTRIES", {})
    # (渋滞の中か, 遭遇済みか): 遭う → 抜ける → また入る → 抜ける → 行動してリセット → 新しく遭う
    for t, (inside, encountered) in enumerate([(True, False), (True, True), (False, True), (False, True), (True, True),
                                               (False, True), (False, False), (True, False), (True, True)]):
        runner._note_reentry("1", inside, encountered, 10.0 * t)
    assert runner.REENTRIES == {"1": [20.0]} and runner.LEFT_JAM == {}


def test_section_congestion_periods():
    rows = [{"time": 30.0 * i, "section": "s", "vehicles": n, "mean_speed": v}
            for i, (n, v) in enumerate([(9, 1.0), (9, 1.0), (4, 1.0), (9, 1.0), (9, 2.9), (9, 1.0), (9, 3.0), (0, None)])]
    periods = sections.congestion_periods(rows, speed_threshold=3.0, min_vehicles=5, min_duration_s=60.0)
    assert [(p["start"], p["end"]) for p in periods] == [(90.0, 150.0)]


# ---------------- 6.4 節: 満杯情報 ----------------

def test_full_motivation_only_for_current_target(monkeypatch):
    monkeypatch.setattr(runner, "CFG", load_config(BASE_CONFIG))
    agent = SimpleNamespace(zsn_full_times={"ShelterA_1": 30.0}, get_target_shelter=lambda: "ShelterB_1",
                            get_shelter_full_info_obtained_flg=lambda: True, get_shelter_full_info_obtained_time=lambda: 30.0)
    assert runner._full_acquired_time(agent) is None
    agent.get_target_shelter = lambda: "ShelterA_1"
    assert runner._full_acquired_time(agent) == 30.0
    agent.get_target_shelter = lambda: "ShelterB_1"
    runner.CFG["information"]["full_motivation_current_target_only"] = False
    assert runner._full_acquired_time(agent) == 30.0


def test_car_dependent_has_its_own_stream():
    """seed は stream の名前から作る。割合 0 で結果が変わらないことは、20270101-1400 との一致（4 節の確認 1）で確かめた。"""
    assert len({derive_seed(7, s) for s in ("demand", "departure", "equipment", "car_dependent")}) == 4


# ---------------- 6.7 節: 逆走車両による対向車線のふさがり ----------------

class _Road:
    """E1 → E2（各 100 m、間の交差点 10 m）と反対方向。vehicles: ID → (車線 ID, 位置, 経路, 経路の番号)"""

    def __init__(self, vehicles):
        edges = ("E1", "E2", "-E1", "-E2")
        via = {("E1", "E2"): ":J", ("-E2", "-E1"): ":K"}
        v = vehicles
        self.edge = SimpleNamespace(
            getIDList=lambda: edges, getLaneNumber=lambda e: 3,
            getLastStepVehicleIDs=lambda e: [k for k, x in v.items() if x[0].rsplit("_", 1)[0] == e])
        def links(lane):
            e = lane.rsplit("_", 1)[0]
            return [(f"{b}_{lane[-1]}", 0, 0, 0, f"{j}_{lane[-1]}") for (a, b), j in via.items() if a == e]
        self.lane = SimpleNamespace(
            getLength=lambda lane: 10.0 if lane.startswith(":") else 100.0, getLinks=links,
            getLastStepVehicleIDs=lambda lane: [k for k, x in v.items() if x[0] == lane])
        self.vehicle = SimpleNamespace(
            getLaneID=lambda k: v[k][0], getLanePosition=lambda k: v[k][1], getRoute=lambda k: v[k][2],
            getRouteIndex=lambda k: v[k][3], getRoadID=lambda k: v[k][0].rsplit("_", 1)[0],
            getTypeID=lambda k: "zsn_car_ww" if k.startswith("w") else "zsn_car")
        self.simulation = SimpleNamespace(findRoute=lambda a, b: SimpleNamespace(
            edges=("-E2", "-E1") if a == "-E2" else ("-E1",)))


@pytest.fixture
def road(monkeypatch):
    vehicles: dict = {}
    fake = _Road(vehicles)
    road_scan.reset()
    monkeypatch.setattr(road_scan, "traci", fake)
    monkeypatch.setattr(runner, "traci", fake)
    monkeypatch.setattr(runner, "CFG", load_config(BASE_CONFIG))
    yield vehicles
    road_scan.reset()


R = ("E1", "E2")


@pytest.mark.parametrize("name,lane,pos,blocked", [
    ("w", "E2_2", 30.0, True),       # 真横
    ("w", "E2_2", 36.9, True),       # 前 6.9 m
    ("w", "E2_2", 37.1, False),      # 前 7.1 m
    ("w", "E1_2", 91.0, True),       # 道路の境目をまたいで後ろ 30 + 10 + 9 = 49 m
    ("w", "E1_2", 89.0, False),      # 51 m
    ("w", ":J_2", 5.0, True),        # 交差点の中（後ろ 35 m）
    ("c", "E2_1", 20.0, False),      # 通常の車線の車両
])
def test_uturn_blockers_geometry(road, name, lane, pos, blocked):
    road["me"] = ("E2_1", 30.0, R, 1)
    road[name] = (lane, pos, R, 0 if lane[:2] in ("E1", ":J") else 1)
    assert bool(runner._uturn_blockers("me", "E2", "-E2", "-E1")) is blocked
    runner.CFG["behavior"]["uturn_blocked_by_wrong_way"] = False
    assert runner._uturn_blockers("me", "E2", "-E2", "-E1") == []


@pytest.mark.parametrize("lane,pos,seen", [
    ("-E1_1", 50.0, True),           # 対向車: 真向かいは 50 m 地点。前方 10 m
    ("-E1_1", 70.0, False),          # すれ違った後
    ("-E2_1", 81.0, False),          # 前方 60 + 10 + 19 = 89 m
    ("-E1_2", 50.0, False),          # 反対方向の逆走車両は、こちらの車線にいる
])
def test_oncoming_vehicles_for_wrong_way_start(road, lane, pos, seen):
    road["me"] = ("E1_1", 40.0, R, 0)
    road["w" if lane.endswith("2") else "c"] = (lane, pos, ("-E2", "-E1"), 1 if "E1" in lane else 0)
    assert bool(runner._oncoming_vehicles("me")) is seen


def test_vehicles_ahead_follow_the_route_and_lane_kind(road):
    road["me"] = ("E1_1", 50.0, R, 0)
    road.update(c1=("E1_1", 60.0, R, 0), c2=(":J_1", 5.0, R, 0), c3=("E2_1", 39.0, R, 1), c4=("E2_1", 41.0, R, 1),
                c5=("E1_1", 40.0, R, 0), w1=("E1_2", 70.0, R, 0), c6=("-E1_1", 30.0, ("-E1",), 0))
    assert road_scan.count_vehicles_ahead("me", 100.0, 2, "zsn_car_ww") == 3


class _ForcedAgent:
    def __init__(self, ww=False): self.ww = ww
    def get_wrong_way_driving_flg(self): return self.ww
    def set_vehicle_abandoned_flg(self, v): self.abandoned = v


@pytest.fixture
def forced(monkeypatch):
    """満杯の避難地の手前の判断（handle_blocked_forced_uturn）。blockers を差し替える。"""
    monkeypatch.setattr(runner, "CFG", load_config(BASE_CONFIG))
    st = SimpleNamespace(blockers=[], parked=set(), speed={}, stops=[], stopped=False, v=2.0)
    for name in ("UTURN_WAITING", "UTURN_ENTRANCE", "UTURN_WAIT_TIME", "HEAD_ON_UNTIL", "WW_PENDING", "ABANDONED_BLOCKING"):
        monkeypatch.setattr(runner, name, {})
    for name in ("UTURN_BLOCK_ROWS", "FORCED_DISMOUNT_ROWS"):
        monkeypatch.setattr(runner, name, [])
    monkeypatch.setattr(runner, "UTURN_GAVE_UP_WW", set())
    monkeypatch.setattr(runner, "CAR_DEPENDENT", {"9"})
    monkeypatch.setattr(runner, "PEDESTRIAN_COUNT", 0)
    monkeypatch.setattr(runner, "VEHICLE_ABANDONMENT_SUCCESS_COUNT", 0)
    monkeypatch.setattr(runner, "_uturn_blockers", lambda *a, **kw: list(st.blockers))
    monkeypatch.setattr(runner, "_is_driverless", lambda v: v in st.parked)
    monkeypatch.setattr(runner, "vehicle_abandant_behavior", lambda **kw: (kw["PEDESTRIAN_COUNT"] + 1, "ped", 90.0))
    monkeypatch.setattr(runner._road_scan, "edge_length", lambda e: 163.5)
    monkeypatch.setattr(runner, "traci", SimpleNamespace(
        exceptions=SimpleNamespace(TraCIException=RuntimeError), lane=SimpleNamespace(getLength=lambda lane: 163.5),
        vehicle=SimpleNamespace(getSpeed=lambda v: st.v, getLanePosition=lambda v: 110.0, isStopped=lambda v: st.stopped,
                                setSpeed=lambda v, s: st.speed.__setitem__(v, s),
                                setStop=lambda v, e, **kw: st.stops.append((v, e, kw["pos"], kw["laneIndex"])))))
    st.agent = _ForcedAgent()
    st.step = lambda veh, t: runner.handle_blocked_forced_uturn(veh, "E107", None, st.agent, None, "-E107", "E3", t)
    return st


def test_case1_waits_for_moving_wrong_way_vehicle_then_turns(forced):
    forced.blockers = ["w"]
    assert [forced.step("init_ShelterA_1_1", t) for t in (10.0, 11.0, 12.0)] == ["stay"] * 3
    assert forced.speed == {"init_ShelterA_1_1": 0.0} and len(runner.UTURN_BLOCK_ROWS) == 1
    forced.blockers = []
    assert forced.step("init_ShelterA_1_1", 15.0) == "uturn"
    assert runner.UTURN_WAIT_TIME == {"1": 5.0} and runner.FORCED_DISMOUNT_ROWS == []


def test_case2_parked_vehicle_makes_the_driver_walk(forced):
    forced.blockers, forced.parked = ["w", "p"], {"p"}
    assert forced.step("init_ShelterA_1_1", 10.0) == "stay"
    row = runner.FORCED_DISMOUNT_ROWS[0]
    assert (row["how"], row["walking_distance"]) == ("uturn_blocked", 90.0)
    assert runner.ABANDONED_BLOCKING == {"init_ShelterA_1_1": 70.0}      # 60 s ふさいでから取り除く
    assert runner.VEHICLE_ABANDONMENT_SUCCESS_COUNT == 0 and forced.agent.abandoned is False


def test_case3_car_dependent_driver_drives_to_the_entrance(forced):
    forced.blockers, forced.parked = ["p"], {"p"}
    assert forced.step("init_ShelterA_1_9", 10.0) == "go_on"
    assert forced.stops == [("init_ShelterA_1_9", "E107", 162.5, 1)] and runner.FORCED_DISMOUNT_ROWS == []
    assert forced.step("init_ShelterA_1_9", 20.0) == "go_on"
    forced.stopped = True
    assert forced.step("init_ShelterA_1_9", 30.0) == "stay"
    assert runner.FORCED_DISMOUNT_ROWS[0]["how"] == "at_entrance" and runner.ABANDONED_BLOCKING == {"init_ShelterA_1_9": 90.0}


def test_case4_wrong_way_driver_turns_only_without_followers(forced):
    forced.agent.ww = True
    assert forced.step("init_ShelterA_1_1", 10.0) == "uturn"
    forced.blockers = ["w2"]
    assert forced.step("init_ShelterA_1_1", 11.0) == "go_on"
    forced.blockers = []
    assert forced.step("init_ShelterA_1_1", 12.0) == "go_on"             # 決めたら終端まで進む
    assert runner.FORCED_DISMOUNT_ROWS == [] and runner.UTURN_WAITING == {}


def test_vehicle_that_cannot_stop_does_not_enter_the_full_shelter(forced):
    forced.blockers, forced.v = ["w"], 40.0
    assert forced.step("init_ShelterA_1_1", 10.0) == "stay"
    assert runner.FORCED_DISMOUNT_ROWS[0]["how"] == "uturn_blocked"


# ---------------- SUMO を使う test ----------------

def _start(script, out, *args):
    return subprocess.Popen([sys.executable, "-B", str(script), *args], cwd=REPO_DIR,
                            env=dict(os.environ, PYTHONHASHSEED="0", PYTHONDONTWRITEBYTECODE="1"),
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)


def _finish(process):
    output, _ = process.communicate(timeout=600)
    assert process.returncode == 0, output[-3000:]


def _rows(path):
    with path.open(encoding="utf-8") as handle:
        return list(csv.DictReader(handle))


@slow
def test_wrong_way_rows_at_a_full_shelter(tmp_path):
    """6.7 節の確認: 満杯の避難地の手前に逆走車両の列を人工的に作る。"""
    probe = ZSN_DIR / "tools" / "probe_wrong_way_block.py"
    fixed = [x for s in ("attributes.active.theta_rc.mean=1e6", "attributes.active.theta_va.mean=1e6",
                         "attributes.active.theta_ww.mean=1e6", 'condition.communication_mode="none"',
                         "shelters.ShelterA_1.capacity=60",
                         # 6.7 節だけを調べる: B への合流待ちと、路肩に残した車両（6.8 節）の影響を除く
                         'slope_control.shelters=["ShelterA_1"]', 'behavior.abandoned_after_block="remove"') for x in ("--set", s)]
    moving = _start(probe, tmp_path, "--out", str(tmp_path / "moving"), "--seed", "903", "--every", "20", "--after-full", *fixed)
    parked = _start(probe, tmp_path, "--out", str(tmp_path / "parked"), "--seed", "902", "--every", "5", *fixed,
                    "--set", "condition.car_dependent_rate=0.3")
    _finish(moving), _finish(parked)
    for name in ("moving", "parked"):
        out = tmp_path / name
        s = json.loads((out / "summary.json").read_text())
        assert json.loads((out / "probe.json").read_text())["uturn_beside_wrong_way"] == []
        assert s["shelter_arrivals_vehicle"]["ShelterA_1"] <= 60          # 満杯の避難地に車で入らない
        assert s["stopped_vehicles"]["drivers_over_threshold"] == 0 and s["collisions"]["colliding_vehicles"] == 0
        assert s["vehicle_abandonment_count"] == 0                        # 降りた人を乗り捨てに数えない
    v = json.loads((tmp_path / "moving" / "summary.json").read_text())["v5"]
    assert v["uturn_wait"]["drivers"] > 0 and v["uturn_wait"]["still_waiting"] == 0
    left = _rows(tmp_path / "parked" / "left_car_at_full_shelter.csv")
    dependent = {r["driver_id"] for r in _rows(tmp_path / "parked" / "drivers.csv") if r["car_dependent"] == "True"}
    assert {r["how"] for r in left} == {"uturn_blocked", "at_entrance"}
    assert all((r["how"] == "at_entrance") == (r["driver_id"] in dependent) for r in left)


@slow
def test_trace_checks_order_and_reset(tmp_path):
    """4 節の確認 3・4・8・9 と、車でないと避難できない人（割合 1.0 で乗り捨て・逆走 0 件）。"""
    trace = ZSN_DIR / "tools" / "trace_motivation.py"
    low = [x for s in ("attributes.active.theta_rc.mean=2000.0", 'slope_control.shelters=["ShelterA_1", "ShelterB_1"]',
                       "condition.v2v_capable_rate=0.5", "behavior.carry_over_motivation=false",
                       "behavior.max_route_changes=0") for x in ("--set", s)]      # 0 に戻す規則の確認。持ち越しは下の test
    repeat = _start(trace, tmp_path, "--out", str(tmp_path / "repeat"), "--seed", "102", *low, "--set", "shelters.ShelterA_1.capacity=1600")
    dependent = _start(CODE_DIR / "run_zsn2027.py", tmp_path, "--config", str(BASE_CONFIG), "--seed", "104",
                       "--output-dir", str(tmp_path / "dep"), "--set", "condition.car_dependent_rate=1.0",
                       "--set", "attributes.active.theta_va.mean=3000.0", "--set", "attributes.active.theta_ww.mean=3000.0")
    _finish(repeat), _finish(dependent)
    r = json.loads((tmp_path / "repeat" / "trace_check.json").read_text())
    assert r["executed"] > 0 and r["wrong_order"] == [] and r["after_action"] > 0 and r["base_not_restarted"] == []
    c = r["rc_choices"]
    assert c["to_known_full"] == 0 and c["table"] > 0
    assert c["table"] == c["table_same_as_before_v5"] + c["table_rejected_not_faster"]
    s = json.loads((tmp_path / "dep" / "summary.json").read_text())
    assert (s["vehicle_abandonment_count"], s["wrong_way_driving_count"], s["v5"]["car_dependent_drivers"]) == (0, 0, 600)


# ---------------- 6.8 節: 乗り捨てた車両を路肩に残す ----------------

@pytest.fixture
def shoulder_road(road, monkeypatch):
    """E2 の 50 m に路肩の車両。me が後ろから近づく。速度の指定と降車を記録する。"""
    st = SimpleNamespace(speed={}, now={}, left=[], parked=set(), vehicles=road)
    fake = runner.traci
    fake.vehicle.getSpeed = lambda v: st.now.get(v, 0.0)
    fake.vehicle.setSpeed = lambda v, s: st.speed.__setitem__(v, s)
    fake.vehicle.getIDList = lambda: list(road)
    monkeypatch.setattr(shoulder, "traci", fake)
    shoulder.reset()
    for name in ("HEAD_ON_UNTIL", "UTURN_WAITING", "PASS_WAITING", "PASS_WAIT_TIME"):
        monkeypatch.setattr(runner, name, {})
    for name in ("SHOULDER_SLOWED", "SHOULDER_PASSED"):
        monkeypatch.setattr(runner, name, set())
    monkeypatch.setattr(runner, "PASS_BLOCK_ROWS", [])
    monkeypatch.setattr(runner, "CAR_DEPENDENT", set())
    monkeypatch.setattr(runner, "SHOULDER_CARS", [shoulder.ShoulderCar("x", "E2", 50.0, 1, 0.0)])
    monkeypatch.setattr(runner, "_is_driverless", lambda v: v in st.parked)
    info = SimpleNamespace(get_edgeID_connect_target_shelter=lambda: "E2")
    monkeypatch.setattr(runner, "agent_by_vehID_dict", {"me": object()})
    monkeypatch.setattr(runner, "vehInfo_by_vehID_dict", {"me": info})
    monkeypatch.setattr(runner, "find_shelter_by_edgeID_connect_target_shelter", lambda e, lst: None)
    monkeypatch.setattr(runner, "_leave_car_at_full_shelter",
                        lambda v, e, i, a, s, t, how, waited: (st.left.append((v, how)), st.parked.add(v), True)[-1])
    def step(pos, speed, t=1.0, slope=None, lane="E2_1"):
        road["me"] = (lane, pos, R, 0 if lane.startswith("E1") else 1)
        st.now["me"] = speed
        st.speed.clear()
        runner.pass_shoulder_cars(t, slope or {})
        return st.speed.get("me")
    st.step = step
    yield st
    shoulder.reset()


def test_passes_shoulder_car_slowly_and_speeds_up_again(shoulder_road):
    assert shoulder_road.step(5.0, 9.0) is None                           # 抜ける範囲まで 38 m: まだ落とさない
    assert shoulder_road.step(43.1, 9.0) == 2.0                           # 真横の範囲（前後 6.97 m）に入った
    assert shoulder_road.step(50.0, 2.0, slope={"me": 1.0}) == 1.0        # 入口手前の減速の方が遅ければ、そちら
    assert shoulder_road.step(56.9, 2.0) == 2.0
    assert shoulder_road.step(57.1, 2.0) == -1 and runner.SHOULDER_SLOWED == set()
    assert runner.SHOULDER_PASSED == {("me", "x")}


@pytest.mark.parametrize("lane,pos,stops", [
    ("E2_2", 50.0, True), ("E2_2", 56.9, True), ("E2_2", 43.1, True),
    ("E2_2", 57.1, False), ("E2_2", 42.9, False),
    ("E2_1", 56.0, False),                                               # 通常の車線の車両
])
def test_wrong_way_vehicle_beside_blocks_passing(shoulder_road, lane, pos, stops):
    shoulder_road.vehicles["w" if lane.endswith("2") else "c"] = (lane, pos, R, 1)
    assert (shoulder_road.step(42.0, 0.0) == 0.0) is stops
    runner.CFG["behavior"]["abandoned_pass_blocked_by_wrong_way"] = False
    assert shoulder_road.step(42.0, 0.0) != 0.0


def test_waits_for_moving_wrong_way_vehicle_then_passes(shoulder_road):
    shoulder_road.vehicles["w"] = ("E2_2", 50.0, R, 1)
    assert [shoulder_road.step(42.0, 0.0, t) for t in (10.0, 11.0)] == [0.0, 0.0]
    shoulder_road.vehicles["w"] = ("E2_2", 60.0, R, 1)
    assert shoulder_road.step(42.0, 0.0, 14.0) != 0.0
    assert runner.PASS_WAIT_TIME == {"me": 4.0} and len(runner.PASS_BLOCK_ROWS) == 1 and shoulder_road.left == []


def test_parked_wrong_way_vehicle_makes_the_driver_walk_except_car_dependent(shoulder_road):
    shoulder_road.vehicles["w"] = ("E2_2", 50.0, R, 1)
    shoulder_road.parked.add("w")
    runner.CAR_DEPENDENT.add("me")
    shoulder_road.step(42.0, 0.0)
    assert shoulder_road.left == [] and "me" in runner.PASS_WAITING
    runner.CAR_DEPENDENT.clear()
    shoulder_road.step(42.0, 0.0, 2.0)
    assert shoulder_road.left == [("me", "pass_blocked")]


def test_vehicle_already_passing_is_not_stopped(shoulder_road):
    shoulder_road.vehicles["w"] = ("E2_2", 50.0, R, 1)
    assert shoulder_road.step(45.0, 2.0) == 2.0


def test_waits_before_the_junction_if_there_is_no_room_after_it(shoulder_road, monkeypatch):
    monkeypatch.setattr(runner, "SHOULDER_CARS", [shoulder.ShoulderCar("x", "E2", 6.0, 1, 0.0)])
    shoulder_road.vehicles["w"] = ("E2_2", 6.0, R, 1)
    assert shoulder_road.step(99.0, 0.0, lane="E1_1") == 0.0             # 手前の道路の終わり
    assert shoulder_road.step(5.0, 1.0, lane=":J_1") != 0.0              # 交差点の中では止まらない


@slow
def test_shoulder_cars_in_sumo(tmp_path):
    """6.8 節の確認: 乗り捨てと、置かれた逆走車両の列を人工的に作る。"""
    probe = ZSN_DIR / "tools" / "probe_shoulder.py"
    fixed = [x for s in ("attributes.active.theta_rc.mean=1e6", "attributes.active.theta_va.mean=1e6",
                         "attributes.active.theta_ww.mean=1e6", 'condition.communication_mode="none"') for x in ("--set", s)]
    args = ("--seed", "903", "--wrong-way-every", "9", "--abandon-edges", "E104,E103", "--wrong-way-edges", "E101,E102", *fixed)
    on = _start(probe, tmp_path, "--out", str(tmp_path / "on"), *args)
    off = _start(probe, tmp_path, "--out", str(tmp_path / "off"), *args, "--set", "behavior.abandoned_pass_blocked_by_wrong_way=false")
    _finish(on), _finish(off)
    p = json.loads((tmp_path / "on" / "probe.json").read_text())
    s = json.loads((tmp_path / "on" / "summary.json").read_text())
    x = s["v5"]["shoulder"]
    assert p["too_fast"] == [] and p["passed_beside_wrong_way"] == []
    assert json.loads((tmp_path / "off" / "probe.json").read_text())["passed_beside_wrong_way"] != []   # 規則を切ると見つかる
    assert p["polygons_at_end"] == x["cars"] > 0 and x["passes"] > 0      # 最後まで残る
    assert s["v5"]["left_car_at_full_shelter"]["pass_blocked"]["drivers"] > 0
    assert s["vehicle_abandonment_count"] == p["abandoned"]               # 降りた人を乗り捨てに数えない
    assert s["unarrived_drivers"] == 0 and s["stopped_vehicles"]["drivers_over_threshold"] == 0
    assert s["collisions"]["colliding_vehicles"] == 0


@slow
def test_motivation_never_decreases_in_sumo(tmp_path):
    """6.10 節: 行動しても B(t) が減らず、次の渋滞で続きから増える。自分の意思での経路変更は 1 人 1 回まで。"""
    trace = ZSN_DIR / "tools" / "trace_motivation.py"
    _finish(_start(trace, tmp_path, "--out", str(tmp_path / "carry"), "--seed", "1003", "--set", "condition.v2v_capable_rate=0.5"))
    last, after_action = {}, 0
    for r in _rows(tmp_path / "carry" / "motivation_trace.csv"):
        t, base = float(r["time"]), float(r["base"])
        if r["driver_id"] in last:
            t0, base0, acted = last[r["driver_id"]]
            assert base >= base0 - 1e-6, r
            after_action += acted
        last[r["driver_id"]] = (t, base, bool(r["executed"]))
    assert after_action > 0
    assert max(int(r["route_changes_motivated"]) for r in _rows(tmp_path / "carry" / "drivers.csv")) == 1
