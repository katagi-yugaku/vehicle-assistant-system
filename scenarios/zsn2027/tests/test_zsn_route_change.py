"""Phase 3: 経路判断と経路変更（A2, A3, A4, A5, A9, A10, A11, B6, B7, B19）。SUMO を使わない単体 test。"""

from __future__ import annotations

from types import SimpleNamespace

import pytest

from zsn2027sim import runner
from zsn2027sim.agents.Agent import Agent
from zsn2027sim.agents.Shelter import Shelter
from zsn2027sim.agents.VehicleInfo import VehicleInfo
from zsn2027sim.metrics import evacuation_time
from zsn2027sim.sim import arrival
from zsn2027sim.sim import route_change as rc_mod
from zsn2027sim.sim import routing
from zsn2027sim.sim import vehicle_generation as vg

ROUTE_R0 = ("-E1", "E100", "E101", "E102", "E103", "E104", "E105", "E106", "E107", "E2")
ROUTE_R1 = ("-E1", "E100", "E101", "E102", "E103", "E108", "E109", "E140", "E141", "E142", "E143", "E144",
            "E128", "E129", "E130", "E3")


def _agent(vid, shelter="ShelterA_1", edge="E2"):
    a = Agent(vehID=vid, target_shelter=shelter, route_change_threshold=4500.0, wrong_way_driving_threshold=5500.0,
              wrong_way_driving_min_motivation_value=float("nan"), vehicle_abandoned_threshold=5000.0,
              normalcy_value_about_tsunami_precursor_info=650.0, normalcy_value_about_route_congestion_info=600.0,
              normalcy_value_about_shelter_full_info=650.0, majority_value_increase=700.0,
              majority_value_decrease=300.0, shelter_occupancy_rate_threshold=float("nan"))
    a.set_near_edgeID_by_target_shelter(edge)
    a.set_candidate_edge_by_shelterID({"ShelterA_1": "E2", "ShelterB_1": "E3"})
    a.init_set_candidate_near_shelter(shelter_edge_by_IDs={"ShelterA_1": "E2", "ShelterB_1": "E3"})
    return a


def _vinfo(vid, shelter="ShelterA_1", edge="E2", comm=True):
    v = VehicleInfo(vehID=vid, target_shelter=shelter, edgeID_connect_target_shelter=edge, create_time=0.0)
    v.set_vehicle_comm_enabled_flag(comm)
    return v


# ---------------- A2 ----------------

@pytest.fixture
def a2_runner(monkeypatch):
    monkeypatch.setattr(runner, "CFG", {"route_evaluation": {"jam_gain_threshold_s": 0.0}})
    monkeypatch.setattr(runner, "ARRIVAL_EDGES", ("E2", "E3"))


def test_a2_no_table_means_no_congestion_info(a2_runner, monkeypatch):
    monkeypatch.setattr(runner, "_has_route_table", lambda v: False)
    monkeypatch.setattr(runner, "evaluate_route", lambda *a: pytest.fail("must not evaluate without a table"))
    assert runner.congestion_info_detected("v", "E101", None, None, None) is False


@pytest.mark.parametrize("gain,expected", [(-5.0, False), (0.0, False), (5.0, True)])
def test_a2_alternative_faster_means_congestion(a2_runner, monkeypatch, gain, expected):
    monkeypatch.setattr(runner, "_has_route_table", lambda v: True)
    monkeypatch.setattr(runner, "evaluate_route",
                        lambda *a: SimpleNamespace(best_candidate=object(), time_gain=gain))
    assert runner.congestion_info_detected("v", "E101", None, None, None) is expected


def test_a2_no_candidate_means_no_congestion(a2_runner, monkeypatch):
    monkeypatch.setattr(runner, "_has_route_table", lambda v: True)
    monkeypatch.setattr(runner, "evaluate_route", lambda *a: SimpleNamespace(best_candidate=None, time_gain=99.0))
    assert runner.congestion_info_detected("v", "E101", None, None, None) is False


def test_a2_detection_returns_bool_without_side_effects():
    """判定関数（runner.congestion_info_detected）は setRoute などの TraCI の書き込みを呼ばない。"""
    import ast
    import inspect
    tree = ast.parse(inspect.getsource(runner.congestion_info_detected))
    calls = {ast.unparse(n.func) for n in ast.walk(tree) if isinstance(n, ast.Call)}
    assert not [c for c in calls if c.startswith("traci.")]


# ---------------- A9 / A10 / A11 ----------------

def test_a9_pedestrians_do_not_use_vehicle_capacity():
    s = Shelter(shelterID="ShelterA_1", capacity=100, near_edgeID="E2")
    for i in range(50):
        s.add_arrival_vehID(f"v{i}")
    s.update_congestion_rate()
    before = s.get_congestion_rate()
    for i in range(30):
        s.add_arrival_pedestrian(f"ped_v{i}_0")
    s.update_congestion_rate()
    assert before == 0.5 and s.get_congestion_rate() == 0.5
    assert len(s.get_arrival_pedestrian_list()) == 30


def test_a10_a11_vehicle_arrival_updates_table_with_actual_time(monkeypatch):
    fake = SimpleNamespace(
        simulation=SimpleNamespace(getTime=lambda: 900.0),
        vehicle=SimpleNamespace(setSpeed=lambda *a: None, getDeparture=lambda v: 500.0, getRoute=lambda v: ROUTE_R0),
    )
    monkeypatch.setattr(arrival, "traci", fake)
    monkeypatch.setattr(arrival, "TRAVEL_TIME_OFFSET", 0.0)
    monkeypatch.setattr(arrival, "ARRIVAL_RECORDER", None)
    monkeypatch.setattr(evacuation_time, "AVG_WINDOW_S", 300.0)
    monkeypatch.setattr(evacuation_time, "AVG_WINDOW_MIN_SAMPLES", 3)
    shelter = Shelter(shelterID="ShelterA_1", capacity=100, near_edgeID="E2")
    agent, info = _agent("init_ShelterA_1_0"), _vinfo("init_ShelterA_1_0")
    agent.set_created_time(500.0)
    arrival.handle_arrival("init_ShelterA_1_0", info, agent, shelter, [shelter], [], {}, [])
    evacuation_time.calculate_avg_evac_time_by_route([shelter], current_time=900.0)
    assert shelter.get_avg_evac_time_by_route()[ROUTE_R0]["avg_time"] == 400.0   # 900 − 500（100 s を引かない）
    assert shelter.get_arrival_vehID_list() == ["init_ShelterA_1_0"]


# ---------------- A4 / A5 / B19 ----------------

@pytest.mark.parametrize("field", vg.TRANSFERRED_VEHICLE_INFO_FIELDS)
def test_a5_each_vehicle_info_field_is_transferred_and_not_shared(field):
    old, new = _vinfo("old", comm=False), _vinfo("new")
    old.record_direct_shelter_information(
        shelter_id="ShelterA_1", congestion=1.0, avg_evac_time_by_route={ROUTE_R0: {"avg_time": 300.0, "vehicles": 3}},
        current_time=100.0, communication_round=10)
    old.record_direct_tsunami_precursor_information(detected_time=650.0, communication_round=66, source_id="old")
    old.set_approach_edge_dict({"x": ["E1"]})
    vg.transfer_vehicle_info_state(old, new)
    assert getattr(new, field) == getattr(old, field)
    value = getattr(new, field)
    if isinstance(value, (dict, list)):
        assert value is not getattr(old, field)


class _FakeTraci:
    def __init__(self):
        self.added, self.removed, self.routes = [], [], {}
        self.exceptions = SimpleNamespace(TraCIException=RuntimeError)
        outer = self
        self.simulation = SimpleNamespace(
            findRoute=lambda a, b: SimpleNamespace(edges=("-E106", "-E105", "-E104", "E108", "E109", "E3")),
            getTime=lambda: 1200.0)
        self.vehicle = SimpleNamespace(
            getLanePosition=lambda v: 50.0, getLaneID=lambda v: "E106_1", remove=lambda v: outer.removed.append(v),
            add=lambda **kw: outer.added.append(kw), setParkingAreaStop=lambda **kw: None,
            getRoute=lambda v: outer.routes.get(v, ROUTE_R0))
        self.lane = SimpleNamespace(getLength=lambda l: 189.1)
        self.route = SimpleNamespace(add=lambda routeID, edges: outer.routes.__setitem__("route:" + routeID, edges))


def test_a4_a5_uturn_vehicle_state(monkeypatch):
    fake = _FakeTraci()
    monkeypatch.setattr(vg, "traci", fake)
    monkeypatch.setattr(rc_mod, "traci", fake)
    monkeypatch.setattr(vg, "VEHICLE_TYPE_ID", "zsn_car")
    monkeypatch.setattr(vg, "get_opposite_edgeID_by_edgeID", lambda edgeID: "-E106" if edgeID == "E106" else edgeID)
    old_id = "init_ShelterA_1_5"
    agent, info = _agent(old_id), _vinfo(old_id, comm=False)
    agents, infos = {old_id: agent}, {old_id: info}
    manager = rc_mod.RouteChangeManager(shelter_by_entrance_edge={"E2": "ShelterA_1", "E3": "ShelterB_1"},
                                        agent_by_vehID_dict=agents, vehInfo_by_vehID_dict=infos,
                                        agent_list=[agent], vehInfo_list=[info])
    ok, new_id, before, after, err = manager.execute_generated_vehicle_route_change(
        target_vehID=old_id, vehInfo_by_target_vehID=info, agent_by_target_vehID=agent,
        from_edgeID="-E106", new_shelterID="ShelterB_1", to_edgeID="E3")
    assert ok and new_id == "newveh_ShelterB_1_5_0" and err is None
    assert fake.added[0]["typeID"] == "zsn_car"
    # 真向かい: -E106 の長さ（fake では 189.1）×（1 − 50 / 189.1）= 139.1 m
    assert fake.added[0]["departPos"] == pytest.approx(139.1)
    assert vg.LAST_UTURN_PLACEMENT["placement"] == "mirrored"
    manager.mark_success(logical_vehicle_id=manager.logical_id(old_id), sumo_vehicle_id_before=old_id,
                         sumo_vehicle_id_after=new_id, agent=agent, decision_time=1200.0, execution_time=1200.0,
                         reason="motivation", from_edge_id="-E106", target_shelter_id="ShelterB_1",
                         route_before=before, route_after=after, change_type="uturn")
    new_agent, new_info = agents[new_id], infos[new_id]
    assert old_id not in agents and old_id not in infos
    assert new_agent.get_agent_action_name() == "rc"                 # A4: 周囲から rc として数えられる
    assert new_agent.get_evacuation_route_changed_flg() is True      # A4: 再び経路変更しない
    assert new_info.get_vehicle_comm_enabled_flag() is False         # A5: 通信可否が True に戻らない
    assert manager.counts()["route_change_by_motivation"] == 1       # 1 だけ増える
    assert manager.logical_id(new_id) == old_id
    with pytest.raises(AssertionError):                              # 同じ運転者の決意による変更は 1 回だけ
        manager.mark_success(logical_vehicle_id=old_id, sumo_vehicle_id_before=new_id, sumo_vehicle_id_after=None,
                             agent=new_agent, decision_time=1300.0, execution_time=1300.0, reason="motivation",
                             from_edge_id="E3", target_shelter_id="ShelterB_1", route_before=(), route_after=(),
                             change_type="route_change")


def test_b19_failed_generation_is_not_counted(monkeypatch):
    fake = _FakeTraci()
    fake.simulation.findRoute = lambda a, b: SimpleNamespace(edges=())
    monkeypatch.setattr(vg, "traci", fake)
    monkeypatch.setattr(rc_mod, "traci", fake)
    monkeypatch.setattr(vg, "get_opposite_edgeID_by_edgeID", lambda edgeID: edgeID)
    old_id = "init_ShelterA_1_5"
    agent, info = _agent(old_id), _vinfo(old_id)
    manager = rc_mod.RouteChangeManager(shelter_by_entrance_edge={"E2": "ShelterA_1", "E3": "ShelterB_1"},
                                        agent_by_vehID_dict={old_id: agent}, vehInfo_by_vehID_dict={old_id: info},
                                        agent_list=[agent], vehInfo_list=[info])
    ok, new_id, before, after, err = manager.execute_generated_vehicle_route_change(
        target_vehID=old_id, vehInfo_by_target_vehID=info, agent_by_target_vehID=agent,
        from_edgeID="-E106", new_shelterID="ShelterB_1", to_edgeID="E3")
    assert not ok and new_id is None and fake.removed == []           # 車両を消さない
    manager.mark_failure(logical_vehicle_id=old_id, sumo_vehicle_id=old_id, decision_time=1.0, reason="motivation",
                         from_edge_id="-E106", target_shelter_id="ShelterA_1", route_before=before, failure_reason=err)
    counts = manager.counts()
    assert counts["route_change_events_success"] == 0 and counts["route_change_events_failed"] == 1
    assert agent.get_evacuation_route_changed_flg() is False


def test_d9_forced_change_after_motivated_change_is_allowed_and_counted_separately():
    a = _agent("init_ShelterA_1_1")
    manager = rc_mod.RouteChangeManager(shelter_by_entrance_edge={}, agent_by_vehID_dict={}, vehInfo_by_vehID_dict={},
                                        agent_list=[], vehInfo_list=[])
    common = dict(logical_vehicle_id="1", sumo_vehicle_id_before="x", sumo_vehicle_id_after=None, agent=a,
                  decision_time=1.0, execution_time=1.0, from_edge_id="E1", target_shelter_id="S",
                  route_before=(), route_after=(), change_type="route_change")
    manager.mark_success(reason="motivation", **common)
    manager.mark_success(reason="shelter_full", **common)
    c = manager.counts()
    assert c["route_change_by_motivation"] == 1 and c["route_change_forced_shelter_full"] == 1
    manager.assert_consistency()


# ---------------- A3 ----------------

def test_a3_forward_change_starts_at_current_edge_and_updates_destination(monkeypatch):
    applied = {}
    fake = SimpleNamespace(
        exceptions=SimpleNamespace(TraCIException=RuntimeError),
        vehicle=SimpleNamespace(
            getRoute=lambda v: applied.get("route", ROUTE_R0),
            setRoute=lambda v, edges: applied.__setitem__("route", tuple(edges)),
            setParkingAreaStop=lambda **kw: applied.__setitem__("stop", kw["stopID"]),
            setColor=lambda *a: None))
    monkeypatch.setattr(rc_mod, "traci", fake)
    monkeypatch.setattr(routing, "SHELTER_BY_ENTRANCE_EDGE", {"E2": "ShelterA_1", "E3": "ShelterB_1"})
    manager = rc_mod.RouteChangeManager(shelter_by_entrance_edge={"E2": "ShelterA_1", "E3": "ShelterB_1"},
                                        agent_by_vehID_dict={}, vehInfo_by_vehID_dict={}, agent_list=[], vehInfo_list=[])
    ok, before, after, err, shelter_id = manager.execute_set_route_edges(
        vehID="v", current_edgeID="E101", route_edges_for_sumo=ROUTE_R1[2:])
    assert ok and err is None
    assert after[0] == "E101" and after == ROUTE_R1[2:]              # 代替経路が現在 edge から始まる
    assert applied["stop"] == "ShelterB_1" and shelter_id == "ShelterB_1"
    agent, info = _agent("v"), _vinfo("v")
    routing.update_target_after_forward_change(agent, info, after, expected_shelter_id="ShelterB_1")
    assert (agent.get_target_shelter(), agent.get_near_edgeID_by_target_shelter()) == ("ShelterB_1", "E3")
    assert (info.get_target_shelter(), info.get_edgeID_connect_target_shelter()) == ("ShelterB_1", "E3")


def test_a3_route_ending_elsewhere_is_rejected(monkeypatch):
    fake = SimpleNamespace(exceptions=SimpleNamespace(TraCIException=RuntimeError),
                           vehicle=SimpleNamespace(getRoute=lambda v: ROUTE_R0))
    monkeypatch.setattr(rc_mod, "traci", fake)
    manager = rc_mod.RouteChangeManager(shelter_by_entrance_edge={"E2": "ShelterA_1"}, agent_by_vehID_dict={},
                                        vehInfo_by_vehID_dict={}, agent_list=[], vehInfo_list=[])
    ok, *_ = manager.execute_set_route_edges(vehID="v", current_edgeID="E101", route_edges_for_sumo=ROUTE_R1[2:])
    assert not ok


# ---------------- B6 / B7 ----------------

class _HeadOnTraci:
    def __init__(self, others):
        self.speeds = {}
        self.exceptions = SimpleNamespace(TraCIException=RuntimeError)
        pos = {"ww": (0.0, 0.0), **{k: v[0] for k, v in others.items()}}
        ang = {"ww": 0.0, **{k: v[1] for k, v in others.items()}}
        lanes = {"ww": "E101_2", **{k: "-E101_1" for k in others}}
        outer = self
        self.vehicle = SimpleNamespace(
            getLaneID=lambda v: lanes[v], getPosition=lambda v: pos[v], getAngle=lambda v: ang[v],
            setSpeed=lambda v, s: outer.speeds.__setitem__(v, s), setColor=lambda *a: None)
        self.edge = SimpleNamespace(getLastStepVehicleIDs=lambda e: tuple(others))


@pytest.mark.parametrize("position,angle,expected", [
    ((0.0, 40.0), 180.0, True),     # 前方 40 m から向かってくる
    ((0.0, -40.0), 180.0, False),   # 後方
    ((0.0, 60.0), 180.0, False),    # 50 m より遠い（D7）
    ((0.0, 40.0), 0.0, False),      # 同じ向き
])
def test_b6_b7_head_on(monkeypatch, position, angle, expected):
    fake = _HeadOnTraci({"other": (position, angle)})
    monkeypatch.setattr(runner, "traci", fake)
    monkeypatch.setattr(runner, "get_opposite_edgeID_by_edgeID", lambda e: "-E101")
    monkeypatch.setattr(runner, "CFG", {"behavior": {"wrong_way_lane_index": 2, "head_on_opposite_lane_index": 1,
                                                    "head_on_distance": 50.0, "wrong_way_slow_duration": 15.0,
                                                    "wrong_way_slow_speed": 2.0}})
    monkeypatch.setattr(runner, "HEAD_ON_UNTIL", {})
    runner.detect_head_on("ww", "E101", 100.0)
    runner.apply_head_on_slowdown(["ww", "other"], 100.0)
    if expected:
        assert fake.speeds == {"ww": 2.0, "other": 2.0}               # 両車両とも 2.0 m/s
        runner.apply_head_on_slowdown(["ww", "other"], 116.0)        # 15 s 後に解除
        assert fake.speeds == {"ww": -1, "other": -1}
    else:
        assert fake.speeds == {}


def test_b8_b9_values(base_config_path):
    from zsn2027sim.config import load_config
    cfg = load_config(base_config_path)
    assert cfg["slope_control"]["v_free"] == 6.0 and cfg["slope_control"]["v_min"] == 2.5   # v5 6.3 節
    assert cfg["communication"]["shelter_full_threshold"] == 1.0
    assert cfg["behavior"]["wrong_way_slow_speed"] == 2.0
    assert cfg["route_evaluation"]["travel_time_offset"] == 0.0


# ---------------- U ターンの位置（真向かい）と強制 U ターンの判定位置（2026-12-27 決定） ----------------

def test_mirrored_position_same_length():
    assert vg.mirrored_position(120.0, 189.1, 189.1) == pytest.approx(69.1)   # E106 の 120 m → -E106 の 69.1 m


def test_mirrored_position_different_length_uses_same_fraction():
    # E108 176.4 m の 88.2 m（中央）→ -E108 171.8 m の中央 85.9 m
    assert vg.mirrored_position(88.2, 176.4, 171.8) == pytest.approx(85.9)


def test_mirrored_position_is_kept_inside_the_lane():
    assert vg.mirrored_position(0.0, 100.0, 100.0) == pytest.approx(99.9)    # lane の長さ未満
    assert vg.mirrored_position(100.0, 100.0, 100.0) == 0.0


def test_uturn_depart_position_cases():
    common = dict(current_edge="E106", current_edge_length=189.1, position_on_current_edge=120.0,
                  new_first_edge_length=189.1)
    assert vg.uturn_depart_position(new_first_edge="-E106", opposite_of_current="-E106", **common) == \
        (pytest.approx(69.1), "mirrored")
    assert vg.uturn_depart_position(new_first_edge="E106", opposite_of_current="E106", **common) == \
        (120.0, "same_edge")                                                     # 反対方向の edge がない
    assert vg.uturn_depart_position(new_first_edge="E108", opposite_of_current="-E106", **common) == \
        (0.0, "route_start")


def test_forced_uturn_check_distance(monkeypatch, base_config_path):
    from zsn2027sim.config import load_config
    monkeypatch.setattr(runner, "CFG", load_config(base_config_path))
    shelter = SimpleNamespace(get_position=lambda: (0.0, 0.0))
    for distance, expected in [(99.0, True), (100.0, True), (150.0, False)]:
        monkeypatch.setattr(runner, "get_vehicle_position_cached", lambda v, step_cache=None, d=distance: (d, 0.0))
        assert runner.within_shelter_check_distance("v", shelter, None) is expected


def test_known_full_shelter_is_not_a_candidate(monkeypatch):
    """2027-01-01 決定: 運転者が満杯と知っている別の避難地は候補にしない。知らなければ候補に残る。"""
    from types import SimpleNamespace

    import zsn2027sim.runner as runner

    def info(rate):
        return SimpleNamespace(has_shelter_full_info=lambda shelterID, threshold: shelterID == "A" and rate >= threshold)

    def allowed(rate, *, target="B", enabled=True):
        monkeypatch.setattr(runner, "CFG", {"route_evaluation": {"exclude_known_full_shelters": enabled,
                                                                 "uturn_allowed_edges": ["E129"]},
                                            "communication": {"shelter_full_threshold": 1.0}})
        monkeypatch.setattr(runner, "_CURRENT_EVALUATION_EDGE", "E129")
        monkeypatch.setattr(runner, "_CURRENT_EVALUATION_TARGET", target)
        monkeypatch.setattr(runner, "_CURRENT_EVALUATION_VEHINFO", info(rate))
        return runner._uturn_candidate_filter("v", SimpleNamespace(shelter_id="A", maneuver_type="uturn"))

    assert not allowed(1.0)
    assert allowed(0.99)                  # 満杯ではない
    assert allowed(1.0, enabled=False)    # それまでの動作
    assert allowed(1.0, target="A")       # 今の目的地への別経路は対象外
