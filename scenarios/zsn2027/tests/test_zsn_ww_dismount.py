"""逆走車線の終端付近での降車（2026-12-28 決定）。

- 逆走が確定した車両の残りの経路に終端の道路（E130・E107）があれば、lane 2 の終端に停車の予定を入れる
- 終端で停まった車両は降りる。置かれた車両のすぐ後ろで止まった逆走車両も降りる（列の最後尾で降りる）
- 降りた運転者は歩行者になる。車両は残り（速度 0）、運転者のいない車両として扱う（通信・観測・判断から外す）
- 決意による乗り捨ての数には入れない
"""

from __future__ import annotations

from types import SimpleNamespace

import pytest

from zsn2027sim import runner
from zsn2027sim.config import load_config


class _Fake:
    def __init__(self):
        self.stops, self.speeds_set, self.colors, self.persons, self.removed = {}, {}, {}, {}, []
        self.state = {}      # vehID -> dict(route, idx, speed, lane, stopped, leader, edge, pos)
        self.exceptions = SimpleNamespace(TraCIException=RuntimeError)
        st = self.state
        outer = self

        def set_stop(vehID, edgeID, pos, laneIndex, duration):
            if st[vehID].get("stop_fails"):
                raise RuntimeError("too close to brake")
            outer.stops[vehID] = (edgeID, pos, laneIndex, duration)

        self.vehicle = SimpleNamespace(
            getRoute=lambda v: st[v]["route"], getRouteIndex=lambda v: st[v]["idx"],
            setStop=set_stop, getSpeed=lambda v: st[v]["speed"], getLaneID=lambda v: st[v]["lane"],
            isStopped=lambda v: st[v].get("stopped", False), getLeader=lambda v, d: st[v].get("leader"),
            getMinGap=lambda v: 2.5, getRoadID=lambda v: st[v]["lane"].rsplit("_", 1)[0], getLength=lambda v: 4.47,
            remove=lambda v: outer.removed.append(v),
            getLanePosition=lambda v: st[v]["pos"],
            setSpeed=lambda v, s: outer.speeds_set.__setitem__(v, s),
            setColor=lambda v, c: outer.colors.__setitem__(v, c))
        self.lane = SimpleNamespace(getLength=lambda lane: 184.1)
        self.person = SimpleNamespace(
            add=lambda **kw: outer.persons.__setitem__(kw["personID"], kw),
            appendWalkingStage=lambda **kw: outer.persons[kw["personID"]].__setitem__("walk", kw["edges"]),
            getIDList=lambda: list(outer.persons), remove=lambda p: outer.persons.pop(p))


@pytest.fixture
def env(monkeypatch, base_config_path):
    cfg = load_config(base_config_path)
    fake = _Fake()
    monkeypatch.setattr(runner, "CFG", cfg)
    monkeypatch.setattr(runner, "traci", fake)
    for name in ("WW_DISMOUNT_TARGET", "WW_PARKED", "ABANDONED_BLOCKING", "HEAD_ON_UNTIL"):
        monkeypatch.setattr(runner, name, {})
    monkeypatch.setattr(runner, "WW_PARKED_SETTLED", set())
    monkeypatch.setattr(runner, "WW_DISMOUNT_ROWS", [])
    monkeypatch.setattr(runner, "WW_DISMOUNT_STATS", runner.Counter())
    monkeypatch.setattr(runner, "PEDESTRIAN_COUNT", 0)
    monkeypatch.setattr(runner, "VEHICLE_ABANDONMENT_SUCCESS_COUNT", 0)
    vehinfo = SimpleNamespace(get_edgeID_connect_target_shelter=lambda: "E3")
    monkeypatch.setattr(runner, "agent_by_vehID_dict", {v: object() for v in ("a", "b", "c")})
    monkeypatch.setattr(runner, "vehInfo_by_vehID_dict", {v: vehinfo for v in ("a", "b", "c")})
    monkeypatch.setattr(runner, "find_shelter_by_edgeID_connect_target_shelter", lambda e, lst: "ShelterB")
    monkeypatch.setattr(runner, "calculate_remaining_route_distance", lambda **kw: 70.0)
    monkeypatch.setattr(runner._abandonment, "PEDESTRIAN_TYPE_ID", "zsn_ped")
    route = ["E127", "E128", "E129", "E130", "E3"]
    for v in ("a", "b", "c"):
        fake.state[v] = {"route": route, "idx": 2, "speed": 5.0, "lane": "E129_2", "pos": 50.0}
    return cfg, fake


def test_stop_assigned_at_lane2_terminal(env):
    cfg, fake = env
    runner.WW_DISMOUNT_TARGET["a"] = None
    runner.process_ww_dismount(["a"], 1000.0)
    assert fake.stops["a"] == ("E130", 184.1 - 1.0, 2, cfg["simulation"]["end_time"])
    assert runner.WW_DISMOUNT_TARGET["a"] == "E130" and runner.WW_PARKED == {}


def test_stop_retried_when_too_close(env):
    _, fake = env
    fake.state["a"]["stop_fails"] = True
    runner.WW_DISMOUNT_TARGET["a"] = None
    runner.process_ww_dismount(["a"], 1000.0)
    assert runner.WW_DISMOUNT_TARGET["a"] is None and runner.WW_DISMOUNT_STATS["stop_retry"] == 1
    fake.state["a"]["stop_fails"] = False
    runner.process_ww_dismount(["a"], 1001.0)
    assert runner.WW_DISMOUNT_TARGET["a"] == "E130"


def test_no_terminal_on_route_means_no_stop(env):
    _, fake = env
    fake.state["a"]["route"] = ["E101", "E102", "E103", "E104"]
    fake.state["a"]["idx"] = 0
    runner.WW_DISMOUNT_TARGET["a"] = None
    runner.process_ww_dismount(["a"], 1000.0)
    assert fake.stops == {} and runner.WW_DISMOUNT_TARGET["a"] is None


def test_dismount_at_terminal_then_queue_behind(env):
    _, fake = env
    runner.WW_DISMOUNT_TARGET.update({"a": "E130", "b": "E130", "c": "E130"})
    # a: 終端で停車 → 降りる
    fake.state["a"].update(speed=0.0, lane="E130_2", pos=183.1, stopped=True)
    # b: a の後ろで止まっているが、a はまだ置かれていない（同じ step では a が先に処理される）
    fake.state["b"].update(speed=0.0, lane="E130_2", pos=176.1, leader=("a", 0.03))   # 距離は minGap を除いた値
    # c: まだ走っている
    runner.process_ww_dismount(["a", "b", "c"], 1814.0)
    assert set(runner.WW_PARKED) == {"a", "b"}             # a が置かれた直後に、後ろの b も降りる
    rows = {r["sumo_vehicle_id"]: r for r in runner.WW_DISMOUNT_ROWS}
    assert rows["a"]["how"] == "at_terminal" and rows["b"]["how"] == "behind_parked"
    assert rows["b"]["lane_position"] == 176.1 and rows["b"]["walking_distance"] == 70.0
    assert fake.speeds_set == {"a": 0.0, "b": 0.0}                 # 車両は残る（取り除かない）
    assert fake.persons["ped_a_0"]["edgeID"] == "E130" and fake.persons["ped_a_0"]["walk"] == ["E130", "E3"]
    assert runner.VEHICLE_ABANDONMENT_SUCCESS_COUNT == 0              # 乗り捨てとは別に数える
    assert runner._is_driverless("a") and runner._is_driverless("b") and not runner._is_driverless("c")
    assert "c" in runner.WW_DISMOUNT_TARGET


def test_not_dismount_behind_moving_or_far_leader(env):
    _, fake = env
    runner.WW_DISMOUNT_TARGET.update({"b": "E130"})
    runner.WW_PARKED["p"] = 1800.0
    fake.state["b"].update(speed=0.0, lane="E130_2", leader=("x", 0.1))      # 前は置かれた車両ではない
    runner.process_ww_dismount(["b"], 1900.0)
    assert "b" not in runner.WW_PARKED
    fake.state["b"]["leader"] = ("p", 1.5)                                     # 置かれた車両だが 1 m より離れている
    runner.process_ww_dismount(["b"], 1901.0)
    assert "b" not in runner.WW_PARKED
    fake.state["b"].update(speed=0.5, leader=("p", 0.2))                       # まだ動いている
    runner.process_ww_dismount(["b"], 1902.0)
    assert "b" not in runner.WW_PARKED
    fake.state["b"]["speed"] = 0.0
    runner.process_ww_dismount(["b"], 1903.0)
    assert "b" in runner.WW_PARKED


def test_dismount_inside_junction_places_pedestrian_on_next_edge(env):
    # 列が道路の始まりまで伸びると、後続は交差点の中（:J6）で止まる。その場合も降りる
    _, fake = env
    runner.WW_DISMOUNT_TARGET["b"] = "E130"
    runner.WW_PARKED["p"] = 1800.0
    fake.state["b"].update(speed=0.0, lane=":J6_0_0", pos=3.0, leader=("p", 0.05), idx=2)
    runner.process_ww_dismount(["b"], 1905.0)
    assert "b" in runner.WW_PARKED
    person = next(iter(fake.persons.values()))
    assert (person["edgeID"], person["pos"]) == ("E130", 0.0) and person["walk"] == ["E130", "E3"]


def test_disabled_does_nothing(env):
    cfg, fake = env
    cfg["behavior"]["ww_dismount_enabled"] = False
    runner.WW_DISMOUNT_TARGET["a"] = None
    runner.process_ww_dismount(["a"], 1000.0)
    assert fake.stops == {}


class _WWAgent:
    def __init__(self, ww):
        self.ww = ww
        self.flags = {}

    def get_wrong_way_driving_flg(self): return self.ww
    def set_vehicle_abandoned_flg(self, v): self.flags["va"] = v


def test_plan1_leaving_car_in_zone_is_dismount(env, monkeypatch):
    # 案1: 入口の手前の道路の逆走用の車線で、逆走中の車両が乗り捨てを選んだら降車として扱う
    _, fake = env
    called = []
    monkeypatch.setattr(runner, "vehicle_abandant_behavior", lambda **kw: called.append(kw) or (1, "ped", 1.0))
    monkeypatch.setattr(runner, "ABANDONMENT_ROWS", [])
    fake.state["a"].update(lane="E129_2", pos=120.0, speed=3.0)
    ok, reason = runner.abandon_vehicle("a", "E129", None, _WWAgent(True), None, 1700.0)
    assert (ok, reason) == (True, "dismount") and called == []
    assert "a" in runner.WW_PARKED and runner.WW_DISMOUNT_ROWS[0]["how"] == "chose_to_leave"
    assert runner.VEHICLE_ABANDONMENT_SUCCESS_COUNT == 0 and runner.ABANDONMENT_ROWS == []


@pytest.mark.parametrize("lane,edge,ww", [("E129_1", "E129", True),     # 車道にいる
                                          ("E125_2", "E125", True),     # 入口の手前の道路ではない
                                          ("E129_2", "E129", False)])   # 逆走中ではない
def test_plan1_other_cases_stay_abandonment(env, monkeypatch, lane, edge, ww):
    _, fake = env
    monkeypatch.setattr(runner, "vehicle_abandant_behavior", lambda **kw: (kw["PEDESTRIAN_COUNT"] + 1, "ped_x", 5.0))
    monkeypatch.setattr(runner, "ABANDONMENT_ROWS", [])
    fake.state["a"].update(lane=lane, pos=120.0, speed=3.0)
    agent = _WWAgent(ww)
    for name in ("set_wrong_way_driving_flg", "set_evacuation_route_changed_flg", "set_agent_action_name",
                 "set_vehicle_abandoned_time"):
        setattr(agent, name, lambda *a: None)
    ok, reason = runner.abandon_vehicle("a", edge, None, agent, None, 1700.0)
    assert (ok, reason) == (True, "executed") and runner.VEHICLE_ABANDONMENT_SUCCESS_COUNT == 1
    assert "a" not in runner.WW_PARKED


def test_parked_vehicle_blocking_junction_is_removed(env):
    # 置かれた車両が交差点の中、または車体が交差点にはみ出すなら取り除く（本線を止めない）。それ以外は残す
    _, fake = env
    runner.WW_DISMOUNT_TARGET.update({"a": "E130", "b": "E130", "c": "E130"})
    fake.state["a"].update(speed=0.0, lane="E128_2", pos=30.0, stopped=True)        # 十分内側 → 残す
    fake.state["b"].update(speed=0.0, lane="E128_2", pos=1.3, leader=("a", 0.0))     # 車体がはみ出す → 取り除く
    fake.state["c"].update(speed=0.0, lane=":c_0_1", pos=9.6, leader=("b", 0.0), idx=1)  # 交差点の中 → 取り除く
    runner.process_ww_dismount(["a", "b", "c"], 1800.0)
    assert set(runner.WW_PARKED) == {"a", "b", "c"}
    runner.process_ww_dismount(["a", "b", "c"], 1801.0)
    assert fake.removed == ["b", "c"] and runner.WW_DISMOUNT_STATS["vehicle_removed_at_junction"] == 2
    rows = {r["sumo_vehicle_id"]: r for r in runner.WW_DISMOUNT_ROWS}
    assert rows["a"]["vehicle_removed"] is False and rows["b"]["vehicle_removed"] is True


def test_dismount_at_junction_entry_when_queue_reaches_next_edge(env):
    # 列が次の道路の始まりまで伸び、交差点の先に入れずに道路の終わりで止まった逆走車両は、その場で降りる
    _, fake = env
    runner.WW_DISMOUNT_TARGET["b"] = "E130"
    runner.WW_PARKED["p"] = 1800.0
    fake.state["b"].update(speed=0.0, lane="E144_2", pos=183.09, leader=("p", 17.5))   # lane の長さは 184.1（fake）。停止線の約 1 m 手前で止まる
    runner.process_ww_dismount(["b"], 1990.0)
    assert "b" in runner.WW_PARKED and runner.WW_DISMOUNT_ROWS[-1]["how"] == "at_junction_entry"


def test_no_entry_dismount_away_from_lane_end_or_far_leader(env):
    _, fake = env
    runner.WW_DISMOUNT_TARGET["b"] = "E130"
    runner.WW_PARKED["p"] = 1800.0
    fake.state["b"].update(speed=0.0, lane="E144_2", pos=150.0, leader=("p", 17.5))   # 道路の途中（信号待ちなど）
    runner.process_ww_dismount(["b"], 1990.0)
    assert "b" not in runner.WW_PARKED
    fake.state["b"].update(pos=183.5, leader=("p", 40.0))                              # 置かれた車両が遠い
    runner.process_ww_dismount(["b"], 1991.0)
    assert "b" not in runner.WW_PARKED
