"""Phase 2: 行動モデル（A1, A6, A7, A8, A17, B17, B18, B20, C1, D2, D14, Q2, 案C）。SUMO を使わない単体 test。"""

from __future__ import annotations

import ast
import inspect
from types import SimpleNamespace

import numpy as np
import pytest

from zsn2027sim import runner
from zsn2027sim.config import load_config
from zsn2027sim.core import behavior_model as bm
from zsn2027sim.core.motivation import generate_info_activation_dict, multiply_time_dict


# ---------------- A1・D2 ----------------

@pytest.mark.parametrize("mean,sd", [(700.0, 150.0), (300.0, 120.0), (200.0, 150.0), (650.0, 500.0)])
def test_a1_d2_draws(mean, sd):
    rng = np.random.default_rng(12345)
    z = rng.standard_normal(10_000)
    before = mean + sd * z                                           # 切断前 = N(mean, sd²)
    after = np.array([bm.truncated_normal_from_z(v, mean, sd, 0.0) for v in z])
    assert abs(before.mean() - mean) < 0.03 * sd * 4 and abs(before.std() - sd) / sd < 0.03
    assert after.min() >= 0.0                                         # 切断後に負の値がない
    print(f"N({mean},{sd}^2): before mean={before.mean():.1f} sd={before.std():.1f}, "
          f"after mean={after.mean():.1f} (negative before: {(before < 0).mean():.1%})")
    if (mean, sd) == (200.0, 150.0):
        assert 222.0 < after.mean() < 232.0                           # 切断で平均は約 227 になる


def test_a1_runner_uses_mean_and_sd(base_config_path):
    """DICOMO2026 実装の normal(mean − sd, mean + sd) ではなく N(mean, sd²)。"""
    from zsn2027sim.sim.initialization import draw_agent_attributes
    cfg = load_config(base_config_path)
    rng = np.random.default_rng(7)
    draws = [draw_agent_attributes(cfg["attributes"]["active"], rng, None)["U"] for _ in range(10_000)]
    assert abs(np.mean(draws) - 700.0) < 10.0 and abs(np.std(draws) - 150.0) < 6.0


# ---------------- A6 ----------------

def test_a6_majority_equation():
    U, D = 700.0, 300.0
    assert bm.majority_term(7, 9, U, D) == 5 * U                     # 上限 5 人分
    assert bm.majority_term(2, 3, U, D) == 2 * U
    assert bm.majority_term(0, 3, U, D) == -D                        # 周りに人がいて誰も行動していない
    assert bm.majority_term(0, 0, U, D) == 0.0                       # 誰もいない
    assert bm.majority_term(0, 3, U, D, m_min=-100.0) == -100.0      # M_min を使う場合
    with pytest.raises(ValueError):
        bm.majority_term(4, 3, U, D)


def test_a6_no_communication_dependence_and_no_clamp():
    """式6・式4 は通信可否を引数に取らず、runner の計算も通信可否を見ない。B + M < 0 の切り上げもない。"""
    assert "comm" not in inspect.signature(bm.majority_term).parameters
    assert "comm" not in inspect.signature(bm.information_term).parameters
    source = inspect.getsource(runner.compute_motivations)
    assert "get_vehicle_comm_enabled_flag" not in source
    S = bm.motivations(100.0, {"rc": 0.0, "ww": 0.0, "va": 0.0}, {"rc": -300.0, "ww": 0.0, "va": 0.0})
    assert S["rc"] == -200.0


def test_runner_does_not_use_the_dicomo_motivation_functions():
    tree = ast.parse(inspect.getsource(runner))
    names = {ast.unparse(n.func) for n in ast.walk(tree) if isinstance(n, ast.Call)}
    assert "calculate_motivation_for_evacuation_action" not in names


# ---------------- A7 ----------------

def test_a7_counts_from_one_set_within_radius():
    others = [bm.Observed(30, 40, "rc"),      # 50 m ちょうど（含む）
              bm.Observed(0, 49, ""),         # 行動していない人
              bm.Observed(10, 0, "va"),       # 歩行者（乗り捨てた運転者）
              bm.Observed(0, 51, "rc")]       # 範囲外
    o, n = bm.count_observed(0.0, 0.0, others, 50.0)
    assert o == 3 and n == {"rc": 1, "ww": 0, "va": 1}


# ---------------- A17 ----------------

def test_a17_phi_uses_actual_acquisition_time():
    w_tsu = 650.0
    weighted = {"tsu": multiply_time_dict(generate_info_activation_dict(0.08, 20.0), w_tsu),
                "jam": {0.0: 0.0}, "full": {0.0: 0.0}}
    # 100 s に取得、500 s に渋滞に遭遇 → 500 s の φ は t − T = 400 s の値（式5）
    value = bm.information_term("ww", 500.0, {"tsu": 100.0, "jam": None, "full": None}, weighted)
    assert value == pytest.approx(weighted["tsu"][400.0])
    assert value > 0.99 * w_tsu                                       # DICOMO2026 実装では 0 になっていた


# ---------------- A8 ----------------

def test_a8_smallest_threshold_first_and_fallback():
    S = {"rc": 100.0, "ww": 6000.0, "va": 6000.0}
    theta = {"rc": 4500.0, "ww": 5800.0, "va": 5200.0}
    calls = []

    def ok(action):
        calls.append(action)
        return True, "executed"
    d = bm.choose_and_execute(S, theta, ["rc", "ww", "va"], ok)
    assert d.exceeded == ["va", "ww"] and d.executed == "va" and calls == ["va"]

    calls.clear()

    def va_infeasible(action):
        calls.append(action)
        return (False, "pedestrian not created") if action == "va" else (True, "executed")
    d = bm.choose_and_execute(S, theta, ["rc", "ww", "va"], va_infeasible)
    assert d.executed == "ww" and d.rejected == [("va", "pedestrian not created")] and calls == ["va", "ww"]


def test_a8_unavailable_actions_are_not_tried():
    S = {"rc": 9000.0, "ww": 9000.0, "va": 9000.0}
    theta = {"rc": 1.0, "ww": 2.0, "va": 3.0}
    d = bm.choose_and_execute(S, theta, ["va"], lambda a: (True, "executed"))
    assert d.exceeded == ["va"] and d.executed == "va"


# ---------------- runner の行動（TraCI は fake） ----------------

class _FakeTraci:
    def __init__(self, lane="E101_1", lanes=3):
        self.removed, self.speeds, self.modes, self.types = [], {}, {}, {}
        self.lane = lane
        self.exceptions = SimpleNamespace(TraCIException=RuntimeError)
        outer = self
        self.vehicle = SimpleNamespace(
            getLanePosition=lambda v: 42.0, remove=lambda v: outer.removed.append(v),
            setSpeed=lambda v, s: outer.speeds.__setitem__(v, s),
            changeLane=lambda **kw: None, getLaneID=lambda v: outer.lane,
            setLaneChangeMode=lambda v, m: outer.modes.__setitem__(v, m),
            setType=lambda v, t: outer.types.__setitem__(v, t))
        self.edge = SimpleNamespace(getLaneNumber=lambda e: lanes)


class _Agent:
    def __init__(self):
        self.flags = {}
        self.action = ""

    def set_vehicle_abandoned_flg(self, v): self.flags["va"] = v
    def set_wrong_way_driving_flg(self, v): self.flags["ww"] = v
    def get_wrong_way_driving_flg(self): return self.flags.get("ww", False)
    def set_evacuation_route_changed_flg(self, v): self.flags["rc"] = v
    def set_agent_action_name(self, a): self.action = a
    def get_agent_action_name(self): return self.action
    def set_vehicle_abandoned_time(self, t): self.flags["t"] = t


@pytest.fixture
def behavior_runner(monkeypatch, base_config_path):
    cfg = load_config(base_config_path)
    monkeypatch.setattr(runner, "CFG", cfg)
    for name in ("ABANDONED_BLOCKING", "WW_PENDING", "HEAD_ON_UNTIL"):
        monkeypatch.setattr(runner, name, {})
    monkeypatch.setattr(runner, "ABANDONMENT_ROWS", [])
    monkeypatch.setattr(runner, "ABANDON_STATS", runner.Counter())
    monkeypatch.setattr(runner, "WW_STATS", runner.Counter())
    monkeypatch.setattr(runner, "VEHICLE_ABANDONMENT_SUCCESS_COUNT", 0)
    monkeypatch.setattr(runner, "WRONG_WAY_SUCCESS_COUNT", 0)
    monkeypatch.setattr(runner, "PEDESTRIAN_COUNT", 0)
    return cfg


def test_b17_failed_pedestrian_creation_keeps_the_driver(behavior_runner, monkeypatch):
    fake = _FakeTraci()
    monkeypatch.setattr(runner, "traci", fake)
    monkeypatch.setattr(runner, "vehicle_abandant_behavior", lambda **kw: (kw["PEDESTRIAN_COUNT"], None, None))
    agent = _Agent()
    ok, reason = runner.abandon_vehicle("init_ShelterA_1_3", "E101", None, agent, None, 900.0)
    assert not ok and reason == "pedestrian not created"
    assert fake.removed == [] and runner.VEHICLE_ABANDONMENT_SUCCESS_COUNT == 0 and not agent.flags


def test_case_c_blocks_then_removes_and_b20_records(behavior_runner, monkeypatch):
    behavior_runner["behavior"]["abandoned_after_block"] = "remove"            # 路肩に残す規則は test_zsn_v5.py
    fake = _FakeTraci()
    monkeypatch.setattr(runner, "traci", fake)
    monkeypatch.setattr(runner, "vehicle_abandant_behavior",
                        lambda **kw: (kw["PEDESTRIAN_COUNT"] + 1, "ped_init_ShelterA_1_3_0", 812.5))
    agent = _Agent()
    ok, _ = runner.abandon_vehicle("init_ShelterA_1_3", "E101", None, agent, None, 900.0)
    assert ok and runner.VEHICLE_ABANDONMENT_SUCCESS_COUNT == 1 and agent.action == "va"
    assert fake.speeds == {"init_ShelterA_1_3": 0.0} and fake.removed == []   # その場で停止して塞ぐ
    assert runner.ABANDONED_BLOCKING == {"init_ShelterA_1_3": 960.0}           # 60 s 後に取り除く
    row = runner.ABANDONMENT_ROWS[0]
    assert (row["abandoned_time"], row["walking_distance"], row["driver_id"]) == (900.0, 812.5, "3")
    assert runner.release_abandoned_vehicles(["init_ShelterA_1_3"], 959.0) is False
    assert runner.release_abandoned_vehicles(["init_ShelterA_1_3"], 960.0) is True
    assert fake.removed == ["init_ShelterA_1_3"] and runner.ABANDONED_BLOCKING == {}


def test_case_c_zero_duration_removes_immediately(behavior_runner, monkeypatch):
    fake = _FakeTraci()
    monkeypatch.setattr(runner, "traci", fake)
    behavior_runner["behavior"]["abandoned_block_duration"] = 0.0
    behavior_runner["behavior"]["abandoned_after_block"] = "remove"
    monkeypatch.setattr(runner, "vehicle_abandant_behavior", lambda **kw: (1, "ped_x_0", 10.0))
    ok, _ = runner.abandon_vehicle("init_ShelterA_1_4", "E101", None, _Agent(), None, 900.0)
    assert ok and fake.removed == ["init_ShelterA_1_4"] and runner.ABANDONED_BLOCKING == {}


def test_b18_wrong_way_counted_only_after_lane_change(behavior_runner, monkeypatch):
    behavior_runner["behavior"].update(wrong_way_start_clear_distance=0.0, reset_after_action=False)   # v5 の規則は test_zsn_v5.py
    fake = _FakeTraci(lane="E101_1")
    monkeypatch.setattr(runner, "traci", fake)
    agent = _Agent()
    monkeypatch.setattr(runner, "agent_by_vehID_dict", {"v": agent})
    ok, reason = runner.request_wrong_way("v", "E101", 100.0)
    assert ok and reason == "requested" and runner.WRONG_WAY_SUCCESS_COUNT == 0
    assert fake.types == {"v": "zsn_car_ww"}                         # 地図 v2（案 A）: 逆走用の車種に切り替えてから移る
    runner.confirm_wrong_way(["v"], 101.0)                           # まだ移っていない
    assert "v" in runner.WW_PENDING and not agent.get_wrong_way_driving_flg()
    fake.lane = "E101_2"
    runner.confirm_wrong_way(["v"], 103.0)                           # 移った → 成功
    assert runner.WRONG_WAY_SUCCESS_COUNT == 1 and agent.get_wrong_way_driving_flg() and agent.action == "ww"


def test_b18_not_moved_is_rejected(behavior_runner, monkeypatch):
    behavior_runner["behavior"]["wrong_way_start_clear_distance"] = 0.0
    fake = _FakeTraci(lane="E101_1")
    monkeypatch.setattr(runner, "traci", fake)
    agent = _Agent()
    monkeypatch.setattr(runner, "agent_by_vehID_dict", {"v": agent})
    runner.request_wrong_way("v", "E101", 100.0)
    runner.confirm_wrong_way(["v"], 110.0)                           # 10 s たっても移らない → 棄却
    assert runner.WRONG_WAY_SUCCESS_COUNT == 0 and not agent.get_wrong_way_driving_flg()
    assert runner.WW_STATS["rejected_not_moved"] == 1 and "v" not in runner.WW_PENDING
    assert fake.types == {"v": "zsn_car"}                            # 移れなかったら通常の車種に戻す


def test_b18_edge_without_wrong_way_lane_is_infeasible(behavior_runner, monkeypatch):
    fake = _FakeTraci(lanes=2)                                       # -E100 などは lane 2 がない（A7 の例外の原因。E122 は地図 v2 で足した）
    monkeypatch.setattr(runner, "traci", fake)
    assert runner.request_wrong_way("v", "-E100", 100.0) == (False, "no wrong-way lane on this edge")
    assert fake.types == {}                                          # 車種は切り替えない


def test_c1_reset_can_be_switched_off(behavior_runner):
    assert behavior_runner["behavior"]["reset_after_action"] is True       # v5 2.1 節（それまでは OFF）
    behavior_runner["behavior"]["reset_after_action"] = False

    class Spy:
        def set_encounted_congestion_time(self, t):
            raise AssertionError("must not reset")
    runner.reset_motivation_after_action(Spy(), 100.0)


def test_decided_values(base_config_path):
    cfg = load_config(base_config_path)
    assert cfg["behavior"]["full_shelter_check_threshold"] == 1.0          # Q2
    assert cfg["information"]["direct_sighting_requires_comm"] is False   # D14
    assert cfg["behavior"]["abandoned_block_duration"] == 60.0             # D15（案C）
    assert cfg["behavior_model"]["use_majority_m_min"] is False            # D3
    assert set(cfg["attributes_truncation"]["applies_to"]) == {"U", "D", "w_tsu", "w_jam", "w_full"}  # D2
