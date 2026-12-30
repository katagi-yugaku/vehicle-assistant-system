"""Phase 3: 情報伝達（A12, B10–B16, D6, D11, D16）。SUMO を使わない単体 test。"""

from __future__ import annotations

import pytest

from zsn2027sim.agents import VehicleInfo as vi_mod
from zsn2027sim.agents.VehicleInfo import VehicleInfo
from zsn2027sim.sim.communication import execute_v2v_communication_round

ROUTE_A = ("-E1", "E100", "E101", "E102", "E103", "E104", "E105", "E106", "E107", "E2")
ROUTE_B = ("E1", "E120", "E121", "E122", "E123", "E124", "E125", "E126", "E127", "E128", "E129", "E130", "E3")


@pytest.fixture
def zsn_flags(monkeypatch):
    monkeypatch.setattr(vi_mod, "TSUNAMI_PREFER_NEWER", True)
    monkeypatch.setattr(vi_mod, "ROUTE_TABLE_PER_SHELTER", True)
    monkeypatch.setattr(vi_mod, "ROUTE_INFO_TTL_S", None)


def _veh(vid, comm=True):
    v = VehicleInfo(vehID=vid, target_shelter="ShelterA_1", edgeID_connect_target_shelter="E2", create_time=0.0)
    v.set_vehicle_comm_enabled_flag(comm)
    return v


def _round(vehicles, positions, mode, rnd, t):
    return execute_v2v_communication_round(
        vehicle_info_by_id=vehicles, positions_by_vehicle_id=positions, communication_range=200.0,
        communication_mode=mode, communication_round=rnd, current_time=t,
    )


def _tsunami_time(v):
    record = v.get_information_record("tsunami_precursor", "tsunami_precursor")
    return None if record is None else record.source_time


def test_a12_newer_sighting_wins_and_values_are_independent(zsn_flags):
    a, b = _veh("a"), _veh("b")
    a.record_direct_tsunami_precursor_information(detected_time=600.0, communication_round=61, source_id="a")
    b.record_direct_tsunami_precursor_information(detected_time=700.0, communication_round=71, source_id="b")
    _round({"a": a, "b": b}, {"a": (0, 0), "b": (50, 0)}, "v2v_dtn", 72, 720.0)
    assert _tsunami_time(a) == 700.0 and _tsunami_time(b) == 700.0
    # (flag, 視認時刻) を 1 組だけ持つ
    assert list(a.get_tsunami_precursor_info().values()) == [[True, 700.0]]
    # 片方を更新しても他方は変わらない（同じ object を共有しない）
    b.record_direct_tsunami_precursor_information(detected_time=750.0, communication_round=76, source_id="b")
    assert _tsunami_time(a) == 700.0 and _tsunami_time(b) == 750.0
    # 古い視認では更新しない
    b.record_direct_tsunami_precursor_information(detected_time=650.0, communication_round=76, source_id="b")
    assert _tsunami_time(b) == 750.0


def test_jip_default_prefers_earlier_sighting(monkeypatch):
    monkeypatch.setattr(vi_mod, "TSUNAMI_PREFER_NEWER", False)
    a, b = _veh("a"), _veh("b")
    a.record_direct_tsunami_precursor_information(detected_time=600.0, communication_round=61, source_id="a")
    b.record_direct_tsunami_precursor_information(detected_time=700.0, communication_round=71, source_id="b")
    _round({"a": a, "b": b}, {"a": (0, 0), "b": (50, 0)}, "v2v_dtn", 72, 720.0)
    assert _tsunami_time(a) == 600.0 and _tsunami_time(b) == 600.0


def _shelter_info(v, shelter, route, avg, t):
    v.record_direct_shelter_information(
        shelter_id=shelter, congestion=0.5, avg_evac_time_by_route={route: {"avg_time": avg, "vehicles": 3}},
        current_time=t, communication_round=int(t // 10),
    )


def _merged_routes(v):
    merged = {}
    for t in sorted(v.get_avg_evac_time_by_route_by_recive_time()):
        merged.update(v.get_avg_evac_time_by_route_by_recive_time()[t])
    return merged


def test_d16_b11_tables_are_kept_per_shelter(zsn_flags):
    a, b = _veh("a"), _veh("b")
    _shelter_info(a, "ShelterA_1", ROUTE_A, 300.0, 100.0)
    _shelter_info(b, "ShelterB_1", ROUTE_B, 400.0, 200.0)
    _round({"a": a, "b": b}, {"a": (0, 0), "b": (50, 0)}, "v2v_dtn", 21, 210.0)
    for v in (a, b):
        routes = _merged_routes(v)
        assert routes[ROUTE_A]["avg_time"] == 300.0 and routes[ROUTE_B]["avg_time"] == 400.0
        assert set(v.get_shelter_congestion_info()) >= {"ShelterA_1", "ShelterB_1"}
    # 避難地 A の新しい表は A の表だけを置き換える
    _shelter_info(a, "ShelterA_1", ROUTE_A, 500.0, 300.0)
    _round({"a": a, "b": b}, {"a": (0, 0), "b": (50, 0)}, "v2v_dtn", 31, 310.0)
    routes = _merged_routes(b)
    assert routes[ROUTE_A]["avg_time"] == 500.0 and routes[ROUTE_B]["avg_time"] == 400.0


def test_p1_single_table_loses_the_other_shelter(monkeypatch):
    """jip_rev の 1 件の表のままだと、別の避難地の表が新しい方で丸ごと置き換わる（P1 の確認）。"""
    monkeypatch.setattr(vi_mod, "ROUTE_TABLE_PER_SHELTER", False)
    monkeypatch.setattr(vi_mod, "ROUTE_INFO_TTL_S", None)
    a, b = _veh("a"), _veh("b")
    _shelter_info(a, "ShelterA_1", ROUTE_A, 300.0, 100.0)
    _shelter_info(b, "ShelterB_1", ROUTE_B, 400.0, 200.0)
    _round({"a": a, "b": b}, {"a": (0, 0), "b": (50, 0)}, "v2v_dtn", 21, 210.0)
    assert ROUTE_A not in _merged_routes(a)


def test_b13_comm_disabled_vehicle_neither_sends_nor_receives(zsn_flags):
    a, c = _veh("a"), _veh("c", comm=False)
    _shelter_info(c, "ShelterA_1", ROUTE_A, 300.0, 100.0)
    b = _veh("b")
    _shelter_info(b, "ShelterB_1", ROUTE_B, 400.0, 200.0)
    _round({"a": a, "b": b, "c": c}, {"a": (0, 0), "b": (50, 0), "c": (20, 0)}, "v2v_dtn", 21, 210.0)
    assert ROUTE_A not in _merged_routes(a)      # c は送らない
    assert ROUTE_B not in _merged_routes(c)      # c は受け取らない
    assert ROUTE_B in _merged_routes(a)


def test_d6_v2v_only_multi_hop_within_round_but_no_carry(zsn_flags):
    vehicles = {k: _veh(k) for k in "abcd"}
    pos = {"a": (0, 0), "b": (150, 0), "c": (300, 0), "d": (2000, 0)}   # a–b–c は連結、a–c は直接届かない
    _shelter_info(vehicles["a"], "ShelterA_1", ROUTE_A, 300.0, 100.0)  # round 10 で直接取得
    _round(vehicles, pos, "v2v_only", 10, 100.0)
    assert ROUTE_A in _merged_routes(vehicles["c"])                     # 同じ回の連結成分には複数 hop で届く
    assert ROUTE_A not in _merged_routes(vehicles["d"])
    # 次の回: d が c の近くに来ても、V2V only では c は受け取った情報を運ばない
    pos2 = {"a": (5000, 0), "b": (6000, 0), "c": (300, 0), "d": (350, 0)}
    _round(vehicles, pos2, "v2v_only", 11, 110.0)
    assert ROUTE_A not in _merged_routes(vehicles["d"])
    # DTN なら運ぶ（Store-Carry-Forward）
    _round(vehicles, pos2, "v2v_dtn", 12, 120.0)
    assert ROUTE_A in _merged_routes(vehicles["d"])


def test_b14_result_does_not_depend_on_vehicle_order(zsn_flags):
    def build():
        vs = {k: _veh(k) for k in "abc"}
        _shelter_info(vs["a"], "ShelterA_1", ROUTE_A, 300.0, 100.0)
        _shelter_info(vs["c"], "ShelterA_1", ROUTE_A, 350.0, 105.0)
        return vs
    pos = {"a": (0, 0), "b": (150, 0), "c": (300, 0)}
    forward, backward = build(), build()
    _round(dict(sorted(forward.items())), pos, "v2v_dtn", 11, 110.0)
    _round(dict(sorted(backward.items(), reverse=True)), pos, "v2v_dtn", 11, 110.0)
    for k in "abc":
        assert _merged_routes(forward[k]) == _merged_routes(backward[k])
        assert _merged_routes(forward[k])[ROUTE_A]["avg_time"] == 350.0   # 新しい表（105 s）


def test_b10_b12_table_keeps_the_shelter_time(zsn_flags):
    a, b = _veh("a"), _veh("b")
    _shelter_info(a, "ShelterA_1", ROUTE_A, 300.0, 100.0)
    _round({"a": a, "b": b}, {"a": (0, 0), "b": (50, 0)}, "v2v_dtn", 50, 500.0)
    record = b.get_information_record("route_average_time", "ShelterA_1")
    assert record.source_time == 100.0          # 避難地から受け取った時刻（JIP の設計）
    assert record.received_time == 500.0
    assert list(b.get_avg_evac_time_by_route_by_recive_time()) == [100.0]
