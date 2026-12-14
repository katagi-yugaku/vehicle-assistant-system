"""改訂 v3(2026-12-14)の単体テスト(traci を使わない)。

    cd scenarios/jip_rev && python3 -m pytest tools/tests -q

対象:route_change_policy = "per_junction"(判断地点の対応・走った edge を含む候補の除外・同調 1 回)、
route_info_ttl_s(有効判定・DTN の転送の除外)、フラグの既定値と検査、tls_layout = "paper_x" の構成制約。
"""
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "code"))

import pytest  # noqa: E402
from evacsim.sim import revision_options as ro  # noqa: E402
import evacsim.agents.VehicleInfo_round as vir  # noqa: E402
import evacsim.sim.communication_round as cr  # noqa: E402

NET_112_X = ROOT / "code/scenarios/JIP/1-1-2/data/ishinomaki_one_two_one_paper_x.net.xml"
NET_114 = ROOT / "code/scenarios/JIP/1-1-4/data/ishinomaki_one_four_one_paper_tls.net.xml"
X = "918333600"
PRE_X = {"E0", "E1", "E20"}


Y, Z = "2223514512", "2163628490"


def _net_functions(path):
    import sumolib
    net = sumolib.net.readNet(str(path))
    return dict(
        to_junction=lambda e: net.getEdge(e).getToNode().getID(),
        from_junction=lambda e: net.getEdge(e).getFromNode().getID(),
        outgoing_edges=lambda j: [e.getID() for e in net.getNode(j).getOutgoing()],
    )


@pytest.fixture(scope="module")
def tj112():
    return _net_functions(NET_112_X)


@pytest.fixture(scope="module")
def tj114():
    return _net_functions(NET_114)


def policy(fns):
    return ro.PerJunctionRouteChangePolicy(pre_x_edges=PRE_X, x_junction_id=X, **fns)


# ---------------------------------------------------------------- フラグ
def test_defaults_are_original_behaviour():
    o = ro.options_from_config({})
    assert o.route_change_policy == "once" and o.route_info_ttl_s is None and not o.per_junction
    d = o.as_dict()
    # 既定値のときは raw.json の flags に出さない(4e811cf と完全一致させるため)
    assert "route_change_policy" not in d and "route_info_ttl_s" not in d


def test_v3_flags_are_reported_when_set():
    o = ro.options_from_config({"route_change_policy": "per_junction", "majority_follow_mode": "best_maneuver",
                                "communication_mode": "v2v_dtn", "route_info_ttl_s": 300})
    d = o.as_dict()
    assert d["route_change_policy"] == "per_junction" and d["route_info_ttl_s"] == 300.0


@pytest.mark.parametrize("cfg", [
    {"route_change_policy": "twice"},
    {"route_change_policy": "per_junction"},                       # legacy_uturn では使えない
    {"route_info_ttl_s": 0, "communication_mode": "v2v_dtn"},
    {"route_info_ttl_s": -5, "communication_mode": "v2v_dtn"},
    {"route_info_ttl_s": 300},                                     # legacy 通信では使えない
    {"tls_layout": "paper_xy"},
])
def test_invalid_v3_flags(cfg):
    with pytest.raises(ValueError):
        ro.options_from_config(cfg)


def test_tls_x_phase_flag():
    o = ro.options_from_config({})
    assert o.tls_x_phase == "e20_with_a" and "tls_x_phase" not in o.as_dict()
    o = ro.options_from_config({"tls_layout": "paper_x", "tls_x_phase": "returns_together"})
    assert o.as_dict()["tls_x_phase"] == "returns_together"
    for cfg in ({"tls_x_phase": "returns_together"},                       # 信号が original
                {"tls_layout": "paper_xyz", "tls_x_phase": "both"}):
        with pytest.raises(ValueError):
            ro.options_from_config(cfg)


def test_returns_together_tls_files():
    """組み替えた X の現示:現示 1 は E20(linkIndex 4,5)だけ、現示 2 は -E43(0,1)と -E22(2,3)。"""
    import xml.etree.ElementTree as ET
    data = ROOT / "code/scenarios/JIP"
    for add, cfg, net in [
        ("1-1-2/data/tls_paper_x_ret.add.xml", "1-1-2/data/ishinomaki_one_two_one_paper_x_ret.sumocfg",
         "ishinomaki_one_two_one_paper_x.net.xml"),
        ("1-1-2/data/tls_paper_ret.add.xml", "1-1-2/data/ishinomaki_one_two_one_paper_tls_ret.sumocfg",
         "ishinomaki_one_two_one_paper_tls.net.xml"),
        ("1-1-4/data/tls_paper_ret.add.xml", "1-1-4/data/ishinomaki_one_four_one_paper_tls_ret.sumocfg",
         "ishinomaki_one_four_one_paper_tls.net.xml"),
    ]:
        logic = {t.get("id"): [p.get("state") for p in t.iter("phase")]
                 for t in ET.parse(data / add).getroot().iter("tlLogic")}
        assert logic[X] == ["rrrrGG", "rrrryy", "Ggggrr", "yyyyrr"]
        inp = ET.parse(data / cfg).getroot().find("input")
        assert inp.find("net-file").get("value") == net
        assert Path(add).name in inp.find("additional-files").get("value").split(",")
        # 現示の秒数は元と同じ(青 35・黄 8)
        durs = [p.get("duration") for t in ET.parse(data / add).getroot().iter("tlLogic") for p in t.iter("phase")]
        assert set(durs) == {"35", "8"}


def test_demand_flags():
    o = ro.options_from_config({})
    assert o.depart_interval_s is None and o.initial_route_b_share is None
    assert "depart_interval_s" not in o.as_dict() and "initial_route_b_share" not in o.as_dict()
    o = ro.options_from_config({"depart_interval_s": 4.0, "initial_route_b_share": 0.0})
    assert o.as_dict()["depart_interval_s"] == 4.0 and o.as_dict()["initial_route_b_share"] == 0.0
    for cfg in ({"depart_interval_s": 0}, {"initial_route_b_share": 1.5}, {"initial_route_b_share": -0.1}):
        with pytest.raises(ValueError):
            ro.options_from_config(cfg)


def test_paper_x_only_for_two_routes():
    o = ro.options_from_config({"tls_layout": "paper_x"})
    ro.validate_layout(o, "1-1-2")
    with pytest.raises(ValueError):
        ro.validate_layout(o, "1-1-4")


# ---------------------------------------------------------------- 判断地点
def test_pre_x_section_is_one_decision_point(tj112):
    p = policy(tj112)
    for e in ("E0", "E1", "E20"):
        assert p.decision_point("v", e) == "X"
    # 分岐前で 1 回変えたら、E0・E1 のどちらでも変えられない
    p.note_edge("v", "E0")
    assert p.mark_success("v", "E0", "normalcy") == "X"
    p.note_edge("v", "E1")
    assert p.point_used("v", "E0") and p.point_used("v", "E1") and p.point_used("v", "E20")
    with pytest.raises(AssertionError):
        p.mark_success("v", "E1", "normalcy")


def test_post_x_point_is_next_branch(tj112, tj114):
    p4 = policy(tj114)
    # 4 経路:分岐のない junction(1204037875・2177225764 など)を通り抜けて最初の分岐点 Y / Z
    for e in ("E43", "E25", "E7", "E42", "E41", "E38", "E39", "E40"):
        assert p4.decision_point("v", e) == Y, e
    for e in ("E22", "E21", "E18"):
        assert p4.decision_point("v", e) == Z, e
    assert p4.decision_point("v", "E14") == "J3"              # 避難所の入口へ(行き止まり)
    # 2 経路:X の先に分岐はないので、経路ごとに行き止まり(J3 / J10)が判断地点
    p2 = policy(tj112)
    assert {p2.decision_point("v", e) for e in ("E43", "E7", "E41", "E14", "E16")} == {"J3"}
    assert {p2.decision_point("v", e) for e in ("E22", "E18", "E19", "E13")} == {"J10"}
    # U ターンして X に戻る道は判断地点 X
    for p in (p2, p4):
        assert p.decision_point("v", "-E43") == "X" and p.decision_point("v", "-E22") == "X"


def test_internal_edge_uses_previous_normal_edge(tj114):
    p = policy(tj114)
    assert p.decision_point("v", ":918333600_0") is None     # まだどこも走っていない
    p.note_edge("v", "E42")
    p.note_edge("v", ":1204037875_0_0")                       # 内部 edge は記録しない
    assert p.traveled_order["v"] == ["E42"]
    assert p.decision_point("v", ":1204037875_0_0") == Y


def test_one_change_per_point_other_points_allowed(tj114):
    p = policy(tj114)
    p.note_edge("v", "E42")
    p.mark_success("v", "E42", "majority")
    # 12/14 のスモーク試験で出た「E42 で変えて E41 で戻す」は、同じ Y の分岐なので止まる
    p.note_edge("v", "E41")
    assert p.point_used("v", "E41")
    with pytest.raises(AssertionError):
        p.mark_success("v", "E41", "normalcy")
    p.note_edge("v", "E14")
    assert not p.point_used("v", "E14")
    p.mark_success("v", "E14", "normalcy")
    # 別の車は影響を受けない
    assert not p.point_used("w", "E42")


# ---------------------------------------------------------------- 走った edge
def test_forward_candidate_with_traveled_edge_is_excluded(tj112):
    p = policy(tj112)
    for e in ("E0", "E1", "E20", "E43", "E25"):
        p.note_edge("v", e)
    # 今いる edge(先頭)は数えない
    assert p.candidate_allowed("v", maneuver_type="forward_reroute", route_edges_for_sumo=("E25", "E26", "E7"))
    # 先に走った edge(同じ向き)に戻る
    assert not p.candidate_allowed("v", maneuver_type="forward_reroute",
                                   route_edges_for_sumo=("E25", "E26", "E43"))
    assert p.excluded_candidate_count == 1


def test_uturn_candidate_checks_regenerated_route(tj112):
    p = policy(tj112)
    for e in ("E0", "E1", "E20", "E43", "E25"):
        p.note_edge("v", e)
    # 反対向きの edge は「走った edge」ではない
    assert p.candidate_allowed("v", maneuver_type="uturn", u_turn_route=("-E25", "-E43", "E22", "E21"))
    # 作り直した車の経路が、走った edge(同じ向き)を通る
    assert not p.candidate_allowed("v", maneuver_type="uturn", u_turn_route=("-E25", "-E43", "E43", "E25"))


def test_traveled_record_is_per_logical_vehicle():
    p = ro.PerJunctionRouteChangePolicy(pre_x_edges=PRE_X, x_junction_id=X, to_junction=lambda e: "J",
                                        from_junction=lambda e: "I", outgoing_edges=lambda j: [])
    p.note_edge("veh_1", "E43")      # U ターン前の SUMO の車
    p.note_edge("veh_1", "-E43")     # 作り直した車も論理車両 ID は同じ
    assert p.traveled["veh_1"] == {"E43", "-E43"}
    assert p.revisits("veh_1", ["E43"]) and not p.revisits("veh_2", ["E43"])


# ---------------------------------------------------------------- 同調 1 回
def test_majority_once_per_vehicle(tj114):
    p = policy(tj114)
    p.note_edge("v", "E43")
    assert p.majority_allowed("v")
    p.mark_success("v", "E43", "majority")
    assert not p.majority_allowed("v")
    p.note_edge("v", "E14")
    with pytest.raises(AssertionError):
        p.mark_success("v", "E14", "majority")
    # 正常性による変更は別の判断地点なら可能
    p.mark_success("v", "E14", "normalcy")
    assert p.used_points["v"] == {Y: "majority", "J3": "normalcy"}


# ---------------------------------------------------------------- 有効期限
def test_route_info_validity():
    assert ro.route_info_is_valid(100.0, 400.0, 300.0)          # ちょうど TTL は有効
    assert not ro.route_info_is_valid(100.0, 401.0, 300.0)
    assert ro.route_info_is_valid(0.0, 1e6, None)               # TTL なし = 期限なし
    assert not ro.route_info_is_valid(None, 10.0, 300.0)


def _vehicle_with_route_info(source_time):
    vi = vir.VehicleInfo("veh_a", "ShelterA_1", "E16", 0.0)
    vi.record_direct_shelter_information(
        shelter_id="ShelterA_1", congestion=0.1,
        avg_evac_time_by_route={("E0", "E1", "E20", "E43"): {"avg_time": 383.0}},
        current_time=source_time, communication_round=int(source_time // 10))
    return vi


@pytest.fixture
def ttl300():
    vir.ROUTE_INFO_TTL_S = 300.0
    for s in (vir.TTL_STATS, vir.ROUND_TTL_STATS):
        s.update({"dtn_not_sent": 0, "dtn_sent": 0, "dtn_sent_max_age": None})
    yield
    vir.ROUTE_INFO_TTL_S = None


def test_dtn_does_not_send_expired_route_records(ttl300):
    vi = _vehicle_with_route_info(100.0)
    kinds = lambda recs: sorted(r.kind for r in recs)  # noqa: E731
    assert kinds(vi.get_dtn_transferable_information_records(current_time=400.0)) == [
        "route_average_time", "shelter_congestion"]
    # 期限切れの経路情報だけ送らない(混雑情報は対象外)。保持はしたまま
    assert kinds(vi.get_dtn_transferable_information_records(current_time=401.0)) == ["shelter_congestion"]
    assert vi.get_information_record("route_average_time", "route_average_time") is not None
    assert vir.TTL_STATS["dtn_not_sent"] == 1 and vir.TTL_STATS["dtn_sent_max_age"] == 300.0


def test_synthesized_legacy_record_uses_same_rule(ttl300):
    vi = vir.VehicleInfo("veh_b", "ShelterA_1", "E16", 0.0)
    # 作り直した車のように旧 API だけで表を持っている(鍵は元の情報の時刻)
    vi.set_avg_evac_time_by_route_by_recive_time({50.0: {("E0", "E1"): {"avg_time": 506.0}}})
    assert [r.kind for r in vi.get_dtn_transferable_information_records(current_time=350.0)] == ["route_average_time"]
    assert vi.get_dtn_transferable_information_records(current_time=351.0) == []


def test_without_ttl_behaviour_is_unchanged():
    assert vir.ROUTE_INFO_TTL_S is None
    vi = _vehicle_with_route_info(100.0)
    recs = vi.get_dtn_transferable_information_records()
    assert sorted(r.kind for r in recs) == ["route_average_time", "shelter_congestion"]


def test_dtn_round_does_not_spread_expired_table(ttl300):
    holder = _vehicle_with_route_info(100.0)
    receiver = vir.VehicleInfo("veh_r", "ShelterA_2", "E13", 0.0)
    infos = {"veh_a": holder, "veh_r": receiver}
    pos = {"veh_a": (0.0, 0.0), "veh_r": (10.0, 0.0)}
    cr.execute_v2v_communication_round(
        vehicle_info_by_id=infos, positions_by_vehicle_id=pos, communication_range=50.0,
        communication_mode="v2v_dtn", communication_round=50, current_time=500.0)
    assert receiver.get_information_record("route_average_time", "route_average_time") is None
    assert vir.ROUND_TTL_STATS["dtn_not_sent"] == 1
    cr.execute_v2v_communication_round(
        vehicle_info_by_id=infos, positions_by_vehicle_id=pos, communication_range=50.0,
        communication_mode="v2v_dtn", communication_round=39, current_time=390.0)
    got = receiver.get_information_record("route_average_time", "route_average_time")
    assert got is not None and got.source_time == 100.0
    assert vir.ROUND_TTL_STATS == {"dtn_not_sent": 0, "dtn_sent": 1, "dtn_sent_max_age": 290.0}
