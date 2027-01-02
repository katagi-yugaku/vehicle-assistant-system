"""地図 v2（2026-12-28 承認）: 逆走用の車線（lane 2）を整えた地図の検査。

- 道路の形（交差点の位置・道路の形状・速度・通行許可・つながり）は元の地図（OpenStreetMap 由来）のまま
- rou.xml の 8 経路の上で、lane 2 が途切れない（出発地の道路と避難地の道路を除く）
- lane 2 から自分の反対方向の道路への U ターン接続がない
- 接続の違いは data/net_v2/wrong_way_lane.con.xml に書いたものだけ
- 信号: 既存の接続の信号は変わらない
- lane 2 は逆走用の車種（vClass custom1）だけが通れる。通常の車種（passenger）と歩行者は通れない（案 A）
- 元の地図は上の lane 2 の条件を満たしていなかった（変更の理由の記録）
"""

from __future__ import annotations

import os
import subprocess
import xml.etree.ElementTree as ET

import pytest
import sumolib

from conftest import BASE_CONFIG, REPO_DIR, ZSN_DIR
from zsn2027sim.config import load_config

DATA = ZSN_DIR / "data"
OLD_NET = DATA / "ishinomaki_two_shelter.net.xml"
NEW_NET = DATA / "ishinomaki_two_shelter_v2.net.xml"
ROUTES = DATA / "ishinomaki_two_shelter.rou.xml"
CON_PATCH = DATA / "net_v2" / "wrong_way_lane.con.xml"
WW = 2
ORIGIN_EDGES = {"-E1", "E1"}
SHELTER_EDGES = {"E2", "E3"}
ADDED_LANE_EDGES = {"E122", "E123", "E124", "-E110", "-E111", "-E112", "-E113", "-E114", "-E115", "-E116"}


@pytest.fixture(scope="module")
def old_net():
    return sumolib.net.readNet(str(OLD_NET))


@pytest.fixture(scope="module")
def new_net():
    return sumolib.net.readNet(str(NEW_NET))


def route_edge_lists() -> list[list[str]]:
    root = ET.parse(ROUTES).getroot()
    routes = [r.get("edges").split() for r in root.iter("route")]
    assert len(routes) == 8
    return routes


def opposite(edge_id: str) -> str:
    return edge_id[1:] if edge_id.startswith("-") else "-" + edge_id


def connections(net) -> set[tuple[str, str, int, int]]:
    out = set()
    for e in net.getEdges():
        for lane in e.getLanes():
            for c in lane.getOutgoing():
                out.add((e.getID(), c.getToLane().getEdge().getID(), lane.getIndex(), c.getToLane().getIndex()))
    return out


def lane2_problems(net) -> list[str]:
    problems = []
    for edges in route_edge_lists():
        inner = [e for e in edges if e not in ORIGIN_EDGES | SHELTER_EDGES]
        for eid in inner:
            if net.getEdge(eid).getLaneNumber() <= WW:
                problems.append(f"{eid}: lane 2 がない")
        for a, b in zip(inner, inner[1:]):
            ea, eb = net.getEdge(a), net.getEdge(b)
            if ea.getLaneNumber() > WW and eb.getLaneNumber() > WW:
                if not any(c.getToLane() is eb.getLane(WW) for c in ea.getLane(WW).getOutgoing()):
                    problems.append(f"{a}_2 → {b}_2 の接続がない")
    for e in net.getEdges():
        if e.getLaneNumber() > WW:
            for c in e.getLane(WW).getOutgoing():
                if c.getToLane().getEdge().getID() == opposite(e.getID()):
                    problems.append(f"{e.getID()}_2 → {opposite(e.getID())} の U ターン接続")
    return sorted(set(problems))


def test_config_uses_v2():
    cfg = load_config(BASE_CONFIG)
    sumocfg = ET.parse(DATA / cfg["network"]["sumocfg"]).getroot()
    # 信号ありの地図（tools/make_jip_tls_net.py）は v2 から信号だけを変えたもの（test_jiptls_net_keeps_v2_lanes）
    assert sumocfg.find("input/net-file").get("value") == "ishinomaki_two_shelter_v2_jiptls.net.xml"
    assert sumocfg.find("input/route-files").get("value") == ROUTES.name


def test_old_net_had_lane2_gaps(old_net):
    # 変更の理由の記録: 元の地図では経路の上で lane 2 が途切れ、U ターン接続があった
    problems = lane2_problems(old_net)
    assert any("E122: lane 2 がない" in p for p in problems)
    assert any("-E116: lane 2 がない" in p for p in problems)
    assert any("E100_2 → E110_2" in p for p in problems)
    assert any("E127_2 → -E144_2" in p for p in problems)
    assert any("E128_2 → -E128 の U ターン接続" in p for p in problems)


def test_new_net_lane2_continuous_on_all_routes(new_net):
    assert lane2_problems(new_net) == []


def test_geometry_unchanged(old_net, new_net):
    old_nodes = {n.getID(): n.getCoord() for n in old_net.getNodes()}
    new_nodes = {n.getID(): n.getCoord() for n in new_net.getNodes()}
    # どの道路にもつながっていない孤立点は netconvert が落とす（往復の変換でも同じ）
    assert set(old_nodes) - set(new_nodes) == {"10811285786"}
    assert not set(new_nodes) - set(old_nodes)
    assert all(old_nodes[k] == new_nodes[k] for k in new_nodes)
    old_edges = {e.getID(): e for e in old_net.getEdges()}
    new_edges = {e.getID(): e for e in new_net.getEdges()}
    assert set(old_edges) == set(new_edges)
    for eid, eo in old_edges.items():
        en = new_edges[eid]
        assert (eo.getFromNode().getID(), eo.getToNode().getID()) == (en.getFromNode().getID(), en.getToNode().getID())
        assert eo.getRawShape() == en.getRawShape(), eid
        expected_lanes = eo.getLaneNumber() + (1 if eid in ADDED_LANE_EDGES else 0)
        assert en.getLaneNumber() == expected_lanes, eid
        for lo, ln in zip(eo.getLanes(), en.getLanes()):
            assert lo.getSpeed() == ln.getSpeed(), lo.getID()
            if ln.getIndex() != WW:                                   # lane 2 の通行許可だけは変えた（案 A）
                assert lo.getPermissions() == ln.getPermissions(), lo.getID()
        if eid in ADDED_LANE_EDGES:
            assert en.getLane(2).getSpeed() == en.getLane(1).getSpeed()
        # 車線を足すと交差点の形が少し変わり、道路の長さ（交差点の間）が数 m 変わる
        assert abs(eo.getLength() - en.getLength()) < 4.0, eid
    for eid in ("E2", "E3", "E107", "E130"):   # 避難地の道路と、駐車場・強制 U ターンの位置に関わる道路は不変
        assert old_edges[eid].getLength() == new_edges[eid].getLength()


def test_lane2_only_for_wrong_way_vclass(new_net):
    cfg = load_config(BASE_CONFIG)
    ww_class = cfg["vehicle_type"]["wrong_way_vclass"]
    lanes2 = [e.getLane(WW) for e in new_net.getEdges() if e.getLaneNumber() > WW]
    assert len(lanes2) == 57
    for lane in lanes2:
        assert lane.getPermissions() == {ww_class}, lane.getID()
    # 逆走用の車種は車道（lane 1）も走れる（逆走をやめて戻る、入口の手前で車道へ合流する）
    for e in new_net.getEdges():
        if e.getLaneNumber() > 1:
            assert e.getLane(1).allows(ww_class) and e.getLane(1).allows("passenger"), e.getID()


def _patch_connections():
    root = ET.parse(CON_PATCH).getroot()
    key = lambda c: (c.get("from"), c.get("to"), int(c.get("fromLane")), int(c.get("toLane")))  # noqa: E731
    return {key(c) for c in root.findall("connection")}, {key(c) for c in root.findall("delete")}


def test_connection_diff_is_exactly_the_patch(old_net, new_net):
    added, deleted = _patch_connections()
    old, new = connections(old_net), connections(new_net)
    assert new - old == added
    assert old - new == deleted


def _tl_states(path):
    root = ET.parse(path).getroot()
    programs = {t.get("id"): [(p.get("duration"), p.get("state")) for p in t.findall("phase")] for t in root.findall("tlLogic")}
    out = {}
    for c in root.findall("connection"):
        if c.get("tl"):
            conn = (c.get("from"), c.get("to"), c.get("fromLane"), c.get("toLane"))
            out[conn] = [(d, s[int(c.get("linkIndex"))]) for d, s in programs[c.get("tl")]]
    return out


def test_existing_signals_unchanged():
    old, new = _tl_states(OLD_NET), _tl_states(NEW_NET)
    _, deleted = _patch_connections()
    for conn, states in old.items():
        if (conn[0], conn[1], int(conn[2]), int(conn[3])) in deleted:
            continue
        if conn[2] == str(WW):
            # 逆走用の車線（逆走中の車両だけが通る）は、車道からの接続を足した交差点で「優先の青 G」が「譲る青 g」に
            # なることがある（E103_2 → E104_2）。青・黄・赤の時間は変わらない
            assert [(d, c.lower()) for d, c in new[conn]] == [(d, c.lower()) for d, c in states], conn
        else:
            assert new[conn] == states, conn


def test_lane1_turns_replace_lane2_only_turns():
    # 元の地図で lane 2 からしか曲がれなかった経路上の曲がり角は、車道（lane 1）から同じ信号で曲がれる
    old, new = _tl_states(OLD_NET), _tl_states(NEW_NET)
    assert new[("E103", "E108", "1", "1")] == old[("E103", "E108", "2", "2")]
    assert new[("E121", "E122", "1", "1")] == old[("E121", "E122", "2", "1")]


def test_passenger_can_follow_every_route(new_net):
    # 通常の車種（passenger）だけで、8 経路のすべての曲がり角を通れる（lane 2 を使わずに）
    for edges in route_edge_lists():
        for a, b in zip(edges, edges[1:]):
            ea = new_net.getEdge(a)
            assert any(lane.allows("passenger") and c.getToLane().allows("passenger")
                       for lane in ea.getLanes() for c in lane.getOutgoing()
                       if c.getToLane().getEdge().getID() == b), (a, b)


def test_build_script_reproduces_v2(tmp_path):
    # tools/build_net_v2.sh と同じ option で作り直し、v2 と同じ中身になること（header の生成時刻などは除く）
    script = (ZSN_DIR / "tools" / "build_net_v2.sh").read_text()
    out = tmp_path / "v2.net.xml"
    script = script.replace('"$DATA/ishinomaki_two_shelter_v2.net.xml"', f'"{out}"')
    tmp_script = tmp_path / "build.sh"
    tmp_script.write_text(script.replace('HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"', f'HERE="{ZSN_DIR}"'))
    subprocess.run(["bash", str(tmp_script)], check=True, capture_output=True, env=dict(os.environ, SUMO_HOME=str(REPO_DIR / "sumo")))

    def body(p):
        text = p.read_text(encoding="utf-8")
        return text[text.index("<net version"):]
    assert body(out) == body(NEW_NET)


def test_passenger_turns_same_as_original_except_uturns(old_net, new_net):
    # 案 A で lane 2 を逆走用にしても、通常の車種が曲がれる方向は元の地図と同じ（U ターン用の接続だけは除く）
    def turns(net):
        out = set()
        for e in net.getEdges():
            for lane in e.getLanes():
                for c in lane.getOutgoing():
                    if lane.allows("passenger") and c.getToLane().allows("passenger") and c.getDirection().lower() != "t":
                        out.add((e.getID(), c.getToLane().getEdge().getID()))
        return out
    assert turns(old_net) - turns(new_net) == set()
    assert turns(new_net) - turns(old_net) == set()


def test_jiptls_net_keeps_v2_lanes(new_net):
    # 信号を JIP 方式にした地図でも、道路・車線・通行許可・接続は v2 と同じ（信号だけが違う）
    tls_net = sumolib.net.readNet(str(DATA / "ishinomaki_two_shelter_v2_jiptls.net.xml"))
    assert connections(tls_net) == connections(new_net)
    for e in new_net.getEdges():
        et = tls_net.getEdge(e.getID())
        assert et.getRawShape() == e.getRawShape()
        assert [(l.getPermissions(), l.getSpeed(), round(l.getLength(), 2)) for l in et.getLanes()] == \
               [(l.getPermissions(), l.getSpeed(), round(l.getLength(), 2)) for l in e.getLanes()], e.getID()


def test_allway_net_changes_only_the_merge_rule():
    """SPEC v5 6.11 節: 信号なしのときの地図は、合流点 Y2 の規則だけが違う。"""
    import subprocess
    import sys
    result = subprocess.run([sys.executable, "-B", str(DATA.parent / "tools" / "make_allway_net.py"), "--check"],
                            capture_output=True, text=True)
    assert result.returncode == 0, result.stdout + result.stderr
