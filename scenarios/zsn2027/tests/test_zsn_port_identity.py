"""移植の同一性: jip_rev（35f9c7e）から移植したコードは、記録した変更以外は jip_rev と同じ。

1. file の同一性: 移植した 6 file = jip_rev の source ＋ header ＋ import 名の置換 ＋ tools/port_jip_rev.py の PATCHES ＋ print→dprint
2. 動作の同一性: ZSN2027 の flag を jip_rev の既定（早い視認時刻・表 1 件）にすると、通信ラウンドの結果が jip_rev と一致する
jip_rev の checkout（~/vehicle-assistant-system-rev）がなければ skip する。
"""

from __future__ import annotations

import importlib.util
import sys
from pathlib import Path

import pytest

ZSN_DIR = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ZSN_DIR / "tools"))
import port_jip_rev  # noqa: E402

pytestmark = pytest.mark.skipif(not port_jip_rev.JIP_CODE.exists(), reason="jip_rev checkout not found")


@pytest.mark.parametrize("dst_rel", sorted(port_jip_rev.PORTED_FILES))
def test_ported_file_equals_jip_rev_plus_recorded_patches(dst_rel):
    actual = (port_jip_rev.ZSN_PACKAGE / dst_rel).read_text(encoding="utf-8")
    assert actual == port_jip_rev.expected_text(dst_rel)


def _load_jip_modules():
    vi_path = port_jip_rev.JIP_CODE / "agents" / "VehicleInfo_round.py"
    spec = importlib.util.spec_from_file_location("jip_rev_VehicleInfo_round", vi_path)
    vi = importlib.util.module_from_spec(spec)
    sys.modules["jip_rev_VehicleInfo_round"] = vi
    spec.loader.exec_module(vi)
    source = (port_jip_rev.JIP_CODE / "sim" / "communication_round.py").read_text(encoding="utf-8")
    source = source.replace("evacsim.agents.VehicleInfo_round", "jip_rev_VehicleInfo_round")
    comm = type(sys)("jip_rev_communication_round")
    comm.__file__ = str(port_jip_rev.JIP_CODE / "sim" / "communication_round.py")
    sys.modules["jip_rev_communication_round"] = comm
    exec(compile(source, comm.__file__, "exec"), comm.__dict__)
    return vi, comm


def _scenario(vi_module, comm_module):
    """津波の視認・避難地 2 か所の表・連結した 4 台で DTN と V2V only の 2 回を回し、保持レコードを返す。"""
    vi_module.ROUTE_INFO_TTL_S = None

    def veh(k):
        v = vi_module.VehicleInfo(vehID=k, target_shelter="S", edgeID_connect_target_shelter="E2", create_time=0.0)
        return v

    vs = {k: veh(k) for k in "abcd"}
    vs["a"].record_direct_tsunami_precursor_information(detected_time=600.0, communication_round=61, source_id="a")
    vs["c"].record_direct_tsunami_precursor_information(detected_time=650.0, communication_round=66, source_id="c")
    vs["a"].record_direct_shelter_information(shelter_id="ShelterA_1", congestion=0.4,
                                              avg_evac_time_by_route={("x", "E2"): {"avg_time": 300.0, "vehicles": 3}},
                                              current_time=100.0, communication_round=10)
    vs["d"].record_direct_shelter_information(shelter_id="ShelterB_1", congestion=0.2,
                                              avg_evac_time_by_route={("y", "E3"): {"avg_time": 400.0, "vehicles": 4}},
                                              current_time=120.0, communication_round=12)
    pos = {"a": (0, 0), "b": (150, 0), "c": (300, 0), "d": (450, 0)}
    comm_module.execute_v2v_communication_round(
        vehicle_info_by_id=vs, positions_by_vehicle_id=pos, communication_range=200.0,
        communication_mode="v2v_only", communication_round=12, current_time=120.0)
    comm_module.execute_v2v_communication_round(
        vehicle_info_by_id=vs, positions_by_vehicle_id=pos, communication_range=200.0,
        communication_mode="v2v_dtn", communication_round=70, current_time=700.0)
    out = {}
    for k, v in vs.items():
        records = []
        for kind, by_key in sorted(v._information_records.items()):
            for key, r in sorted(by_key.items()):
                records.append((kind, key, repr(r.payload), r.source_time, r.received_time, r.relay_hops))
        out[k] = (records, dict(v.get_avg_evac_time_by_route_by_recive_time()),
                  dict(v.get_tsunami_precursor_info()), dict(v.get_shelter_congestion_info()))
    return out


def test_communication_round_matches_jip_rev_with_jip_defaults(monkeypatch):
    from zsn2027sim.agents import VehicleInfo as zsn_vi
    from zsn2027sim.sim import communication as zsn_comm

    monkeypatch.setattr(zsn_vi, "TSUNAMI_PREFER_NEWER", False)
    monkeypatch.setattr(zsn_vi, "ROUTE_TABLE_PER_SHELTER", False)
    jip_vi, jip_comm = _load_jip_modules()
    try:
        assert _scenario(zsn_vi, zsn_comm) == _scenario(jip_vi, jip_comm)
    finally:
        sys.modules.pop("jip_rev_VehicleInfo_round", None)
        sys.modules.pop("jip_rev_communication_round", None)
