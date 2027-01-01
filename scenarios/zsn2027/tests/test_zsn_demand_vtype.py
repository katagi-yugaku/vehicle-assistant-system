"""A15・B2・B3・B4: 需要 file、生成台数の検査、vType、一定の生成間隔。"""

from __future__ import annotations

import ast
import inspect
import json
import xml.etree.ElementTree as ET
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from zsn2027sim import runner
from zsn2027sim.config import load_config
from zsn2027sim.seeds import make_rng
from zsn2027sim.sim import vehicle_generation as vg

ZSN_DIR = Path(__file__).resolve().parent.parent
EDGES = {"ShelterA_1": "E2", "ShelterB_1": "E3"}


def test_start_end_file_is_the_b527323_content():
    """A15: ZSN2027 の需要 file は {"-E1":["E2","E3"],"E1":["E2","E3"]}。"""
    data = json.loads((ZSN_DIR / "data" / "start_end_edgeIDs_ishinomaki_two_shelter.json").read_text())
    assert data == {"-E1": ["E2", "E3"], "E1": ["E2", "E3"]}


class _FakeGenerator:
    def __init__(self):
        self.calls = []

    def __call__(self, from_edgeID, to_edgeID, shelterID, generate_interval,
                 generate_route_count, generate_veh_count, depart_time):
        self.calls.append((from_edgeID, to_edgeID, shelterID, generate_interval, depart_time))
        vid = f"init_{shelterID}_{generate_veh_count}"
        return generate_veh_count + 1, generate_route_count + 1, [vid], depart_time + generate_interval


def test_generate_demand_counts_and_constant_interval(base_config_path, monkeypatch):
    cfg = load_config(base_config_path)
    fake = _FakeGenerator()
    monkeypatch.setattr(runner, "generate_simple_init_vehID", fake)
    monkeypatch.setattr(runner, "VEHICLE_NUM", 0)
    monkeypatch.setattr(runner, "ROUTE_NUM", 0)
    start_end = {"-E1": ["E2", "E3"], "E1": ["E2", "E3"]}
    cfg["demand"]["departure_process"] = "fixed_interval"                # これまでの等間隔
    ids = runner.generate_demand(cfg, start_end, EDGES, make_rng(1, "demand"))
    assert len(ids) == 600
    assert sum(1 for c in fake.calls if c[0] == "-E1") == 300
    assert sum(1 for c in fake.calls if c[0] == "E1") == 300
    assert {c[3] for c in fake.calls} == {5.0}                         # B4: 一定 5 s
    departs = [c[4] for c in fake.calls if c[0] == "-E1"]
    assert departs[:3] == [0.0, 5.0, 10.0] and departs[-1] == 1495.0
    # destination_probabilities: -E1 → E2（A）、E1 → E3（B）
    assert {c[1] for c in fake.calls if c[0] == "-E1"} == {"E2"}
    assert {c[1] for c in fake.calls if c[0] == "E1"} == {"E3"}


def test_poisson_departures(base_config_path, monkeypatch):
    # 2026-12-30: ランダムな流入（出発間隔が平均 5 s の指数分布）。出発地ごとに独立、同じ seed なら同じ
    cfg = load_config(base_config_path)
    assert cfg["demand"]["departure_process"] == "poisson"

    def run(seed):
        fake = _FakeGenerator()
        monkeypatch.setattr(runner, "generate_simple_init_vehID", fake)
        monkeypatch.setattr(runner, "VEHICLE_NUM", 0)
        monkeypatch.setattr(runner, "ROUTE_NUM", 0)
        runner.generate_demand(cfg, {"-E1": ["E2", "E3"], "E1": ["E2", "E3"]}, EDGES, make_rng(seed, "demand"),
                               make_rng(seed, "departure"))
        return fake.calls

    a, b, c = run(1), run(1), run(2)
    assert a == b and a != c
    for origin in ("-E1", "E1"):
        t = np.array([x[4] for x in a if x[0] == origin])
        gaps = np.diff(np.concatenate([[0.0], t]))
        assert len(t) == 300 and (gaps > 0).all() and np.all(np.diff(t) >= 0)
        assert 4.0 < gaps.mean() < 6.0 and 0.7 < gaps.std() / gaps.mean() < 1.3   # 指数分布: 標準偏差 ≈ 平均
    # 目的地の乱数（demand）は出発時刻（departure）と別なので、目的地の並びは等間隔のときと同じ
    cfg["demand"]["departure_process"] = "fixed_interval"
    fixed = run(1)
    assert [x[:3] for x in fixed] == [x[:3] for x in a]


def test_poisson_without_stream_is_an_error(base_config_path):
    cfg = load_config(base_config_path)
    with pytest.raises(ValueError, match="departure random stream"):
        runner.departure_times(cfg["demand"], 3, None)


def test_wrong_start_end_file_stops_before_run(base_config_path, monkeypatch):
    """A15: dicomo2026 HEAD の {"E0":["E16"]} のような file では、開始前にエラーで止まる。"""
    cfg = load_config(base_config_path)
    monkeypatch.setattr(runner, "generate_simple_init_vehID", _FakeGenerator())
    with pytest.raises(ValueError, match="not in"):
        runner.generate_demand(cfg, {"E0": ["E16"]}, EDGES, make_rng(1, "demand"))


def test_generated_count_mismatch_is_error(base_config_path, monkeypatch):
    cfg = load_config(base_config_path)

    def _drop_every_other(*args, **kwargs):
        result = _FakeGenerator()(*args, **kwargs)
        ids = result[2] if result[0] % 2 else []
        return result[0], result[1], ids, result[3]

    monkeypatch.setattr(runner, "generate_simple_init_vehID", _drop_every_other)
    with pytest.raises(RuntimeError, match="generated"):
        runner.generate_demand(cfg, {"-E1": ["E2", "E3"], "E1": ["E2", "E3"]}, EDGES, make_rng(1, "demand"),
                               make_rng(1, "departure"))


def test_vtype_file_matches_table2(base_config_path, tmp_path):
    cfg = load_config(base_config_path)
    path = tmp_path / "vt.add.xml"
    runner._write_vtype_file(cfg, path)
    root = ET.parse(path).getroot()
    car = root.find("vType[@id='zsn_car']").attrib
    assert float(car["length"]) == 4.47 and float(car["width"]) == 1.795
    assert float(car["minGap"]) == 2.5 and float(car["maxSpeed"]) == 9.0
    assert float(car["accel"]) == 2.9 and float(car["decel"]) == 7.5
    # 地図 v2（案 A）: 逆走用の車種は性能が同じで、vClass だけが違う
    ww = root.find("vType[@id='zsn_car_ww']").attrib
    assert ww["vClass"] == "custom1" and car["vClass"] == "passenger"
    assert {k: v for k, v in ww.items() if k not in ("id", "vClass")} == {k: v for k, v in car.items() if k not in ("id", "vClass")}
    ped = root.find("vType[@id='zsn_ped']").attrib
    assert float(ped["desiredMaxSpeed"]) == 1.38 and float(ped["maxSpeed"]) == 1.38
    assert float(ped["speedFactor"]) == 1.0


def _vehicle_add_calls(func):
    tree = ast.parse(inspect.getsource(func))
    calls = []
    for node in ast.walk(tree):
        if isinstance(node, ast.Call) and ast.unparse(node.func) == "traci.vehicle.add":
            calls.append({kw.arg for kw in node.keywords})
    return calls


def test_initial_and_uturn_vehicles_use_the_vtype():
    """B2: 初期車両と U ターン車両の両方で typeID を指定している。"""
    for func in (vg.generate_simple_init_vehID, vg.generate_new_veh_based_on_route_time):
        calls = _vehicle_add_calls(func)
        assert calls and all("typeID" in kws for kws in calls), func.__name__


def test_initial_vehicle_add_passes_configured_type(monkeypatch):
    added = {}
    fake = SimpleNamespace(
        simulation=SimpleNamespace(findRoute=lambda a, b: SimpleNamespace(edges=("-E1", "E100", "E2"))),
        route=SimpleNamespace(add=lambda routeID, edges: None),
        vehicle=SimpleNamespace(add=lambda **kw: added.update(kw), setParkingAreaStop=lambda **kw: None),
    )
    monkeypatch.setattr(vg, "traci", fake)
    monkeypatch.setattr(vg, "VEHICLE_TYPE_ID", "zsn_car")
    vg.generate_simple_init_vehID("-E1", "E2", "ShelterA_1", 5.0, 0, 0, 0.0)
    assert added["typeID"] == "zsn_car"


def test_set_max_speed_7_is_removed():
    """B3: setMaxSpeed(7.0) の処理を削除した。"""
    tree = ast.parse(inspect.getsource(runner))
    calls = [ast.unparse(n.func) for n in ast.walk(tree) if isinstance(n, ast.Call)]
    assert not [c for c in calls if c.endswith("setMaxSpeed")]
