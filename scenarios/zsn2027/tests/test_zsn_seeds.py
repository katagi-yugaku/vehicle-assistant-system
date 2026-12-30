"""B1: 名前付き乱数 stream、入れ子の集合、Python/NumPy のグローバル乱数を使わないこと。"""

from __future__ import annotations

import random

import numpy as np
import pytest

from zsn2027sim.config import load_config
from zsn2027sim.seeds import STREAM_NAMES, all_stream_seeds, derive_seed, make_rng, sumo_seed
from zsn2027sim.sim.initialization import init_agent_list, init_vehicleInfo_list_base
from zsn2027sim.utils.random_utils import choose_edge_with_rng

VEH_IDS = [f"init_ShelterA_1_{i}" for i in range(200)] + [f"init_ShelterB_1_{i}" for i in range(200, 400)]
EDGES = {"ShelterA_1": "E2", "ShelterB_1": "E3"}


def test_seed_derivation_is_deterministic_and_streams_differ():
    assert derive_seed(1, "demand") == derive_seed(1, "demand")
    assert len({derive_seed(1, s) for s in STREAM_NAMES}) == len(STREAM_NAMES)
    assert derive_seed(1, "demand") != derive_seed(2, "demand")
    assert 0 <= sumo_seed(7) < 2**31 - 1
    assert all_stream_seeds(3)["sumo"] == sumo_seed(3)


def test_unknown_stream_is_error():
    with pytest.raises(ValueError):
        derive_seed(1, "behaviour")


def _agents(cfg, seed, rate):
    type_rng = make_rng(seed, "attribute_type")
    draws = {v: float(type_rng.random()) for v in VEH_IDS}
    return init_agent_list(
        vehIDs=VEH_IDS, edgeID_by_shelterID=EDGES, active_rate=rate,
        attributes_config=cfg["attributes"], type_draws=draws,
        value_rng=make_rng(seed, "attribute_value"),
    )


def test_active_sets_are_nested(base_config_path):
    cfg = load_config(base_config_path)
    active = {}
    for rate in (0.1, 0.5, 0.9):
        active[rate] = {a.get_vehID() for a in _agents(cfg, 11, rate) if a.zsn_driver_type == "active"}
    assert active[0.1] <= active[0.5] <= active[0.9]
    assert 0 < len(active[0.1]) < len(active[0.5]) < len(active[0.9]) < len(VEH_IDS)


def test_attribute_draws_do_not_depend_on_rate(base_config_path):
    """同じ seed・同じ型の運転者は、R が違っても同じ属性値になる（共通乱数）。"""
    cfg = load_config(base_config_path)
    low = {a.get_vehID(): a for a in _agents(cfg, 5, 0.1)}
    high = {a.get_vehID(): a for a in _agents(cfg, 5, 0.9)}
    same_type = [v for v in VEH_IDS if low[v].zsn_driver_type == high[v].zsn_driver_type]
    assert same_type
    for v in same_type:
        assert low[v].get_route_change_threshold() == high[v].get_route_change_threshold()
        assert low[v].get_majority_value_increase() == high[v].get_majority_value_increase()


class _FakeTraciSim:
    @staticmethod
    def getTime():
        return 0.0


class _FakeShelter:
    def __init__(self, sid, edge):
        self._sid, self._edge = sid, edge

    def get_shelterID(self):
        return self._sid

    def get_near_edgeID(self):
        return self._edge


def test_equipment_sets_are_nested(monkeypatch):
    import zsn2027sim.sim.initialization as init_mod

    monkeypatch.setattr(init_mod.traci, "simulation", _FakeTraciSim)
    shelters = [_FakeShelter(s, e) for s, e in EDGES.items()]
    rng = make_rng(3, "equipment")
    draws = {v: float(rng.random()) for v in VEH_IDS}
    equipped = {}
    for p in (0.25, 0.5, 0.75, 1.0):
        infos = init_vehicleInfo_list_base(VEH_IDS, shelters, p, draws)
        equipped[p] = {i.get_vehID() for i in infos if i.get_vehicle_comm_enabled_flag()}
    assert equipped[0.25] <= equipped[0.5] <= equipped[0.75] <= equipped[1.0] == set(VEH_IDS)
    none = init_vehicleInfo_list_base(VEH_IDS, shelters, 0.0, draws)
    assert not any(i.get_vehicle_comm_enabled_flag() for i in none)


def test_global_random_is_not_used(base_config_path, monkeypatch):
    """属性・需要の抽選が Python の random / NumPy のグローバル乱数を呼ばないこと。"""
    def _forbidden(*args, **kwargs):
        raise AssertionError("global random state used")

    for name in ("random", "uniform", "choices", "gauss", "normalvariate"):
        monkeypatch.setattr(random, name, _forbidden)
    for name in ("random", "normal", "uniform", "choice", "rand"):
        monkeypatch.setattr(np.random, name, _forbidden)
    cfg = load_config(base_config_path)
    _agents(cfg, 1, 0.5)
    choose_edge_with_rng(["E2", "E3"], [0.3, 0.7], make_rng(1, "demand"))
