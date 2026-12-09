"""改訂 12/10 の単体テスト(traci を使わない)。  python3 -m pytest tools/tests -q  (code/ を PYTHONPATH に)"""
import math
import sys
import types
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "code"))
SH = None
try:
    import sumo  # noqa
    sys.path.insert(0, str(Path(sumo.SUMO_HOME) / "tools"))
except Exception:
    pass

import pytest  # noqa: E402
from evacsim.sim import revision_options as ro  # noqa: E402
from evacsim.sim.routing import OwnSpeedTracker, update_target_after_forward_change  # noqa: E402


def feed(tr, vid, speeds, t0=0.0):
    d = 0.0
    for i, v in enumerate(speeds):
        tr.record(vid, t0 + i, d, keep_s=61.0)
        d += v


def test_constant_speed():
    tr = OwnSpeedTracker(); feed(tr, "a", [5.0] * 100)
    v, w = tr.speed("a", 99.0, 60.0, 10.0)
    assert v == pytest.approx(5.0) and w == pytest.approx(60.0)


def test_short_history_returns_none():
    tr = OwnSpeedTracker(); feed(tr, "a", [5.0] * 5)
    v, w = tr.speed("a", 4.0, 60.0, 10.0)
    assert v is None and w == pytest.approx(4.0)


def test_window_uses_only_last_n_seconds():
    tr = OwnSpeedTracker(); feed(tr, "a", [10.0] * 100 + [1.0] * 60)
    v, _ = tr.speed("a", 159.0, 60.0, 10.0)
    assert v == pytest.approx((59 * 1.0 + 1 * 10.0) / 60.0)


def test_stopped_vehicle_zero_speed():
    tr = OwnSpeedTracker(); feed(tr, "a", [0.0] * 30)
    v, _ = tr.speed("a", 29.0, 60.0, 10.0)
    assert v == 0.0


def test_forget_missing():
    tr = OwnSpeedTracker(); feed(tr, "a", [1.0] * 3); feed(tr, "b", [1.0] * 3)
    tr.forget_missing(["b"])
    assert len(tr) == 1 and tr.speed("a", 2.0, 60, 1)[0] is None


def test_options_defaults_and_validation():
    o = ro.options_from_config({})
    assert (o.tcur_speed_mode, o.majority_follow_mode, o.tls_layout, o.fix_forward_target_update) == (
        "edge_last_step", "legacy_uturn", "original", False)
    for bad in ({"tcur_speed_mode": "x"}, {"majority_follow_mode": "x"}, {"tls_layout": "x"},
                {"majority_require_positive_gain": True}, {"tls_yellow_s": 7.5},
                {"tcur_speed_window_s": 5, "tcur_speed_min_history_s": 10}):
        with pytest.raises(ValueError):
            ro.options_from_config(bad)
    ro.options_from_config({"majority_require_positive_gain": True, "majority_follow_mode": "best_maneuver"})


class _Obj:
    def __init__(self):
        self.d = {}
    def __getattr__(self, name):
        if name.startswith("set_"):
            return lambda v, k=name[4:]: self.d.__setitem__(k, v)
        raise AttributeError(name)


def test_target_update():
    a, v = _Obj(), _Obj()
    assert update_target_after_forward_change(a, v, ("E1", "E18", "E13"), "ShelterA_2") == ("ShelterA_2", "E13")
    assert a.d == {"target_shelter": "ShelterA_2", "near_edgeID_by_target_shelter": "E13"}
    assert v.d == {"target_shelter": "ShelterA_2", "edgeID_connect_target_shelter": "E13"}
    with pytest.raises(RuntimeError):
        update_target_after_forward_change(a, v, ("E1", "E16"), "ShelterA_2")


def test_window_clipped_by_t_from():
    tr = OwnSpeedTracker(); feed(tr, "a", [0.0] * 50 + [8.0] * 30)
    v_all, _ = tr.speed("a", 79.0, 60.0, 10.0)
    v_x, w = tr.speed("a", 79.0, 60.0, 10.0, t_from=50.0)
    assert v_all < 4.5 and v_x == pytest.approx(8.0) and w == pytest.approx(29.0)
    assert tr.speed("a", 79.0, 60.0, 10.0, t_from=float("inf"))[0] is None
