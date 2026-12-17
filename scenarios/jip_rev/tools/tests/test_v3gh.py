"""v3g・v3h(2026-12-18)の単体テスト。traci は使わない。

    cd scenarios/jip_rev && PYTHONPATH=code python3 -m pytest -q tools/tests/test_v3gh.py
"""
from collections import Counter

import pytest

from evacsim.sim import revision_options as rev
from evacsim.sim.routing import OwnSpeedTracker


# ---------- v3h:信号待ちを自車の平均速度の窓から除く ----------
def _tracker_move_then_stop():
    """30 s 間 8 m/s で走り、その後 30 s 信号の手前で止まる。"""
    t = OwnSpeedTracker()
    d = 0.0
    for i in range(61):
        stopped = i > 30
        if not stopped and i > 0:
            d += 8.0
        t.record("v", float(i), d, 61.0, stopped_at_signal=stopped)
    return t


def test_speed_without_exclusion_is_unchanged():
    t = _tracker_move_then_stop()
    v, span = t.speed("v", 60.0, 60.0, 10.0)
    assert v == pytest.approx(4.0)
    assert span == pytest.approx(60.0)


def test_speed_excludes_signal_stops():
    t = _tracker_move_then_stop()
    v, span = t.speed("v", 60.0, 60.0, 10.0, exclude_signal_stops=True)
    assert v == pytest.approx(8.0)
    assert span == pytest.approx(30.0)
    assert t.last_excluded_s == pytest.approx(30.0)


def test_speed_returns_none_when_only_stopped():
    t = OwnSpeedTracker()
    for i in range(61):
        t.record("v", float(i), 0.0, 61.0, stopped_at_signal=i > 0)
    v, _ = t.speed("v", 60.0, 60.0, 10.0, exclude_signal_stops=True)
    assert v is None   # 走っていた時間が 10 s 未満 → 呼び出し側で自由流


def test_record_without_flag_keeps_old_behaviour():
    t = OwnSpeedTracker()
    for i in range(61):
        t.record("v", float(i), 5.0 * i, 61.0)   # 旧来の呼び方(4 引数)
    assert t.speed("v", 60.0, 60.0, 10.0)[0] == pytest.approx(5.0)
    assert t.speed("v", 60.0, 60.0, 10.0, exclude_signal_stops=True)[0] == pytest.approx(5.0)


def test_signal_wait_is_half_of_red():
    opts = rev.RevisionOptions(tls_green_s=35.0, tls_yellow_s=8.0)
    assert rev.signal_wait_s(opts) == pytest.approx(21.5)


# ---------- v3g:初期経路の台数固定 ----------
def test_initial_route_counts_4route():
    assert rev.initial_route_counts("1-1-4", 0.1, 400) == [
        ("E0_E16_0", 340), ("E0_E13_1", 20), ("E0_E13_0", 20), ("E0_E16_1", 20)]


def test_initial_route_counts_2route():
    assert rev.initial_route_counts("1-1-2", 0.1, 400) == [("E0_E16_0", 360), ("E0_E13_0", 40)]


def test_initial_route_counts_sum_and_shares():
    for s in (0.0, 0.05, 0.2):
        c = dict(rev.initial_route_counts("1-1-4", s, 400))
        assert sum(c.values()) == 400
        # X での分かれ方(X→Z 側 = E0_E13_0 + E0_E16_1)と入口 2 の割合(E0_E13_1 + E0_E13_0)が s
        assert c["E0_E13_0"] + c["E0_E16_1"] == pytest.approx(400 * s, abs=1)
        assert c["E0_E13_1"] + c["E0_E13_0"] == pytest.approx(400 * s, abs=1)


def test_initial_route_sequence_is_seeded_and_fixed():
    a = rev.initial_route_sequence("1-1-4", 0.1, 400, seed=1)
    b = rev.initial_route_sequence("1-1-4", 0.1, 400, seed=1)
    c = rev.initial_route_sequence("1-1-4", 0.1, 400, seed=2)
    assert a == b and a != c
    assert Counter(a) == Counter(c) == Counter(dict(rev.initial_route_counts("1-1-4", 0.1, 400)))


# ---------- 設定の読み込み ----------
def test_defaults_do_not_appear_in_raw_flags():
    d = rev.RevisionOptions().as_dict()
    for key in ("initial_alt_share", "require_table_for_candidates", "tcur_signal_wait"):
        assert key not in d


def test_config_validation():
    ok = rev.options_from_config({
        "fix_alternative_from_table": True, "require_table_for_candidates": True,
        "initial_alt_share": 0.1, "tcur_speed_mode": "own_recent",
        "tcur_signal_wait": "separate", "tls_layout": "paper_xyz"})
    assert ok.initial_alt_share == 0.1 and ok.require_table_for_candidates
    with pytest.raises(ValueError):
        rev.options_from_config({"require_table_for_candidates": True})          # 表からの見積もりなし
    with pytest.raises(ValueError):
        rev.options_from_config({"tcur_signal_wait": "separate"})               # own_recent でない
    with pytest.raises(ValueError):
        rev.options_from_config({"initial_alt_share": 0.1, "initial_route_b_share": 0.1})
    with pytest.raises(ValueError):
        rev.options_from_config({"initial_alt_share": 0.9})
