"""Driver behaviour model of ZSN2027 (Phase 2). No TraCI here: pure functions, unit-tested.

Equations (DICOMO2026 paper, kept by ZSN2027):
  式1  S_{i,a}(t) = B(t) + I_{i,a}(t) + M_{i,a}(t);  action a is decided when S_{i,a}(t) > θ_{i,a}
  式4  I_{i,a}(t) = Σ_{q∈Q_a} w_{i,q} · φ_{i,q}(t),  Q_rc={jam,full}, Q_ww={tsu,jam}, Q_va={tsu,full}
  式5  φ uses t − T_{i,q} with the ACTUAL acquisition time T_{i,q} (A17: no rewrite to the congestion time)
  式6  M_{i,a} = min(n_{i,a}, n_cap)·U_i if n_{i,a} > 0;  max(M_min, −D_i) if n_{i,a} = 0 and o_i > 0;  0 if o_i = 0
       (A6: the same formula for every driver, with or without communication; no "B + M < 0 → M = 0" clamp)
B(t) and w·φ come from the per-driver lookup tables built by core.motivation (verified against the paper).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from statistics import NormalDist
from typing import Callable, Iterable, Mapping, Optional

ACTIONS = ("rc", "ww", "va")
INFO_BY_ACTION = {"rc": ("jam", "full"), "ww": ("tsu", "jam"), "va": ("tsu", "full")}
_STD_NORMAL = NormalDist()


# ---------------------------------------------------------------- tables
def table_value(value_by_time: Mapping[float, float], elapsed: float) -> float:
    """Value at the largest key ≤ elapsed (smallest key if elapsed is below it; last key beyond the table).

    Same rule as core.motivation.get_value_from_time_dict, for 1-s tables starting at 0.
    """
    if not value_by_time:
        return 0.0
    keys = sorted(value_by_time)
    if elapsed <= keys[0]:
        return float(value_by_time[keys[0]])
    if elapsed >= keys[-1]:
        return float(value_by_time[keys[-1]])
    index = int(math.floor(elapsed - keys[0]))
    key = keys[min(index, len(keys) - 1)]
    while key > elapsed:  # tables are 1-s; this guards non-uniform tables
        index -= 1
        key = keys[index]
    return float(value_by_time[key])


# ---------------------------------------------------------------- 式4・5
def information_term(action: str, now: float, acquired_time: Mapping[str, Optional[float]],
                     weighted_activation: Mapping[str, Mapping[float, float]]) -> float:
    """I_{i,a}(t). acquired_time[q] is the actual acquisition time (None = not acquired)."""
    total = 0.0
    for q in INFO_BY_ACTION[action]:
        t_q = acquired_time.get(q)
        if t_q is None:
            continue
        total += table_value(weighted_activation[q], now - t_q)
    return total


# ---------------------------------------------------------------- 式6
def majority_term(n_same: int, n_observed: int, U: float, D: float, *, n_cap: int = 5,
                  m_min: Optional[float] = None) -> float:
    """M_{i,a}(t) (A6). m_min=None means no lower bound (decision D3)."""
    if n_observed < 0 or n_same < 0 or n_same > n_observed:
        raise ValueError(f"invalid counts: n={n_same}, o={n_observed}")
    if n_same > 0:
        return min(n_same, n_cap) * U
    if n_observed > 0:
        return -D if m_min is None else max(m_min, -D)
    return 0.0


# ---------------------------------------------------------------- A7
@dataclass(frozen=True)
class Observed:
    """Another driver seen by the target: position and the action he/she has taken ("" / rc / ww / va)."""
    x: float
    y: float
    action: str


def count_observed(x: float, y: float, others: Iterable[Observed], radius: float) -> tuple[int, dict]:
    """o_i and n_{i,a} from the SAME set: drivers within the visibility radius (A7)."""
    o = 0
    n = {a: 0 for a in ACTIONS}
    for other in others:
        if math.hypot(other.x - x, other.y - y) <= radius:
            o += 1
            if other.action in n:
                n[other.action] += 1
    return o, n


# ---------------------------------------------------------------- 式1 と A8
@dataclass
class Decision:
    motivation: dict = field(default_factory=dict)   # S_{i,a}
    exceeded: list = field(default_factory=list)     # actions with S > θ, ordered by θ (ascending)
    executed: Optional[str] = None
    rejected: list = field(default_factory=list)     # (action, reason)


def motivations(base: float, info: Mapping[str, float], majority: Mapping[str, float]) -> dict:
    return {a: base + info[a] + majority[a] for a in ACTIONS}


class CrossingTracker:
    """閾値を超えた時刻 T_a（SPEC v5 2.1 節、behavior.action_selection = "first_crossing"）。

    前回の判断では S_a <= θ_a、今回は S_a > θ_a なら、2 点を直線で結んで超えた時刻を求める。
    前回の判断がなければ今回の時刻。S_a が θ_a 以下に戻ったら忘れる。超えたままなら最初に超えた時刻を保つ
    （棄却された行動は、次の判断でも最初に超えた時刻の順で試す）。
    """

    def __init__(self) -> None:
        self._previous: Optional[tuple[float, dict]] = None
        self.crossed: dict[str, float] = {}

    def update(self, now: float, motivation: Mapping[str, float], theta: Mapping[str, float]) -> dict[str, float]:
        for a in ACTIONS:
            if not motivation[a] > theta[a]:
                self.crossed.pop(a, None)
                continue
            if a in self.crossed:
                continue
            crossing = float(now)
            if self._previous is not None:
                t0, before = self._previous
                if before[a] <= theta[a]:
                    crossing = t0 + (theta[a] - before[a]) / (motivation[a] - before[a]) * (now - t0)
            self.crossed[a] = crossing
        self._previous = (float(now), dict(motivation))
        return dict(self.crossed)


def choose_and_execute(motivation: Mapping[str, float], theta: Mapping[str, float],
                       available: Iterable[str], execute: Callable[[str], tuple[bool, str]],
                       crossing_time: Optional[Mapping[str, float]] = None) -> Decision:
    """A8: try the actions whose S exceeds θ in ascending order of the driver's θ.

    `available` excludes actions the driver can no longer take (e.g. rc already done by motivation).
    `execute(a)` returns (executed?, reason). An infeasible action is rejected and the next one is tried;
    an exception in one action does not skip the remaining actions (the caller turns it into a rejection).
    Ties in θ are broken by the fixed order rc, ww, va.
    crossing_time (SPEC v5 2.1): if given, the action that crossed its θ first is tried first; ties by θ.
    """
    decision = Decision(motivation=dict(motivation))
    candidates = [a for a in ACTIONS if a in set(available) and motivation[a] > theta[a]]
    decision.exceeded = sorted(candidates, key=lambda a: (
        crossing_time[a] if crossing_time is not None else 0.0, theta[a], ACTIONS.index(a)))
    for action in decision.exceeded:
        ok, reason = execute(action)
        if ok:
            decision.executed = action
            break
        decision.rejected.append((action, reason))
    return decision


# ---------------------------------------------------------------- A1・D2
def truncated_normal_from_z(z: float, mean: float, sd: float, lower: Optional[float]) -> float:
    """Map a standard-normal draw z to N(mean, sd²) truncated at `lower` (inverse-CDF; jip_rev truncate_theta).

    Uses no extra random numbers, so the other draws keep their order (common random numbers).
    """
    x = mean + sd * z
    if lower is None:
        return x
    if not sd > 0:
        return max(x, lower)
    fa = _STD_NORMAL.cdf((lower - mean) / sd)
    u = _STD_NORMAL.cdf(z)
    q = min(max(fa + u * (1.0 - fa), 1e-15), 1.0 - 1e-15)
    return max(mean + sd * _STD_NORMAL.inv_cdf(q), lower)
