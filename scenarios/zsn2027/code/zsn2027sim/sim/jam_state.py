"""「渋滞の中にいる」状態（SPEC v5 6.2 節、congestion_detection.mode = "window"）。TraCI を使わない。

  始まり: 直近 window_s の自車の平均速度 < enter_speed かつ 経路に沿って前方に min_vehicles_ahead 台以上
  終わり: 直近 window_s の平均速度 >= exit_speed
  記録が window_s に満たない間（出発から window_s まで）は渋滞と判定しない。
行動してリセットした車両は forget() で記録を消す。列の中にいた時間が平均に残って、行動の直後に
「また渋滞に巻き込まれた」と判定されるのを防ぐため（U ターンで作り直した車両は ID が変わるので同じ扱いになる）。
"""

from __future__ import annotations

from collections import deque
from typing import Callable, Iterable, Optional


class WindowCongestion:
    def __init__(self, *, window_s: float, enter_speed: float, exit_speed: float, min_vehicles_ahead: int) -> None:
        self.window_s = float(window_s)
        self.enter_speed = float(enter_speed)
        self.exit_speed = float(exit_speed)
        self.min_vehicles_ahead = int(min_vehicles_ahead)
        self._history: dict[str, deque] = {}
        self._inside: set[str] = set()

    def record(self, veh_id: str, t: float, distance: float) -> None:
        samples = self._history.setdefault(veh_id, deque())
        samples.append((float(t), float(distance)))
        # 窓の始まりの標本を 1 つ残す
        while len(samples) >= 2 and samples[1][0] <= t - self.window_s + 1e-9:
            samples.popleft()

    def mean_speed(self, veh_id: str) -> Optional[float]:
        samples = self._history.get(veh_id)
        if not samples:
            return None
        (t0, d0), (t1, d1) = samples[0], samples[-1]
        if t1 - t0 < self.window_s - 1e-9:
            return None
        return max(0.0, (d1 - d0) / (t1 - t0))

    def update(self, veh_id: str, count_ahead: Callable[[], int]) -> bool:
        speed = self.mean_speed(veh_id)
        if speed is None:
            return False
        if veh_id in self._inside:
            if speed >= self.exit_speed:
                self._inside.discard(veh_id)
        elif speed < self.enter_speed and count_ahead() >= self.min_vehicles_ahead:
            self._inside.add(veh_id)
        return veh_id in self._inside

    def forget(self, veh_id: str) -> None:
        self._history.pop(veh_id, None)
        self._inside.discard(veh_id)

    def keep_only(self, active_ids: Iterable[str]) -> None:
        active = set(active_ids)
        for veh_id in [v for v in self._history if v not in active]:
            self.forget(veh_id)
