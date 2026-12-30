"""Debug output and exception counters for ZSN2027 (B24).

- ``dprint`` prints only when the run was started with ``--debug``.
- ``note_exception`` counts an expected (TraCI) exception by category.
  The counts are written to ``summary.json`` so that swallowed errors stay visible.
"""

from __future__ import annotations

from collections import Counter

DEBUG: bool = False
EXCEPTION_COUNTS: Counter = Counter()


def set_debug(flag: bool) -> None:
    global DEBUG
    DEBUG = bool(flag)


def dprint(*args, **kwargs) -> None:
    if DEBUG:
        print(*args, **kwargs)


def note_exception(category: str, exc: BaseException | None = None) -> None:
    EXCEPTION_COUNTS[category] += 1
    if DEBUG and exc is not None:
        print(f"[exception:{category}] {type(exc).__name__}: {exc}")


def exception_counts() -> dict[str, int]:
    return dict(sorted(EXCEPTION_COUNTS.items()))


def reset() -> None:
    EXCEPTION_COUNTS.clear()
