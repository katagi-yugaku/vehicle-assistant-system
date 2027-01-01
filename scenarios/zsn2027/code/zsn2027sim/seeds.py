"""Named random streams derived from one master seed (B1).

Every source of randomness gets its own stream so that changing one condition
does not shift the random numbers used elsewhere:

- ``attribute_type``  : one U(0,1) per driver. Driver i is "active" iff u_i < R,
                        so the active sets are nested (R=0.1 ⊂ 0.5 ⊂ 0.9) for the same seed.
- ``attribute_value`` : attribute draws (θ, w, U, D). The same number of draws is taken
                        for every driver in a fixed order, so a driver's draws do not depend on R.
- ``equipment``       : one U(0,1) per vehicle. Equipped iff u_i < p (nested in p).
- ``demand``          : destination choice of the generated vehicles.
- ``departure``       : departure times when demand.departure_process = "poisson" (2026-12-30).
                        Seeds are derived from the stream name, so adding this stream does not change the others.
- ``car_dependent``   : one U(0,1) per driver. Cannot evacuate without a car iff u_i < rate (nested; SPEC v5 6.6).
- ``sumo``            : integer passed to SUMO ``--seed``.

Python's ``random`` and NumPy's global state are not used by the simulation code.
"""

from __future__ import annotations

import hashlib

import numpy as np

STREAM_NAMES = ("attribute_type", "attribute_value", "equipment", "demand", "sumo", "departure", "car_dependent")
_NAMESPACE = "zsn2027"


def derive_seed(master_seed: int, stream: str) -> int:
    if stream not in STREAM_NAMES:
        raise ValueError(f"unknown random stream: {stream!r}")
    digest = hashlib.blake2b(
        f"{_NAMESPACE}:{int(master_seed)}:{stream}".encode("utf-8"), digest_size=8
    ).digest()
    return int.from_bytes(digest, "big") & ((1 << 63) - 1)


def make_rng(master_seed: int, stream: str) -> np.random.Generator:
    return np.random.Generator(np.random.PCG64(derive_seed(master_seed, stream)))


def sumo_seed(master_seed: int) -> int:
    # SUMO accepts a 32-bit signed int.
    return derive_seed(master_seed, "sumo") % (2**31 - 1)


def all_stream_seeds(master_seed: int) -> dict[str, int]:
    seeds = {name: derive_seed(master_seed, name) for name in STREAM_NAMES}
    seeds["sumo"] = sumo_seed(master_seed)
    return seeds
