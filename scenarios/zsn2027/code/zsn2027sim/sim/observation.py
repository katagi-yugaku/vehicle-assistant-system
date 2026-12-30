"""Drivers observed by a target driver (A7). TraCI is used only to collect positions; counting is
core.behavior_model.count_observed.

Observed set (DICOMO2026 の修正, Phase 2):
  - vehicles on the same edge and on the opposite edge (both directions of the same road),
  - pedestrians, i.e. drivers who abandoned their vehicles (action "va"),
  within driver.visibility_distance [m]. o_i and n_{i,a} are counted from this one set.
  Vehicles left on the road after abandonment have no driver and are not observed (their pedestrian is).
  A vehicle's action is its Agent's action name ("rc" after a route change, including U-turns and the
  forced U-turn at a full shelter, "ww" after a confirmed wrong-way manoeuvre).
"""

from __future__ import annotations

import traci

from zsn2027sim.core.behavior_model import Observed
from zsn2027sim.sim.traci_cache import (
    get_edge_vehicle_ids_cached,
    get_person_position_cached,
    get_vehicle_position_cached,
)

_EDGE_IDS: frozenset | None = None


def reset() -> None:
    global _EDGE_IDS
    _EDGE_IDS = None


def opposite_edge(edge_id: str) -> str | None:
    """Opposite-direction edge (E1 ↔ -E1); None if it does not exist or edge_id is internal."""
    global _EDGE_IDS
    if not edge_id or edge_id.startswith(":"):
        return None
    if _EDGE_IDS is None:
        _EDGE_IDS = frozenset(traci.edge.getIDList())
    candidate = edge_id[1:] if edge_id.startswith("-") else "-" + edge_id
    return candidate if candidate in _EDGE_IDS else None


def observed_drivers(vehID: str, edge_id: str, *, step_cache, agent_by_vehID: dict, pedestrian_ids,
                     driverless_vehicle_ids) -> tuple[float, float, list]:
    x, y = get_vehicle_position_cached(vehID, step_cache=step_cache)
    others: list = []
    edges = [edge_id]
    opp = opposite_edge(edge_id)
    if opp is not None:
        edges.append(opp)
    for edge in edges:
        for other in get_edge_vehicle_ids_cached(edge, step_cache=step_cache):
            if other == vehID or other in driverless_vehicle_ids:
                continue
            agent = agent_by_vehID.get(other)
            if agent is None:
                continue
            ox, oy = get_vehicle_position_cached(other, step_cache=step_cache)
            action = agent.get_agent_action_name()
            others.append(Observed(ox, oy, action if action in ("rc", "ww") else ""))
    for person in pedestrian_ids:
        px, py = get_person_position_cached(person, step_cache=step_cache)
        others.append(Observed(px, py, "va"))
    return x, y, others
