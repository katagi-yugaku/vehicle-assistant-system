"""Strict TOML configuration for ZSN2027 (B23).

All parameters of a run come from one TOML file (plus ``--set`` overrides).
Unknown keys, missing keys and wrong types are errors. The fully resolved
configuration is written to ``run_config.json``.
"""

from __future__ import annotations

import copy
import math
import sys
from pathlib import Path
from typing import Any

if sys.version_info >= (3, 11):
    import tomllib as _toml
else:  # pragma: no cover
    import tomli as _toml

NUM = (int, float)

_ATTR = {"mean": NUM, "sd": NUM}
_ATTR_SET = {
    "theta_rc": _ATTR, "theta_va": _ATTR, "theta_ww": _ATTR,
    "w_tsu": _ATTR, "w_jam": _ATTR, "w_full": _ATTR,
    "U": _ATTR, "D": _ATTR,
}

# Leaf: a type or tuple of types. ("map", leaf): table with arbitrary keys.
SCHEMA: dict[str, Any] = {
    "run": {"name": str},
    "condition": {
        "active_rate": NUM,
        "v2v_capable_rate": NUM,
        "communication_mode": str,
        "car_dependent_rate": NUM,
    },
    "simulation": {
        "end_time": NUM,
        "step_length": NUM,
        "time_to_teleport": NUM,
        "collision_action": str,
        "tls_all_off": bool,
        "stuck_report_threshold": NUM,
        "decision_interval": NUM,
        "congestion_threshold_speed": NUM,
    },
    "network": {"sumocfg": str, "sumocfg_tls_off": str, "start_end_file": str},
    "demand": {
        "num_vehicles": int,
        "vehicle_interval": NUM,
        "departure_process": str,
        "vehicles_by_start_edge": ("map", int),
        "destination_probabilities": ("map", list),
    },
    "vehicle_type": {
        "id": str, "length": NUM, "width": NUM, "min_gap": NUM,
        "max_speed": NUM, "accel": NUM, "decel": NUM,
        "wrong_way_id": str, "wrong_way_vclass": str,
    },
    "pedestrian_type": {"id": str, "speed": NUM},
    "signals": {"program_id": str, "green_s": NUM, "yellow_s": NUM, "tls_ids": list},
    "shelters": ("map", {"capacity": int, "arrival_edge": str}),
    "communication": {"range": NUM, "interval": NUM, "shelter_full_threshold": NUM},
    "information": {
        "tsunami_prefer_newer": bool,
        "route_table_per_shelter": bool,
        "direct_sighting_requires_comm": bool,
        "full_motivation_current_target_only": bool,
    },
    "route_evaluation": {
        "free_flow_speed": NUM,
        "tcur_speed_mode": str,
        "tcur_speed_window_s": NUM,
        "tcur_speed_min_history_s": NUM,
        "tcur_speed_since_signal": bool,
        "tcur_signal_wait": str,
        "tcur_min_speed": NUM,
        "alternative_from_table": bool,
        "require_table_for_candidates": bool,
        "uturn_require_opposite_edge": bool,
        "route_info_ttl_s": NUM,
        "avg_window_s": NUM,
        "avg_window_min_samples": int,
        "travel_time_offset": NUM,
        "fix_forward_target_update": bool,
        "origin_edges": list,
        "initial_common_prefix": list,
        "route_family_markers": dict,
        "allow_same_destination_candidates": bool,
        "allow_same_destination_uturn": bool,
        "uturn_allowed_edges": list,
        "route_change_prohibited_edges": list,
        "jam_gain_threshold_s": NUM,
        "exclude_known_full_shelters": bool,
        "nearest_fallback_without_table": bool,
        "forced_uturn_marks_full": bool,
        "require_positive_gain": bool,
    },
    "tsunami": {"sign_edge": str, "sign_start_time": NUM, "sign_end_time": NUM},
    "driver": {"visibility_distance": NUM},
    "motivation": {
        "base": {
            "b_min": NUM, "b_max": NUM, "k1": NUM, "k2": NUM, "t1": NUM, "t2": NUM,
            "table_max_time": int,
        },
        "info": {
            "rho": {"tsu": NUM, "jam": NUM, "full": NUM},
            "delta": {"tsu": NUM, "jam": NUM, "full": NUM},
            "table_max_time": int,
        },
    },
    "attributes": {"active": _ATTR_SET, "cautious": _ATTR_SET},
    "attributes_truncation": {"lower": NUM, "applies_to": list},
    "behavior_model": {"majority_count_cap": int, "use_majority_m_min": bool, "majority_m_min": NUM},
    "behavior": {
        "reset_after_action": bool,
        "carry_over_motivation": bool,
        "action_selection": str,
        "max_route_changes": int,
        "uturn_blocked_by_wrong_way": bool,
        "uturn_clear_distance": NUM,
        "wrong_way_start_clear_distance": NUM,
        "route_change_while_wrong_way": bool,
        "full_shelter_check_edges": list,
        "full_shelter_check_threshold": NUM,
        "full_shelter_check_distance": NUM,
        "wrong_way_lane_index": int,
        "wrong_way_lane_change_duration": NUM,
        "wrong_way_lane_change_mode": int,
        "wrong_way_forbidden_edges": list,
        "wrong_way_slow_speed": NUM,
        "wrong_way_slow_duration": NUM,
        "head_on_distance": NUM,
        "wrong_way_confirm_window": NUM,
        "ww_dismount_enabled": bool,
        "ww_dismount_terminal_edges": list,
        "ww_dismount_stop_margin": NUM,
        "ww_dismount_queue_gap": NUM,
        "ww_dismount_entry_gap": NUM,
        "ww_dismount_zone_edges": list,
        "abandoned_block_duration": NUM,
        "abandoned_after_block": str,
        "abandoned_pass_speed": NUM,
        "abandoned_pass_blocked_by_wrong_way": bool,
        "head_on_opposite_lane_index": int,
        "abandonment_forbidden_edges": list,
    },
    "lane_change": {"initial_mode": int, "per_step_mode": int, "preserve_wrong_way_mode": bool},
    "slope_control": {
        "v_free": NUM, "v_min": NUM, "gap_min": NUM, "tau": NUM, "alpha": NUM,
        "slow_time": NUM, "density_radius": NUM, "density_normalizer": NUM,
        "density_coeff_k": NUM, "density_coeff_inflection": NUM, "density_coeff_min": NUM,
        "shelters": list,
    },
    "congestion_detection": {
        "leader_search_dist": NUM,
        "leader_gap_threshold": NUM,
        "density_threshold": NUM,
        "front_vehicle_threshold": int,
        "mode": str,
        "window_s": NUM,
        "enter_speed": NUM,
        "exit_speed": NUM,
        "ahead_distance": NUM,
        "min_vehicles_ahead": int,
    },
    "section_congestion": {
        "interval_s": NUM,
        "speed_threshold": NUM,
        "min_vehicles": int,
        "min_duration_s": NUM,
        "sections": ("map", list),
    },
}

COMMUNICATION_MODES = ("none", "v2v_only", "v2v_dtn")


class ConfigError(ValueError):
    pass


def _check(value: Any, spec: Any, path: str) -> None:
    if isinstance(spec, dict):
        if not isinstance(value, dict):
            raise ConfigError(f"{path}: table expected, got {type(value).__name__}")
        unknown = sorted(set(value) - set(spec))
        if unknown:
            raise ConfigError(f"{path}: unknown key(s) {unknown}")
        missing = sorted(set(spec) - set(value))
        if missing:
            raise ConfigError(f"{path}: missing key(s) {missing}")
        for key, sub in spec.items():
            _check(value[key], sub, f"{path}.{key}" if path else key)
        return
    if isinstance(spec, tuple) and len(spec) == 2 and spec[0] == "map":
        if not isinstance(value, dict) or not value:
            raise ConfigError(f"{path}: non-empty table expected")
        for key, sub in value.items():
            _check(sub, spec[1], f"{path}.{key}")
        return
    types = spec if isinstance(spec, tuple) else (spec,)
    if isinstance(value, bool) and bool not in types:
        raise ConfigError(f"{path}: bool is not allowed here")
    if not isinstance(value, types):
        raise ConfigError(f"{path}: expected {types}, got {type(value).__name__} ({value!r})")
    if isinstance(value, float) and not math.isfinite(value) and path != "simulation.time_to_teleport":
        raise ConfigError(f"{path}: non-finite value")


def _semantic_checks(cfg: dict) -> None:
    cond = cfg["condition"]
    for key in ("active_rate", "v2v_capable_rate", "car_dependent_rate"):
        if not 0.0 <= float(cond[key]) <= 1.0:
            raise ConfigError(f"condition.{key} must be in [0, 1]")
    if cond["communication_mode"] not in COMMUNICATION_MODES:
        raise ConfigError(
            f"condition.communication_mode must be one of {COMMUNICATION_MODES}"
        )
    demand = cfg["demand"]
    total = sum(demand["vehicles_by_start_edge"].values())
    if total != demand["num_vehicles"]:
        raise ConfigError(
            f"demand.vehicles_by_start_edge sums to {total}, "
            f"but demand.num_vehicles = {demand['num_vehicles']}"
        )
    for edge, probs in demand["destination_probabilities"].items():
        if edge not in demand["vehicles_by_start_edge"]:
            raise ConfigError(f"demand.destination_probabilities.{edge}: not a start edge")
        if abs(sum(float(p) for p in probs) - 1.0) > 1e-9:
            raise ConfigError(f"demand.destination_probabilities.{edge}: must sum to 1")
    for type_name, attrs in cfg["attributes"].items():
        for attr, spec in attrs.items():
            if float(spec["sd"]) < 0:
                raise ConfigError(f"attributes.{type_name}.{attr}.sd must be >= 0")
    rev = cfg["route_evaluation"]
    if rev["tcur_speed_mode"] not in ("edge_last_step", "own_recent"):
        raise ConfigError("route_evaluation.tcur_speed_mode must be edge_last_step or own_recent")
    if rev["tcur_signal_wait"] not in ("off",):
        raise ConfigError("route_evaluation.tcur_signal_wait: only 'off' is supported (SIGNAL_WAIT_S is JIP-network specific)")
    arrival_edges = {s["arrival_edge"] for s in cfg["shelters"].values()}
    if not set(rev["route_change_prohibited_edges"]) >= arrival_edges:
        raise ConfigError("route_evaluation.route_change_prohibited_edges must include every arrival edge")
    unknown_attrs = set(cfg["attributes_truncation"]["applies_to"]) - set(_ATTR_SET)
    if unknown_attrs:
        raise ConfigError(f"attributes_truncation.applies_to: unknown attributes {sorted(unknown_attrs)}")
    behavior = cfg["behavior"]
    if behavior["action_selection"] not in ("theta_order", "first_crossing"):
        raise ConfigError("behavior.action_selection must be theta_order or first_crossing")
    if behavior["carry_over_motivation"] and not behavior["reset_after_action"]:
        raise ConfigError("behavior.carry_over_motivation requires reset_after_action = true")
    if behavior["max_route_changes"] < 0:
        raise ConfigError("behavior.max_route_changes must be >= 0 (0 = no limit)")
    if behavior["uturn_clear_distance"] < 0 or behavior["wrong_way_start_clear_distance"] < 0:
        raise ConfigError("behavior.uturn_clear_distance / wrong_way_start_clear_distance must be >= 0")
    if behavior["abandoned_after_block"] not in ("remove", "shoulder"):
        raise ConfigError("behavior.abandoned_after_block must be remove or shoulder")
    if behavior["abandoned_pass_speed"] <= 0:
        raise ConfigError("behavior.abandoned_pass_speed must be > 0")
    jam = cfg["congestion_detection"]
    if jam["mode"] not in ("instant", "window"):
        raise ConfigError("congestion_detection.mode must be instant or window")
    if jam["mode"] == "window" and not (jam["window_s"] > 0 and jam["enter_speed"] <= jam["exit_speed"]):
        raise ConfigError("congestion_detection: window_s > 0 and enter_speed <= exit_speed are required")
    unknown_shelters = set(cfg["slope_control"]["shelters"]) - set(cfg["shelters"])
    if unknown_shelters:
        raise ConfigError(f"slope_control.shelters: unknown shelters {sorted(unknown_shelters)}")
    # B(t) の表が終了時刻より短いと、表の最後の値で頭打ちになる（SPEC v5 6.1 節）
    if cfg["motivation"]["base"]["table_max_time"] < cfg["simulation"]["end_time"]:
        raise ConfigError("motivation.base.table_max_time must be >= simulation.end_time")
    if cfg["simulation"]["end_time"] <= 0:
        raise ConfigError("simulation.end_time must be positive")


def _set_dotted(cfg: dict, dotted: str, value: Any) -> None:
    keys = dotted.split(".")
    node = cfg
    for key in keys[:-1]:
        if key not in node or not isinstance(node[key], dict):
            raise ConfigError(f"--set {dotted}: unknown path")
        node = node[key]
    if keys[-1] not in node:
        raise ConfigError(f"--set {dotted}: unknown key")
    node[keys[-1]] = value


def parse_override(text: str) -> tuple[str, Any]:
    """Parse ``a.b.c=VALUE`` where VALUE is a TOML value (e.g. 0.5, "x", [1, 2])."""
    if "=" not in text:
        raise ConfigError(f"--set expects KEY=VALUE, got {text!r}")
    key, raw = text.split("=", 1)
    try:
        value = _toml.loads(f"v = {raw.strip()}")["v"]
    except _toml.TOMLDecodeError:
        value = raw.strip()  # bare string
    return key.strip(), value


def load_config(path: str | Path, overrides: list[str] | None = None) -> dict:
    path = Path(path)
    with path.open("rb") as handle:
        cfg = _toml.load(handle)
    for text in overrides or []:
        key, value = parse_override(text)
        _set_dotted(cfg, key, value)
    _check(cfg, SCHEMA, "")
    _semantic_checks(cfg)
    return copy.deepcopy(cfg)
