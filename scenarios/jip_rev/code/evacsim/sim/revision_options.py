# =========================
# Revision (JIP 26-S015f) switches
# =========================
#
# このモジュールは改訂作業で追加した修正をフラグで切り替えるためのもの。
# すべてのフラグの既定値は「元のコードと同じ動作」になるように決めてある。
#
#   fix_origin_edge         (B1) E0 を E1 と同じ「分岐前の区間」として扱う
#   fix_pre_x_alternatives  (B3) 4 経路構成の E1/E0 で代替経路を共有平均から選ぶ
#   seed                    (B4) random と numpy の乱数シード(未指定なら元の動作)
#   save_raw                (B5) 1 回ごとの生データを JSON で保存する
#   log_sections            (M1/R2-3) 30 s ごとの道路区間ごとの車両数と平均速度
#   travel_time_offset      (B6) 旅行時間から差し引く値(元は 100 s)
#   communication_mode      (B2) legacy / v2v_dtn / v2v_only
#   fix_alternative_from_table  分岐後の代替経路の時間を原稿の式 (1) どおり
#                           「交差点まで自由流 + その先は表」で計算する(E4 で使う修正)
#   log_information         (M3) 通信ラウンドごとの車両位置・情報の有無と古さ・連結成分を記録する
#                           (round 単位の通信のときだけ。結果は変えない)
#   vehicle_max_speed       車両の最高速度 [m/s](未指定なら SUMO の既定 = 道路の制限速度まで出る)。原稿 Table 1 は 9.0
#   free_flow_speed         判断の見積もりに使う自由流速度 [m/s](元は 11.0)
#   avg_window_s            経路別平均を直近 W 秒の到着だけで計算する(未指定なら元の累積平均)
#   avg_window_min_samples  窓内の台数がこれ未満なら、その経路の直近 n 台まで広げる(既定 3)
#   theta_truncate_min      経路変更の閾値 θ を下限で切った切断正規分布 TN(μθ, σθ², min, ∞) にする
#                           (未指定なら元の正規分布。μθ・σθ は元の正規分布の値のまま。
#                           1 人 1 個の乱数を逆関数法で写すので、他の乱数の並びは元と同じ)
#   log_decisions           経路変更の判断ごとに、持っていた情報・見積もった短縮時間・閾値 θ・結果を記録する
#                           (decisions.jsonl.gz。結果は変えない)
#   --- 2026-12-10 追加(revision/IMPL_TCUR_OWN_SPEED.md)---
#   tcur_speed_mode         分岐後の T_cur に使う速度:"edge_last_step"(元:今いる edge の直前 1 ステップの全車平均)
#                           / "own_recent"(自車の過去 N 秒の平均速度。原稿 3.3 節)(§1〜§8)
#   tcur_speed_window_s     N [s](既定 60)
#   tcur_speed_min_history_s  これより短い記録しかなければ自由流速度を使う(既定 10)
#   tcur_speed_since_x      own_recent の窓を「X を過ぎてから」に限る(X の信号待ちを T_cur に入れない。12/10 追加、要決定)
#   tcur_speed_since_signal own_recent の窓を「最後に信号交差点を通過してから」に限る(X・Y・Z すべて。12/10 追加)
#   tcur_min_speed          T_cur の速度の下限 [m/s](既定 1.8。元の MIN_ROUTE_EVALUATION_SPEED)
#   majority_require_positive_gain  同調で従うと決まっても、最短候補の短縮時間 > 0 のときだけ実行する(§9、案 B)
#   majority_follow_mode    同調で従った後の経路の選び方:"legacy_uturn"(元の 2 経路:もう一方の入口へ U ターン)
#                           / "best_maneuver"(式 (1) の候補のうち見積もり時間が最短。4 経路と同じ)(§10)
#   tls_layout              信号:"original"(元の net)/ "paper_xyz"(原稿どおり X・Y・Z だけ)(§11)
#   tls_green_s / tls_yellow_s  paper_xyz の青・黄の秒数(既定 35 / 8)
#   fix_forward_target_update  前方変更の後に Agent と VehicleInfo の目的の入口を更新する(B4、§12)
#   --- 2026-12-14 追加(v3、JIP 26-S015f 改訂 v3)---
#   tls_layout = "paper_x"  2 経路(1-1-2)専用:信号は X だけ(Y・Z には交差道路がない)。1-1-4 で指定するとエラー
#   route_change_policy     経路変更の回数制限:"once"(元:1 台 1 回)/ "per_junction"
#                           (判断地点ごとに 1 回・走った edge に戻らない・同調は 1 台 1 回)
#   route_info_ttl_s        経路情報(route_average_time)の有効期限 [s](未指定 = 期限なし = 元の動作)。
#                           current_time − source_time > TTL の表は判断に使わず、DTN で送らない
#   tls_x_phase             X の現示の組み方:"e20_with_a"(元:現示 1 = E20 と -E43、現示 2 = -E22)/
#                           "returns_together"(現示 1 = E20 だけ、現示 2 = -E43 と -E22。U ターンで戻る車が
#                           相手の経路へ譲らずに曲がれる)。paper_xyz / paper_x のときだけ。秒数は同じ
#   depart_interval_s       出発間隔を一定 [s] にする(未指定 = 元:1 台目 4.0 s から 400 台目 3.0 s へ直線的に縮める)
#   initial_route_b_share   最初に避難所 B(E13)へ向かう車の割合(未指定 = 元:設定ファイルの choice_shortest_route_rate)
#   --- 2026-12-18 追加(v3g:4 経路の初期経路と候補の規則)---
#   initial_alt_share       迂回側の初期割合 s。指定すると初期経路を routeID で明示し、台数を固定する
#                           (各車の経路の順番だけを乱数で決める。乱数は seed から作る別系列)。
#                           2 経路:E0_E16_0 = 1 − s、E0_E13_0 = s
#                           4 経路:E0_E16_0 = 1 − 1.5 s、E0_E13_1 = E0_E13_0 = E0_E16_1 = s/2
#                           (X での分かれ方も入口の割合も (1 − s) : s で 2 経路と同じ。s = 0.1 → 85/5/5/5)
#                           未指定 = 元(行き先を確率で引き、経路は findRoute の最短経路)
#   require_table_for_candidates  分岐後の候補を、共有された表に値がある経路に限る
#                           (前方変更:候補の経路の表の値があるとき、U ターン:合流する表の経路があるとき)。
#                           分岐前(select_pre_x_alternative)と同じ規則。未指定 = 元(表になければ自由流で見積もる)
#   tcur_signal_wait        (v3h、指示書 §15)"off"(元)/ "separate":信号の流入 edge で止まっていた時間を
#                           自車の平均速度の窓から除き、判断時に信号の手前で止まっていれば残りの赤の期待値
#                           (赤 = 青 + 黄 の半分、paper の信号で 21.5 s)を T_cur とその信号を通る前方変更の候補に足す
#   v3 のフラグは既定値のとき raw.json の flags に出さない(4e811cf と raw.json を完全一致させるため)。
#
# 注意:
#   - TOML の設定キーで受け取る。--seed と --raw-output はコマンドラインでも
#     受け取り、TOML より優先する(runner の位置引数を崩さないよう、
#     bootstrap() で sys.argv から取り除く)。
#   - communication_mode が v2v_dtn / v2v_only のときは、jip/v2v-only (eda485c)
#     から取り込んだ VehicleInfo_round / communication_round を
#     evacsim.agents.VehicleInfo / evacsim.sim.communication として登録する。
#     そのため bootstrap() は runner が evacsim の他のモジュールを import する
#     前に呼ぶ必要がある。
#   - このモジュール自身は traci も VehicleInfo も import しない。

from __future__ import annotations

import json
import math
import os
import sys
from dataclasses import asdict, dataclass, field, is_dataclass
from pathlib import Path
from typing import Any

if sys.version_info >= (3, 11):
    import tomllib as _toml_loader
else:  # pragma: no cover - Python 3.10
    import tomli as _toml_loader


LEGACY = "legacy"
V2V_DTN = "v2v_dtn"
V2V_ONLY = "v2v_only"
COMMUNICATION_MODES = (LEGACY, V2V_DTN, V2V_ONLY)
ROUND_BASED_MODES = (V2V_DTN, V2V_ONLY)
TCUR_SPEED_MODES = ("edge_last_step", "own_recent")
MAJORITY_FOLLOW_MODES = ("legacy_uturn", "best_maneuver")
TLS_LAYOUTS = ("original", "paper_xyz", "paper_x")
ROUTE_CHANGE_POLICIES = ("once", "per_junction")
TLS_X_PHASES = ("e20_with_a", "returns_together")
# v3 で足したフラグと既定値。既定値のときは as_dict()(raw.json の flags)に出さない。
_V3_DEFAULTS: dict[str, Any] = {"route_change_policy": "once", "route_info_ttl_s": None,
                                 "tls_x_phase": "e20_with_a", "depart_interval_s": None,
                                 "initial_route_b_share": None,
                                 "initial_alt_share": None, "require_table_for_candidates": False,
                                 "tcur_signal_wait": "off"}

_BOOL_TRUE = {"1", "true", "yes", "on"}
_BOOL_FALSE = {"0", "false", "no", "off"}


@dataclass
class RevisionOptions:
    fix_origin_edge: bool = False
    fix_pre_x_alternatives: bool = False
    fix_alternative_from_table: bool = False
    seed: int | None = None
    save_raw: bool = False
    raw_output: str = "raw.json"
    log_sections: bool = False
    section_interval: float = 30.0
    travel_time_offset: float = 100.0
    communication_mode: str = LEGACY
    end_simulation_time: float | None = None
    log_information: bool = False
    log_decisions: bool = False
    vehicle_max_speed: float | None = None
    free_flow_speed: float = 11.0
    avg_window_s: float | None = None
    avg_window_min_samples: int = 3
    theta_truncate_min: float | None = None
    information_output: str | None = None   # 未指定なら raw_output と同じ場所の information.jsonl.gz
    tcur_speed_mode: str = "edge_last_step"
    tcur_speed_window_s: float = 60.0
    tcur_speed_min_history_s: float = 10.0
    tcur_min_speed: float = 1.8
    tcur_speed_since_x: bool = False
    tcur_speed_since_signal: bool = False
    majority_require_positive_gain: bool = False
    majority_follow_mode: str = "legacy_uturn"
    tls_layout: str = "original"
    tls_green_s: float = 35.0
    tls_yellow_s: float = 8.0
    fix_forward_target_update: bool = False
    route_change_policy: str = "once"
    route_info_ttl_s: float | None = None
    tls_x_phase: str = "e20_with_a"
    depart_interval_s: float | None = None
    initial_route_b_share: float | None = None
    initial_alt_share: float | None = None
    require_table_for_candidates: bool = False
    tcur_signal_wait: str = "off"
    config_path: str | None = None

    @property
    def round_based_communication(self) -> bool:
        return self.communication_mode in ROUND_BASED_MODES

    @property
    def any_output(self) -> bool:
        return self.save_raw or self.log_sections

    @property
    def per_junction(self) -> bool:
        return self.route_change_policy == "per_junction"

    def as_dict(self) -> dict[str, Any]:
        d = asdict(self)
        for key, default in _V3_DEFAULTS.items():
            if d.get(key) == default:
                d.pop(key, None)
        return d


# 実行中に参照する唯一のインスタンス。bootstrap() で置き換える。
OPTIONS = RevisionOptions()


def _to_bool(key: str, value: Any) -> bool:
    if isinstance(value, bool):
        return value
    text = str(value).strip().lower()
    if text in _BOOL_TRUE:
        return True
    if text in _BOOL_FALSE:
        return False
    raise ValueError(f"{key} must be a boolean: {value!r}")


def options_from_config(cfg: dict) -> RevisionOptions:
    opts = RevisionOptions()
    if "fix_origin_edge" in cfg:
        opts.fix_origin_edge = _to_bool("fix_origin_edge", cfg["fix_origin_edge"])
    if "fix_alternative_from_table" in cfg:
        opts.fix_alternative_from_table = _to_bool(
            "fix_alternative_from_table", cfg["fix_alternative_from_table"]
        )
    if "fix_pre_x_alternatives" in cfg:
        opts.fix_pre_x_alternatives = _to_bool(
            "fix_pre_x_alternatives", cfg["fix_pre_x_alternatives"]
        )
    if cfg.get("seed") is not None:
        opts.seed = int(cfg["seed"])
    if "save_raw" in cfg:
        opts.save_raw = _to_bool("save_raw", cfg["save_raw"])
    if cfg.get("raw_output"):
        opts.raw_output = str(cfg["raw_output"])
    if "log_sections" in cfg:
        opts.log_sections = _to_bool("log_sections", cfg["log_sections"])
    if "section_interval" in cfg:
        opts.section_interval = float(cfg["section_interval"])
    if "travel_time_offset" in cfg:
        opts.travel_time_offset = float(cfg["travel_time_offset"])
    if "communication_mode" in cfg:
        opts.communication_mode = str(cfg["communication_mode"]).strip().lower()
    if cfg.get("end_simulation_time") is not None:
        opts.end_simulation_time = float(cfg["end_simulation_time"])
    if "log_information" in cfg:
        opts.log_information = _to_bool("log_information", cfg["log_information"])
    if cfg.get("vehicle_max_speed") is not None:
        opts.vehicle_max_speed = float(cfg["vehicle_max_speed"])
    if "free_flow_speed" in cfg:
        opts.free_flow_speed = float(cfg["free_flow_speed"])
    if cfg.get("avg_window_s") is not None:
        opts.avg_window_s = float(cfg["avg_window_s"])
    if "avg_window_min_samples" in cfg:
        opts.avg_window_min_samples = int(cfg["avg_window_min_samples"])
    if cfg.get("theta_truncate_min") is not None:
        opts.theta_truncate_min = float(cfg["theta_truncate_min"])
    if "log_decisions" in cfg:
        opts.log_decisions = _to_bool("log_decisions", cfg["log_decisions"])
    if cfg.get("information_output"):
        opts.information_output = str(cfg["information_output"])
    if "tcur_speed_mode" in cfg:
        opts.tcur_speed_mode = str(cfg["tcur_speed_mode"]).strip().lower()
    if cfg.get("tcur_speed_window_s") is not None:
        opts.tcur_speed_window_s = float(cfg["tcur_speed_window_s"])
    if cfg.get("tcur_speed_min_history_s") is not None:
        opts.tcur_speed_min_history_s = float(cfg["tcur_speed_min_history_s"])
    if "tcur_speed_since_signal" in cfg:
        opts.tcur_speed_since_signal = _to_bool("tcur_speed_since_signal", cfg["tcur_speed_since_signal"])
    if "tcur_speed_since_x" in cfg:
        opts.tcur_speed_since_x = _to_bool("tcur_speed_since_x", cfg["tcur_speed_since_x"])
    if cfg.get("tcur_min_speed") is not None:
        opts.tcur_min_speed = float(cfg["tcur_min_speed"])
    if "majority_require_positive_gain" in cfg:
        opts.majority_require_positive_gain = _to_bool(
            "majority_require_positive_gain", cfg["majority_require_positive_gain"])
    if "majority_follow_mode" in cfg:
        opts.majority_follow_mode = str(cfg["majority_follow_mode"]).strip().lower()
    if "tls_layout" in cfg:
        opts.tls_layout = str(cfg["tls_layout"]).strip().lower()
    if cfg.get("tls_green_s") is not None:
        opts.tls_green_s = float(cfg["tls_green_s"])
    if cfg.get("tls_yellow_s") is not None:
        opts.tls_yellow_s = float(cfg["tls_yellow_s"])
    if "fix_forward_target_update" in cfg:
        opts.fix_forward_target_update = _to_bool(
            "fix_forward_target_update", cfg["fix_forward_target_update"])
    if "route_change_policy" in cfg:
        opts.route_change_policy = str(cfg["route_change_policy"]).strip().lower()
    if cfg.get("route_info_ttl_s") is not None:
        opts.route_info_ttl_s = float(cfg["route_info_ttl_s"])
    if "tls_x_phase" in cfg:
        opts.tls_x_phase = str(cfg["tls_x_phase"]).strip().lower()
    if cfg.get("depart_interval_s") is not None:
        opts.depart_interval_s = float(cfg["depart_interval_s"])
    if cfg.get("initial_route_b_share") is not None:
        opts.initial_route_b_share = float(cfg["initial_route_b_share"])
    if cfg.get("initial_alt_share") is not None:
        opts.initial_alt_share = float(cfg["initial_alt_share"])
    if "require_table_for_candidates" in cfg:
        opts.require_table_for_candidates = _to_bool(
            "require_table_for_candidates", cfg["require_table_for_candidates"])
    if "tcur_signal_wait" in cfg:
        opts.tcur_signal_wait = str(cfg["tcur_signal_wait"]).strip().lower()
    validate(opts)
    return opts


def validate(opts: RevisionOptions) -> None:
    if opts.communication_mode not in COMMUNICATION_MODES:
        raise ValueError(
            f"communication_mode must be one of {COMMUNICATION_MODES}: "
            f"{opts.communication_mode!r}"
        )
    if opts.seed is not None and not 0 <= opts.seed <= 0xFFFFFFFF:
        raise ValueError(f"seed must be a 32-bit unsigned integer: {opts.seed}")
    if opts.section_interval <= 0:
        raise ValueError("section_interval must be positive")
    if not math.isfinite(opts.travel_time_offset):
        raise ValueError("travel_time_offset must be finite")
    if opts.vehicle_max_speed is not None and not opts.vehicle_max_speed > 0:
        raise ValueError("vehicle_max_speed must be positive")
    if opts.avg_window_s is not None and not opts.avg_window_s > 0:
        raise ValueError("avg_window_s must be positive")
    if opts.avg_window_min_samples < 1:
        raise ValueError("avg_window_min_samples must be >= 1")
    if opts.theta_truncate_min is not None and not math.isfinite(opts.theta_truncate_min):
        raise ValueError("theta_truncate_min must be finite")
    if not opts.free_flow_speed > 0:
        raise ValueError("free_flow_speed must be positive")
    if opts.end_simulation_time is not None and opts.end_simulation_time <= 0:
        raise ValueError("end_simulation_time must be positive")
    if opts.tcur_speed_mode not in TCUR_SPEED_MODES:
        raise ValueError(f"tcur_speed_mode must be one of {TCUR_SPEED_MODES}: {opts.tcur_speed_mode!r}")
    if not opts.tcur_speed_window_s > 0:
        raise ValueError("tcur_speed_window_s must be positive")
    if not 0 < opts.tcur_speed_min_history_s <= opts.tcur_speed_window_s:
        raise ValueError("tcur_speed_min_history_s must be in (0, tcur_speed_window_s]")
    if opts.tcur_speed_since_signal and opts.tcur_speed_mode != "own_recent":
        raise ValueError("tcur_speed_since_signal requires tcur_speed_mode = 'own_recent'")
    if opts.tcur_speed_since_x and opts.tcur_speed_mode != "own_recent":
        raise ValueError("tcur_speed_since_x requires tcur_speed_mode = 'own_recent'")
    if not opts.tcur_min_speed > 0:
        raise ValueError("tcur_min_speed must be positive")
    if opts.majority_follow_mode not in MAJORITY_FOLLOW_MODES:
        raise ValueError(f"majority_follow_mode must be one of {MAJORITY_FOLLOW_MODES}: {opts.majority_follow_mode!r}")
    if opts.majority_require_positive_gain and opts.majority_follow_mode != "best_maneuver":
        raise ValueError("majority_require_positive_gain requires majority_follow_mode = 'best_maneuver'")
    if opts.tls_layout not in TLS_LAYOUTS:
        raise ValueError(f"tls_layout must be one of {TLS_LAYOUTS}: {opts.tls_layout!r}")
    for key in ("tls_green_s", "tls_yellow_s"):
        v = getattr(opts, key)
        if not (v > 0 and float(v).is_integer()):
            raise ValueError(f"{key} must be a positive whole number of seconds (step length is 1 s): {v}")
    if opts.route_change_policy not in ROUTE_CHANGE_POLICIES:
        raise ValueError(f"route_change_policy must be one of {ROUTE_CHANGE_POLICIES}: {opts.route_change_policy!r}")
    if opts.per_junction and opts.majority_follow_mode != "best_maneuver":
        # legacy_uturn(1-1-2 の元の同調)は候補の評価を通らないので「走った edge に戻らない」を入れられない
        raise ValueError("route_change_policy = 'per_junction' requires majority_follow_mode = 'best_maneuver'")
    if opts.depart_interval_s is not None and not (math.isfinite(opts.depart_interval_s) and opts.depart_interval_s > 0):
        raise ValueError(f"depart_interval_s must be positive: {opts.depart_interval_s}")
    if opts.initial_route_b_share is not None and not 0.0 <= opts.initial_route_b_share <= 1.0:
        raise ValueError(f"initial_route_b_share must be in [0, 1]: {opts.initial_route_b_share}")
    if opts.initial_alt_share is not None:
        if not (math.isfinite(opts.initial_alt_share) and 0.0 <= opts.initial_alt_share <= 2.0 / 3.0):
            raise ValueError(f"initial_alt_share must be in [0, 2/3]: {opts.initial_alt_share}")
        if opts.initial_route_b_share is not None:
            raise ValueError("initial_alt_share and initial_route_b_share cannot be used together")
    if opts.require_table_for_candidates and not opts.fix_alternative_from_table:
        raise ValueError("require_table_for_candidates requires fix_alternative_from_table = true")
    if opts.tcur_signal_wait not in ("off", "separate"):
        raise ValueError(f"tcur_signal_wait must be 'off' or 'separate': {opts.tcur_signal_wait!r}")
    if opts.tcur_signal_wait == "separate":
        if opts.tcur_speed_mode != "own_recent":
            raise ValueError("tcur_signal_wait = 'separate' requires tcur_speed_mode = 'own_recent'")
        if opts.tls_layout not in ("paper_xyz", "paper_x"):
            raise ValueError("tcur_signal_wait = 'separate' requires tls_layout = 'paper_xyz' or 'paper_x'")
    if opts.tls_x_phase not in TLS_X_PHASES:
        raise ValueError(f"tls_x_phase must be one of {TLS_X_PHASES}: {opts.tls_x_phase!r}")
    if opts.tls_x_phase != "e20_with_a" and opts.tls_layout not in ("paper_xyz", "paper_x"):
        raise ValueError("tls_x_phase = 'returns_together' requires tls_layout = 'paper_xyz' or 'paper_x'")
    if opts.route_info_ttl_s is not None:
        if not (math.isfinite(opts.route_info_ttl_s) and opts.route_info_ttl_s > 0):
            raise ValueError(f"route_info_ttl_s must be positive: {opts.route_info_ttl_s}")
        if not opts.round_based_communication:
            # legacy の表の鍵は受信時刻なので、元の情報の時刻で期限を判定できない
            raise ValueError("route_info_ttl_s requires communication_mode = 'v2v_only' or 'v2v_dtn'")


INITIAL_ROUTE_IDS_BY_LAYOUT = {
    "1-1-2": ("E0_E16_0", "E0_E13_0"),
    "1-1-4": ("E0_E16_0", "E0_E13_1", "E0_E13_0", "E0_E16_1"),
}


def signal_wait_s(opts: RevisionOptions) -> float:
    """v3h:残りの赤の期待値 = 赤の長さ / 2。paper の信号は 2 現示で、赤 = 相手の青 + 黄。"""
    return (float(opts.tls_green_s) + float(opts.tls_yellow_s)) / 2.0


def initial_route_counts(layout: str, alt_share: float, num_vehicles: int) -> list[tuple[str, int]]:
    """v3g:initial_alt_share から経路ごとの初期台数を決める(端数は E0_E16_0 に寄せる)。"""
    s = float(alt_share)
    if layout == "1-1-2":
        shares = [1.0 - s, s]
    elif layout == "1-1-4":
        shares = [1.0 - 1.5 * s, s / 2.0, s / 2.0, s / 2.0]
    else:
        raise ValueError(f"initial_alt_share is not defined for layout {layout!r}")
    route_ids = INITIAL_ROUTE_IDS_BY_LAYOUT[layout]
    counts = [int(math.floor(x * num_vehicles + 1e-9)) for x in shares]
    counts[0] += int(num_vehicles) - sum(counts)
    return list(zip(route_ids, counts))


def initial_route_sequence(layout: str, alt_share: float, num_vehicles: int, seed) -> list[str]:
    """v3g:台数を固定した初期経路の列(順番だけ乱数。グローバルの random は使わない)。"""
    import random as _random
    seq: list[str] = []
    for route_id, n in initial_route_counts(layout, alt_share, num_vehicles):
        seq.extend([route_id] * n)
    _random.Random(0x5EED0000 + (int(seed) if seed is not None else 0)).shuffle(seq)
    return seq


def validate_layout(opts: RevisionOptions, layout: str) -> None:
    """構成ごとの制約(v3):paper_x は 2 経路(1-1-2)専用。"""
    if opts.tls_layout == "paper_x" and layout and layout != "1-1-2":
        raise ValueError(f"tls_layout = 'paper_x' is only for 1-1-2 (layout={layout})")


def _pop_option(argv: list[str], name: str) -> str | None:
    """argv から ``--name VALUE`` / ``--name=VALUE`` を取り除いて値を返す。"""
    value = None
    i = 0
    while i < len(argv):
        arg = argv[i]
        if arg == name:
            if i + 1 >= len(argv):
                raise ValueError(f"{name} requires a value")
            value = argv[i + 1]
            del argv[i:i + 2]
            continue
        if arg.startswith(name + "="):
            value = arg.split("=", 1)[1]
            del argv[i]
            continue
        i += 1
    return value


def _find_config_path(argv: list[str]) -> str | None:
    for arg in argv[1:]:
        if arg.endswith(".toml"):
            return arg
    return None


def bootstrap(
    argv: list[str] | None = None,
    *,
    supported_modes: tuple[str, ...] = COMMUNICATION_MODES,
    layout: str = "",
) -> RevisionOptions:
    """
    runner の先頭で呼ぶ。

    1. sys.argv から --seed / --raw-output を取り除く(元の位置引数の解釈を保つ)。
    2. TOML を読んでフラグを決める。
    3. round 単位の通信方式なら、取り込んだ実装をモジュールとして登録する。
    """
    global OPTIONS
    if argv is None:
        argv = sys.argv

    cli_seed = _pop_option(argv, "--seed")
    cli_raw_output = _pop_option(argv, "--raw-output")
    cli_mode = _pop_option(argv, "--communication-mode")

    config_path = _find_config_path(argv)
    cfg: dict = {}
    if config_path is not None and Path(config_path).is_file():
        with open(config_path, "rb") as f:
            cfg = _toml_loader.load(f)

    opts = options_from_config(cfg)
    opts.config_path = config_path
    if cli_seed is not None:
        opts.seed = int(cli_seed)
    if cli_raw_output is not None:
        opts.raw_output = cli_raw_output
    if cli_mode is not None:
        opts.communication_mode = cli_mode.strip().lower()
    validate(opts)

    if opts.communication_mode not in supported_modes:
        raise ValueError(
            f"communication_mode={opts.communication_mode!r} is not supported "
            f"by the {layout or 'this'} runner (supported: {supported_modes})"
        )
    validate_layout(opts, layout)

    if opts.round_based_communication:
        install_round_based_communication()

    OPTIONS = opts
    return opts


def install_round_based_communication() -> None:
    """
    jip/v2v-only (eda485c) の VehicleInfo と communication を、元のモジュール名で
    参照されるように登録する。元のファイル(legacy 実装)は変更しない。
    """
    import importlib

    already = [
        name
        for name in ("evacsim.agents.VehicleInfo", "evacsim.sim.communication")
        if name in sys.modules
        and not getattr(sys.modules[name], "__ROUND_BASED__", False)
    ]
    if already:
        raise RuntimeError(
            "round-based communication must be installed before these modules "
            f"are imported: {already}"
        )

    vehicle_info_round = importlib.import_module("evacsim.agents.VehicleInfo_round")
    sys.modules["evacsim.agents.VehicleInfo"] = vehicle_info_round
    communication_round = importlib.import_module("evacsim.sim.communication_round")
    sys.modules["evacsim.sim.communication"] = communication_round


# =========================
# v3(B):経路変更の規則 route_change_policy = "per_junction"
# =========================
PRE_X_POINT = "X"


class PerJunctionRouteChangePolicy:
    """
    「判断地点ごとに 1 回・走った edge に戻らない・同調は 1 台 1 回」の状態を論理車両ごとに持つ。
    traci に依存しない(終点 junction は to_junction(edge) で引く)。U ターンで作り直した車も
    論理車両 ID が同じなので、記録はそのまま引き継がれる。

    判断地点(12/14 著者決定:「次の分岐点」):
      - 分岐前の区間(pre_x_edges。PRE_X_DECISION_EDGES と E20)は 1 つの判断地点 "X"。
      - それ以外は、判断した時点の edge から進行方向へ、分岐のない junction(U ターン以外に
        進める先が 1 本だけ)を通り抜けて最初に着く分岐点(進める先が 2 本以上)。X に着けば "X"、
        行き止まり(避難所の入口の先)ならその junction。例:4 経路の E7・E42・E41 はすべて Y。
        (仕様の字義どおりの「今の edge の終点 junction」では、分岐のない 1204037875 などが別の
        判断地点になり、同じ Y の分岐について 2 回変える車が出た。12/14 のスモーク試験)
      - 内部 edge(":...")にいるときは直前に走った通常 edge で決める。
    """

    def __init__(self, *, pre_x_edges, x_junction_id: str, to_junction, from_junction,
                 outgoing_edges) -> None:
        self.pre_x_edges = frozenset(pre_x_edges)
        self.x_junction_id = str(x_junction_id)
        self._to_junction = to_junction
        self._from_junction = from_junction
        self._outgoing_edges = outgoing_edges
        self._junction_cache: dict[str, str] = {}
        self._point_cache: dict[str, str] = {}
        self.traveled_order: dict[str, list[str]] = {}
        self.traveled: dict[str, set[str]] = {}
        self.used_points: dict[str, dict[str, str]] = {}   # 論理車両 → {判断地点: 理由}
        self.majority_done: set[str] = set()
        self.excluded_candidate_count = 0
        self.skipped_used_point_count = 0

    # --- 走った edge ---
    def note_edge(self, logical_id: str, edge_id: str) -> None:
        if not edge_id or edge_id.startswith(":"):
            return
        order = self.traveled_order.setdefault(logical_id, [])
        if not order or order[-1] != edge_id:
            order.append(edge_id)
        self.traveled.setdefault(logical_id, set()).add(edge_id)

    def revisits(self, logical_id: str, edges) -> bool:
        done = self.traveled.get(logical_id) or ()
        return any(e in done for e in edges if e and not e.startswith(":"))

    def candidate_allowed(self, logical_id: str, *, maneuver_type: str,
                          route_edges_for_sumo=(), u_turn_route=()) -> bool:
        """候補の SUMO 用 edge 列に走った edge(同じ向き)が含まれれば False。
        前方変更の列は今いる edge から始まるので、先頭(今いる edge)は除いて調べる。
        U ターンは作り直した車の経路(findRoute(反対向きの edge, 入口))で調べる。"""
        if maneuver_type == "forward_reroute":
            edges = tuple(route_edges_for_sumo)[1:]
        else:
            edges = tuple(u_turn_route)
        ok = not self.revisits(logical_id, edges)
        if not ok:
            self.excluded_candidate_count += 1
        return ok

    # --- 判断地点 ---
    def _junction(self, edge_id: str) -> str:
        j = self._junction_cache.get(edge_id)
        if j is None:
            j = str(self._to_junction(edge_id))
            self._junction_cache[edge_id] = j
        return j

    def _next_branch_point(self, edge_id: str) -> str:
        point = self._point_cache.get(edge_id)
        if point is not None:
            return point
        seen = {edge_id}
        cur = edge_id
        while True:
            j = self._junction(cur)
            if j == self.x_junction_id:
                point = PRE_X_POINT
                break
            back = str(self._from_junction(cur))
            onward = [o for o in self._outgoing_edges(j)
                      if not o.startswith(":") and self._junction(o) != back]
            if len(onward) != 1 or onward[0] in seen:
                point = j
                break
            cur = onward[0]
            seen.add(cur)
        self._point_cache[edge_id] = point
        return point

    def decision_point(self, logical_id: str, edge_id: str) -> str | None:
        if not edge_id:
            return None
        if edge_id.startswith(":"):
            order = self.traveled_order.get(logical_id)
            if not order:
                return None
            edge_id = order[-1]
        if edge_id in self.pre_x_edges:
            return PRE_X_POINT
        return self._next_branch_point(edge_id)

    def point_used(self, logical_id: str, edge_id: str) -> bool:
        point = self.decision_point(logical_id, edge_id)
        return point is not None and point in self.used_points.get(logical_id, {})

    def majority_allowed(self, logical_id: str) -> bool:
        return logical_id not in self.majority_done

    def mark_success(self, logical_id: str, edge_id: str, reason: str) -> str:
        point = self.decision_point(logical_id, edge_id)
        if point is None:
            raise AssertionError(f"per_junction: no decision point for {logical_id} on {edge_id!r}")
        used = self.used_points.setdefault(logical_id, {})
        if point in used:
            raise AssertionError(
                f"per_junction: second change at the same decision point: {logical_id} point={point}")
        if reason == "majority" and logical_id in self.majority_done:
            raise AssertionError(f"per_junction: second majority change: {logical_id}")
        used[point] = reason
        if reason == "majority":
            self.majority_done.add(logical_id)
        return point

    def summary(self) -> dict[str, Any]:
        return {
            "point_rule": "next_branch",
            "excluded_candidate_count": self.excluded_candidate_count,
            "skipped_used_point_count": self.skipped_used_point_count,
            "points_by_vehicle": {k: dict(v) for k, v in sorted(self.used_points.items())},
        }


# =========================
# v3(C):経路情報の有効期限 route_info_ttl_s
# =========================
def route_info_is_valid(source_time, current_time: float, ttl_s: float | None) -> bool:
    """表が有効 ⇔ current_time − source_time ≤ TTL(TTL なしなら常に有効)。"""
    if ttl_s is None:
        return True
    if source_time is None:
        return False
    return float(current_time) - float(source_time) <= float(ttl_s) + 1e-9


# =========================
# B3: 分岐前の代替経路の選択
# =========================
def select_pre_x_alternative(
    *,
    current_route: tuple[str, ...],
    current_edge_id: str,
    latest_route_info: dict,
    edge_id_by_shelter_id: dict[str, str],
) -> tuple[tuple[str, ...], float, str] | None:
    """
    現在の経路と分岐する経路のうち、共有された平均値を持つものから
    平均値が最小のものを返す。

    分岐する経路: 現在の edge までは現在の経路と同じ edge 列で、それ以降が異なる経路。
    戻り値: (経路, 平均値, 行先の避難所 ID)。候補がなければ None。
    """
    current_route = tuple(current_route)
    if current_edge_id not in current_route:
        return None
    prefix = current_route[: current_route.index(current_edge_id) + 1]

    shelter_by_edge = {edge: shelter for shelter, edge in edge_id_by_shelter_id.items()}
    candidates: list[tuple[float, tuple[str, ...], str]] = []
    for route, info in (latest_route_info or {}).items():
        route = tuple(route)
        if route == current_route or route[: len(prefix)] != prefix:
            continue
        if len(route) <= len(prefix):
            continue
        avg = (info or {}).get("avg_time")
        if avg is None:
            continue
        avg = float(avg)
        if not math.isfinite(avg):
            continue
        shelter_id = shelter_by_edge.get(route[-1])
        if shelter_id is None:
            continue
        candidates.append((avg, route, shelter_id))

    if not candidates:
        return None
    candidates.sort(key=lambda item: (item[0], item[1]))
    avg, route, shelter_id = candidates[0]
    return route, avg, shelter_id


# =========================
# B5 / M1: 生データの記録
# =========================
class RawRecorder:
    """1 回分の生データを集める。OPTIONS.any_output が False なら何もしない。"""

    def __init__(self) -> None:
        self.first_seen: dict[str, dict[str, Any]] = {}
        self.arrivals: list[dict[str, Any]] = []
        self.sections: dict[str, dict[str, list[float]]] = {}
        self._next_section_time: float | None = None

    # runner の車両ループから呼ぶ
    def note_vehicle(self, logical_id: str, sumo_id: str, current_time: float, traci) -> None:
        if not OPTIONS.save_raw or logical_id in self.first_seen:
            return
        try:
            depart = float(traci.vehicle.getDeparture(sumo_id))
        except Exception:
            depart = None
        try:
            route = list(traci.vehicle.getRoute(sumo_id))
        except Exception:
            route = []
        self.first_seen[logical_id] = {
            "sumo_id": sumo_id,
            "first_seen_time": float(current_time),
            "depart_time": depart,
            "initial_route": route,
        }

    # evacsim.sim.arrival.handle_arrival から呼ぶ
    def note_arrival(self, sumo_id: str, arrival_time: float, route, departure: float) -> None:
        if not OPTIONS.save_raw:
            return
        self.arrivals.append(
            {
                "sumo_id": sumo_id,
                "arrival_time": float(arrival_time),
                "route": list(route),
                "sumo_depart_time": float(departure),
            }
        )

    # run() の simulationStep の直後に呼ぶ
    def maybe_log_sections(self, current_time: float, traci) -> None:
        if not OPTIONS.log_sections:
            return
        if self._next_section_time is None:
            self._next_section_time = OPTIONS.section_interval
        if current_time + 1e-9 < self._next_section_time:
            return
        self._next_section_time = (
            math.floor(current_time / OPTIONS.section_interval + 1e-9) + 1
        ) * OPTIONS.section_interval
        counts: dict[str, list[float]] = {}
        for edge_id in traci.edge.getIDList():
            if edge_id.startswith(":"):
                continue
            n = traci.edge.getLastStepVehicleNumber(edge_id)
            if n:
                counts[edge_id] = [int(n), round(float(traci.edge.getLastStepMeanSpeed(edge_id)), 3)]
        self.sections[str(int(round(current_time)))] = counts

    def write(
        self,
        *,
        layout: str,
        seed: int | None,
        arrival_time_by_vehID: dict,
        route_change_events: list,
        logical_vehicle_id_by_sumo_vehicle_id: dict,
        counters: dict,
        num_vehicles: int,
        extra: dict | None = None,
    ) -> str | None:
        if not OPTIONS.any_output:
            return None

        def conv(x):
            if is_dataclass(x):
                return {k: conv(v) for k, v in asdict(x).items()}
            if isinstance(x, (list, tuple)):
                return [conv(v) for v in x]
            if isinstance(x, dict):
                return {str(k): conv(v) for k, v in x.items()}
            if hasattr(x, "value") and type(x).__module__ != "builtins":
                return x.value
            return x

        arrival_times = [float(t) for t in arrival_time_by_vehID.values()]
        events = conv(route_change_events)
        successful = [e for e in events if e.get("success")]
        e0_regen = [
            e for e in successful
            if e.get("change_type") == "uturn" and e.get("from_edge_id") == "E0"
        ]

        vehicles: dict[str, dict[str, Any]] = {}
        if OPTIONS.save_raw:
            for logical_id, info in self.first_seen.items():
                vehicles[logical_id] = dict(info)
            for arrival in self.arrivals:
                logical_id = logical_vehicle_id_by_sumo_vehicle_id.get(
                    arrival["sumo_id"], arrival["sumo_id"]
                )
                vehicles.setdefault(logical_id, {}).update(
                    {
                        "arrival_sumo_id": arrival["sumo_id"],
                        "arrival_time": arrival["arrival_time"],
                        "arrival_route": arrival["route"],
                        "arrival_sumo_depart_time": arrival["sumo_depart_time"],
                    }
                )

        payload: dict[str, Any] = {
            "schema": "evacsim-raw/1",
            "layout": layout,
            "seed": seed,
            "flags": OPTIONS.as_dict(),
            "num_vehicles": num_vehicles,
            "arrived_count": len(arrival_times),
            "completion_time": max(arrival_times) if arrival_times else None,
            "mean_arrival_time": (
                sum(arrival_times) / len(arrival_times) if arrival_times else None
            ),
            "counters": counters,
            "route_change_summary": {
                "success_total": len(successful),
                "success_by_reason": _count(successful, "reason"),
                "success_by_type": _count(successful, "change_type"),
                "success_by_from_edge": _count(successful, "from_edge_id"),
                "failed_total": len(events) - len(successful),
                "e0_regeneration_count": len(e0_regen),
            },
        }
        if OPTIONS.save_raw:
            payload["arrival_time_by_sumo_id"] = {
                str(k): float(v) for k, v in arrival_time_by_vehID.items()
            }
            payload["vehicles"] = vehicles
            payload["route_change_events"] = events
        if OPTIONS.log_sections:
            payload["section_interval"] = OPTIONS.section_interval
            payload["sections"] = self.sections
        if extra:
            payload.update(conv(extra))

        out = OPTIONS.raw_output
        out_dir = os.path.dirname(out)
        if out_dir:
            os.makedirs(out_dir, exist_ok=True)
        tmp = out + ".tmp"
        with open(tmp, "w") as f:
            json.dump(payload, f, ensure_ascii=False, sort_keys=True)
        os.replace(tmp, out)
        print(f"[RAW_OUTPUT] path={out}")
        return out


def _count(events: list[dict], key: str) -> dict[str, int]:
    out: dict[str, int] = {}
    for e in events:
        k = str(e.get(key))
        out[k] = out.get(k, 0) + 1
    return dict(sorted(out.items()))


RAW = RawRecorder()
