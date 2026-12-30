"""Port the jip_rev modules into scenarios/zsn2027/code/zsn2027sim (Phase 3) and verify the port.

The ported files must equal: jip_rev source (commit 35f9c7e) + header line + import rename
(evacsim → zsn2027sim, VehicleInfo_round → VehicleInfo) + the PATCHES below + print→dprint (B24).
tests/test_zsn_port_identity.py rebuilds every ported file with expected_text() and compares.

    python scenarios/zsn2027/tools/port_jip_rev.py --check   # compare (exit 1 on difference)
"""

from __future__ import annotations

import re
import sys
from pathlib import Path

JIP_CODE = Path.home() / "vehicle-assistant-system-rev" / "scenarios" / "jip_rev" / "code" / "evacsim"
ZSN_PACKAGE = Path(__file__).resolve().parent.parent / "code" / "zsn2027sim"
JIP_COMMIT = "35f9c7e"

# ported file in zsn2027sim  ->  source file in jip_rev evacsim
PORTED_FILES = {
    "agents/VehicleInfo.py": "agents/VehicleInfo_round.py",
    "sim/communication.py": "sim/communication_round.py",
    "sim/routing.py": "sim/routing.py",
    "sim/arrival.py": "sim/arrival.py",
    "agents/Shelter.py": "agents/Shelter.py",
    "metrics/evacuation_time.py": "metrics/evacuation_time.py",
}

PATCHES = [
    # ======================= routing.py =======================
    ("sim/routing.py",
     '''ORIGIN_EDGE_ID: str = "E0"

V2V_PREFIX_INITIAL_COMMON_PREFIX = ("E0", "E1", "E20")

V2V_ROUTE_FAMILY_MARKERS = {
    # E0_E16_0 / E0_E13_1 系（short-side corridor）
    "short_side": {
        "E43", "E25", "E26", "E7", "E42", "E41",
    },

    # E0_E13_0 / E0_E16_1 系（detour-side corridor）
    "detour_side": {
        "E22", "E21", "E23", "E29", "E8", "E30",
        "E31", "E9", "E17", "E32", "E18",
    },
}
''',
     '''# ZSN2027 (Phase 3): 地図固有の値は runner が config [route_evaluation] から設定する。
# jip_rev の値（JIP の地図）: ORIGIN_EDGE_ID = "E0"、V2V_PREFIX_INITIAL_COMMON_PREFIX = ("E0", "E1", "E20")、
# V2V_ROUTE_FAMILY_MARKERS = {"short_side": {...}, "detour_side": {...}}。
ORIGIN_EDGE_IDS: frozenset = frozenset()          # 表の経路として使う経路の出発 edge（jip_rev は "E0" の 1 つ）
V2V_PREFIX_INITIAL_COMMON_PREFIX: tuple = ()
V2V_ROUTE_FAMILY_MARKERS: dict = {}               # 空なら全経路を 1 つの family とみなす（ZSN2027）
# ZSN2027 (D17): True なら、今と同じ目的地（避難地）への別経路も候補にする。jip_rev は False 相当
# （候補の行き先は必ず別の入口）。
ALLOW_SAME_DESTINATION_CANDIDATES: bool = False
'''),
    ("sim/routing.py",
     '''        if not key or key[0] != ORIGIN_EDGE_ID or key[-1] != candidate_edge_id:''',
     '''        if not key or key[0] not in ORIGIN_EDGE_IDS or key[-1] != candidate_edge_id:  # ZSN2027: 出発地が 2 つ'''),
    ("sim/routing.py",
     '''    route_edges = set(route_tuple)
    match_counts = {''',
     '''    if not V2V_ROUTE_FAMILY_MARKERS:
        return "single"  # ZSN2027: family を使わない地図
    route_edges = set(route_tuple)
    match_counts = {'''),
    ("sim/routing.py",
     '''    if alternative_route[-1] == current_route.destination_edge_id:
        return None
    if not current_route.route_tuple:''',
     '''    if alternative_route[-1] == current_route.destination_edge_id and not ALLOW_SAME_DESTINATION_CANDIDATES:
        return None
    if not current_route.route_tuple:'''),
    ("sim/routing.py",
     '''    for candidate_shelter_id, candidate_edge_id in candidate_map.items():
        if candidate_shelter_id == current_route.target_shelter_id:
            continue
        if candidate_edge_id == current_route.destination_edge_id:
            continue
        if not candidate_edge_id:
            continue''',
     '''    for candidate_shelter_id, candidate_edge_id in candidate_map.items():
        if not ALLOW_SAME_DESTINATION_CANDIDATES:  # ZSN2027 (D17)
            if candidate_shelter_id == current_route.target_shelter_id:
                continue
            if candidate_edge_id == current_route.destination_edge_id:
                continue
        if not candidate_edge_id:
            continue'''),
    ("sim/routing.py",
     '''def _get_edge_length(edge_id: str) -> float:
    if not edge_id or _is_internal_junction_edge(edge_id):
        return float("inf")
    try:
        lane_count = int(traci.edge.getLaneNumber(edge_id))
        if lane_count <= 0:
            return float("inf")
        return float(traci.lane.getLength(f"{edge_id}_0"))
    except Exception:
        return float("inf")''',
     '''_EDGE_LENGTH_CACHE: dict = {}  # ZSN2027: 性能のためだけの memo（道路の長さは実行中に変わらない）


def _get_edge_length(edge_id: str) -> float:
    if edge_id in _EDGE_LENGTH_CACHE:
        return _EDGE_LENGTH_CACHE[edge_id]
    _EDGE_LENGTH_CACHE[edge_id] = value = _get_edge_length_uncached(edge_id)
    return value


def _get_edge_length_uncached(edge_id: str) -> float:
    if not edge_id or _is_internal_junction_edge(edge_id):
        return float("inf")
    try:
        lane_count = int(traci.edge.getLaneNumber(edge_id))
        if lane_count <= 0:
            return float("inf")
        return float(traci.lane.getLength(f"{edge_id}_0"))
    except Exception:
        return float("inf")'''),
    ("sim/routing.py",
     '''SHELTER_BY_ENTRANCE_EDGE: dict[str, str] = {"E16": "ShelterA_1", "E13": "ShelterA_2"}''',
     '''SHELTER_BY_ENTRANCE_EDGE: dict[str, str] = {}  # ZSN2027: config の shelters から設定（jip_rev: E16/E13）'''),

    # ======================= VehicleInfo.py =======================
    ("agents/VehicleInfo.py",
     '''\nTTL_STATS: dict = {"dtn_not_sent": 0, "dtn_sent": 0, "dtn_sent_max_age": None}''',
     '''\nTTL_STATS: dict = {"dtn_not_sent": 0, "dtn_sent": 0, "dtn_sent_max_age": None}
# ZSN2027 (D11・A12): True なら津波前兆情報は新しい視認時刻を優先する（jip_rev は早い時刻を優先 = False）。
TSUNAMI_PREFER_NEWER: bool = False
# ZSN2027 (D16): True なら経路平均の表を避難地ごとのレコード（key = 避難地 ID）として持つ。
# jip_rev は全避難地で 1 件（key = "route_average_time"）。
ROUTE_TABLE_PER_SHELTER: bool = False'''),
    ("agents/VehicleInfo.py",
     '''        if candidate.source_time != current.source_time:
            # 津波前兆情報は、より早い検知時刻を優先する。
            return candidate.source_time < current.source_time''',
     '''        if candidate.source_time != current.source_time:
            # jip_rev: 津波前兆情報は、より早い検知時刻を優先する。
            # ZSN2027 (D11): TSUNAMI_PREFER_NEWER のときは新しい視認時刻を優先する（DICOMO2026 論文）。
            if TSUNAMI_PREFER_NEWER:
                return candidate.source_time > current.source_time
            return candidate.source_time < current.source_time'''),
    ("agents/VehicleInfo.py",
     '''        route_record = InformationRecord(
            kind="route_average_time",
            information_key="route_average_time",''',
     '''        route_record = InformationRecord(
            kind="route_average_time",
            information_key=shelter_id if ROUTE_TABLE_PER_SHELTER else "route_average_time",  # ZSN2027 (D16)'''),
    ("agents/VehicleInfo.py",
     '''            # 既存コードが情報鮮度の比較に使うキーは、転送時刻ではなく元情報の時刻を保持する。
            self._avg_evac_time_by_route_by_recive_time = {
                float(detached.source_time): deepcopy(route_info)
            }''',
     '''            # 既存コードが情報鮮度の比較に使うキーは、転送時刻ではなく元情報の時刻を保持する。
            # ZSN2027 (D16): 避難地ごとのレコードをすべて {元情報の時刻: 表} に並べる
            # （同じ時刻の表は 1 つにまとめる。避難地ごとに経路は重ならない）。レコードが 1 件なら jip_rev と同じ。
            self._avg_evac_time_by_route_by_recive_time = self._legacy_route_tables()'''),
    ("agents/VehicleInfo.py",
     '''    def _synthesize_missing_records_from_legacy(self) -> None:
        """旧APIだけで設定された情報をDTNモード向けレコードに変換する。"""''',
     '''    def _legacy_route_tables(self) -> dict:
        """ZSN2027 (D16): 経路平均のレコードを {source_time: 表} にする（同じ時刻はまとめる）。"""
        tables: dict = {}
        records = sorted(
            self._information_records["route_average_time"].values(),
            key=lambda r: (float(r.source_time), str(r.information_key)),
        )
        for record in records:
            tables.setdefault(float(record.source_time), {}).update(deepcopy(record.payload))
        return tables

    def _synthesize_missing_records_from_legacy(self) -> None:
        """旧APIだけで設定された情報をDTNモード向けレコードに変換する。"""'''),
    ("agents/VehicleInfo.py",
     '''        if self._avg_evac_time_by_route_by_recive_time:
            latest_time, route_info = max(''',
     '''        # ZSN2027 (D16): 避難地ごとの表のときは、旧 API の表から 1 件にまとめたレコードを作らない
        # （ZSN2027 は表を記録 API だけで書き、U ターン時はレコードごと引き継ぐ）。
        if self._avg_evac_time_by_route_by_recive_time and not ROUTE_TABLE_PER_SHELTER:
            latest_time, route_info = max('''),

    # ======================= Shelter.py (A9) =======================
    ("agents/Shelter.py",
     '''        self.total_arrival_vehIDs = 0 # 避難所に到着した車両の総数''',
     '''        self.total_arrival_vehIDs = 0 # 避難所に到着した車両の総数
        # ZSN2027 (A9): 徒歩の到着者は別に数え、収容率（車両の収容台数）には含めない。
        self.arrival_pedestrian_list = []'''),
    ("agents/Shelter.py",
     '''    # 避難地の混雑度を更新する''',
     '''    # ZSN2027 (A9): 徒歩の到着者
    def add_arrival_pedestrian(self, pedestrianID: str):
        self.arrival_pedestrian_list.append(pedestrianID)

    def get_arrival_pedestrian_list(self):
        return self.arrival_pedestrian_list

    # 避難地の混雑度を更新する（車両の到着数だけで決まる）'''),

    # ======================= arrival.py (A9, A10, N4) =======================
    ("sim/arrival.py",
     '''    # 近傍エッジから避難地オブジェクトを取得して避難時間を更新
    shelter: Shelter = find_shelter_by_edgeID_connect_target_shelter(
        agent_by_current_vehID.get_near_edgeID_by_target_shelter(),
        shelter_list,
    )

    departure_time''',
     '''    # ZSN2027 (N4): 経路平均の記録先は、実際に到着した避難地（runner が到着 edge から決めて渡す）。
    # jip_rev / DICOMO2026 は Agent の目的地の edge から探していた。
    shelter: Shelter = shelter_for_current_vehID

    departure_time'''),
    ("sim/arrival.py",
     '''    # 避難地オブジェクトに登録
    shelter_for_current_vehID.add_arrival_vehID(pedestrianID)''',
     '''    # 避難地オブジェクトに登録（ZSN2027 (A9): 徒歩の到着者は車両の収容台数を消費しない）
    shelter_for_current_vehID.add_arrival_pedestrian(pedestrianID)'''),
    ('sim/routing.py',
     'ALLOW_SAME_DESTINATION_CANDIDATES: bool = False\n',
     'ALLOW_SAME_DESTINATION_CANDIDATES: bool = False\n# ZSN2027 (D17 の補足): 同じ目的地への U ターンを候補にするか。False なら U ターンの行き先は別の避難地だけ\n# （jip_rev・DICOMO2026 と同じ）。dicomo2026 の地図では、同じ避難地への U ターンは出発地まで戻って\n# 同じ道を走り直す経路になる。\nALLOW_SAME_DESTINATION_UTURN: bool = False\n'),
    ('sim/routing.py',
     '        u_turn = _evaluate_u_turn_candidate(\n            current_edge_id=current_edge_id,\n            candidate_shelter_id=candidate_shelter_id,\n            candidate_edge_id=candidate_edge_id,\n            dprint=dprint,\n            route_options=route_options,\n        )\n        if u_turn is not None:\n            results.append(u_turn)',
     '        same_destination = (\n            candidate_shelter_id == current_route.target_shelter_id\n            or candidate_edge_id == current_route.destination_edge_id\n        )\n        if same_destination and not ALLOW_SAME_DESTINATION_UTURN:  # ZSN2027 (D17 の補足)\n            continue\n        u_turn = _evaluate_u_turn_candidate(\n            current_edge_id=current_edge_id,\n            candidate_shelter_id=candidate_shelter_id,\n            candidate_edge_id=candidate_edge_id,\n            dprint=dprint,\n            route_options=route_options,\n        )\n        if u_turn is not None:\n            results.append(u_turn)'),
    ('sim/routing.py',
     '    for route_id in route_ids:\n        try:\n            route_tuple = tuple(traci.route.getEdges(route_id))\n        except Exception as exc:\n            dprint(f"failed to read routeID={route_id}: {exc}")\n            continue',
     '    for route_id in route_ids:\n        if route_id in _ROUTE_EDGES_CACHE:  # ZSN2027: 性能のためだけの memo（SUMO の route は追加後に変わらない）\n            route_tuple = _ROUTE_EDGES_CACHE[route_id]\n        else:\n            try:\n                route_tuple = tuple(traci.route.getEdges(route_id))\n            except Exception as exc:\n                dprint(f"failed to read routeID={route_id}: {exc}")\n                continue\n            _ROUTE_EDGES_CACHE[route_id] = route_tuple'),
    ('sim/routing.py',
     'def _collect_route_options(',
     '_ROUTE_EDGES_CACHE: dict = {}  # ZSN2027: route ID → edge 列（性能のためだけの memo）\n\n\ndef _collect_route_options('),
]



def _header(src_rel: str) -> str:
    return (f"# Ported from jip_rev scenarios/jip_rev/code/evacsim/{src_rel} at commit {JIP_COMMIT} "
            "(branch jip/revision-26S015f) for scenarios/zsn2027 (Phase 3). Changes: scenarios/zsn2027/CODE_ORIGIN.md")


def _rename_imports(text: str) -> str:
    text = re.sub(r"(from|import) evacsim\.agents\.VehicleInfo_round", r"\1 zsn2027sim.agents.VehicleInfo", text)
    return re.sub(r"(from|import) evacsim([. ])", r"\1 zsn2027sim\2", text)


def _gate_prints(text: str) -> str:
    pattern = re.compile(r"^(\s*)print\(", re.MULTILINE)
    if not pattern.search(text):
        return text
    text = pattern.sub(r"\1dprint(", text)
    lines = text.split("\n")
    insert_at = 1
    for i, line in enumerate(lines):
        if line.startswith("from __future__ import"):
            insert_at = i + 1
    lines.insert(insert_at, "from zsn2027sim.diagnostics import dprint  # B24: --debug のときだけ出力")
    return "\n".join(lines)


def expected_text(dst_rel: str, jip_root: Path = JIP_CODE) -> str:
    src_rel = PORTED_FILES[dst_rel]
    source = (jip_root / src_rel).read_text(encoding="utf-8")
    text = _header(src_rel) + "\n" + _rename_imports(source)
    for patch in PATCHES:
        rel, old, new = patch if len(patch) == 3 else (patch[0], patch[2], patch[3])
        if rel != dst_rel:
            continue
        if text.count(old) != 1:
            raise AssertionError(f"{dst_rel}: patch anchor found {text.count(old)} times: {old[:80]!r}")
        text = text.replace(old, new)
    return _gate_prints(text)


def check() -> list[str]:
    problems = []
    for dst_rel in PORTED_FILES:
        actual = (ZSN_PACKAGE / dst_rel).read_text(encoding="utf-8")
        if actual != expected_text(dst_rel):
            problems.append(dst_rel)
    return problems


if __name__ == "__main__":
    if "--check" in sys.argv:
        bad = check()
        print("OK" if not bad else f"differs: {bad}")
        sys.exit(1 if bad else 0)
    print(__doc__)
