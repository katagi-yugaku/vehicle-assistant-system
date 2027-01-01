# コードの出所と変更点（scenarios/zsn2027/code）

## copy元

| copy先 | copy元 | commit |
|---|---|---|
| `code/zsn2027sim/{agents,core,io,maps,metrics,sim,utils}/*.py`（26 file） | `evacsim/` の同名file | `66bdda9`（作業treeでも差分なしを確認） |
| `code/zsn2027sim/runner.py` | `scenarios/dicomo2026/map_one/simulation/runner_simulator.py` | `66bdda9`（論文時点 `1c82e6f` から変更なし） |
| `data/ishinomaki_two_shelter.{net,rou,add}.xml`、`.sumocfg`、`custome_color.xml` | `scenarios/dicomo2026/map_one/data/` | `66bdda9`（論文時点から変更なし） |
| `data/start_end_edgeIDs_ishinomaki_two_shelter.json` | 同上 | **`b527323`**（A15: HEAD は `233d524` で `{"E0":["E16"]}` に上書きされている） |
| `tools/find_route.py` | `scenarios/dicomo2026/map_one/simulation/find_route.py` | `66bdda9`（Phase 1 では未使用・未修正。Phase 4 で絶対 path を直す） |

copyしなかったもの:
- `evacsim/utilities.py`（3,293 行）: runner の依存経路では `motivation.py` が `get_person_position_cached` を読むためだけに使っていた。
  同じ関数が `sim/traci_cache.py` にあるので、そちらを import するように変えた。
- `data/all_edgeIDs.json`: runner は読み込んだ結果を捨てていた（DICOMO2026 runner L829）。HEAD の中身はこの地図の edge を含まない。読み込みもやめた。

各 copy file の 1 行目に copy 元と commit を書いた。import は `evacsim.` → `zsn2027sim.` に置き換えた
（元の `evacsim` を読み込まないことは `tests/test_zsn_independence.py` で確認する）。

## Phase 1 で copy file に加えた変更

| file | 変更 | 不備ID |
|---|---|---|
| 全 copy file | 文頭の `print(` を `dprint(`（`--debug` のときだけ出力）に置換 | B24 |
| `core/motivation.py` | `get_person_position_cached` の import 先を `sim.traci_cache` に。`B(t)` の係数（k1, k2, t1, t2, Bmin, Bmax）を config から設定。表の長さ（900 s）を引数に。視認半径 50 の直書き 3 か所を config の `driver.visibility_distance` に（値は同じ 50） | B23 |
| `sim/initialization.py` | `init_vehicleInfo_list_base`・`init_agent_list` を書き換え: 通信可否・型・属性値を名前付き乱数 stream から引く。未使用の属性（`wrong_way_driving_min_motivation_value`、`shelter_occupancy_rate_threshold`）は引かない。U・D の抽選式は A1 の不備のまま | B1, B23 |
| `utils/random_utils.py` | `choose_edge_with_rng`（demand stream で行き先を選ぶ）を追加 | B1 |
| `sim/vehicle_generation.py` | 初期車両・U ターン車両の `traci.vehicle.add` に `typeID` を指定。U ターン車両の挿入位置のずらし（10 m）を config に | B2, B23 |
| `sim/abandonment.py` | 歩行者の vType を config の `pedestrian_type.id` に | B2（表2の徒歩速度） |
| `sim/congestion.py` | 渋滞判定の値と局所密度の正規化（10 台）を config から設定。広い `except Exception` を TraCI 例外に限定して件数を記録 | B23, B24, N5 |
| `sim/traffic_state.py` | 密度係数の値（k=12、変曲点 0.35、下限 0.4）を config から設定 | B23 |
| `sim/routing.py` | `find_alternative_shelter_choice` の自由流速度 11.0 を config から設定 | B23 |
| `maps/edge_utils.py`、`agents/VehicleInfo.py` | 広い `except Exception` を、実際に起きる例外（AttributeError / IndexError など）に限定 | B24 |

新規 file: `zsn2027sim/{config,seeds,diagnostics,provenance}.py`、`run_zsn2027.py`。

## runner.py の変更（DICOMO2026 runner から）

- 引数: `--config`、`--seed`（必須）、`--set KEY=VALUE`、`--output-dir`、`--overwrite`、`--sumo-home`、`--gui`、`--debug`。
  DICOMO2026 の位置引数（`early_rate`、`v2v_capable_vehicle_rate`）は `condition.active_rate`、`condition.v2v_capable_rate` に移した。
- 乱数: module 先頭の `random.seed(PID + 時刻)` を削除。SUMO に `--seed` を渡す。
- 直書きの値をすべて config から読む（収容台数・到着 edge、ρ・δ、B(t)、通信距離・間隔、津波 edge・時刻、U ターン・逆走・乗り捨ての edge 一覧、坂道制御の値、lane change mode、終了時刻、teleport）。
- 生成間隔を一定（`demand.vehicle_interval`）に。生成台数が `demand.num_vehicles` と違えば開始前にエラー。
- `setMaxSpeed(7.0)` を削除。走行中の車両の vType・最大速度・車長を記録（`summary.json` の `observed_vehicle_types`）。
- `traceFile="traci_log.txt"`（作業 directory に書いていた）と開始時の lane 数の print を削除。
- 例外: `except Exception` を `traci.exceptions.TraCIException` に限定し、件数を `summary.json` の `exception_counts` に出す。
  DICOMO2026 実装で `to_edge_list[0]` の IndexError を except で拾っていた箇所は、同じ動作（その車両の処理を打ち切る）を明示的に書いた。
- 出力: `run_config.json`、`summary.json`（未到着数を含む）、`arrivals.csv`、`agents.csv`、`tripinfo.xml`、`zsn2027_vtypes.add.xml`。
- 実行の最後に、repository 内で `scenarios/zsn2027/code` 以外から読み込まれた module があればエラーにする。

**これ以外の車両制御の処理（`control_vehicles` の中身）は変えていない。** A1〜A14・A16・A17・B6〜B21・C1・C2・N1〜N6 の不備は、
後の Phase で直すため意図的に残してある（runner の該当箇所に「Phase N」と注記した）。

## Phase 3（2026-12-27）: jip_rev からの移植

移植元: `~/vehicle-assistant-system-rev/scenarios/jip_rev/code/`（branch `jip/revision-26S015f`、commit `35f9c7e`。HEAD `81f1204` とも code は同一）。

| ZSN2027 の file | 移植元 | 備考 |
|---|---|---|
| `agents/VehicleInfo.py` | `evacsim/agents/VehicleInfo_round.py` | 情報レコード（source_time、TTL、deepcopy） |
| `sim/communication.py` | `evacsim/sim/communication_round.py` | 通信ラウンド（V2V only / DTN、snapshot、連結成分） |
| `sim/routing.py` | `evacsim/sim/routing.py` | `evaluate_route_maneuver_decision` ほか、T_cur（自車の平均速度） |
| `sim/arrival.py`、`agents/Shelter.py`、`metrics/evacuation_time.py` | 同名 | 旅行時間の offset、時間窓の平均 |
| `sim/route_change.py`（新規） | `scenarios/JIP/1-1-2/simulation/runner_simulator.py` の `RouteChangeEvent`、`_mark_successful_route_change`、`_mark_failed_route_change`、`_execute_set_route_edges`、`_execute_generated_vehicle_route_change` ほか | runner の global を class にまとめた |
| `runner.py` の `process_communication_round`、`_build_candidate_neighbors` | 同 runner | |

上の 6 file は「jip_rev の source ＋ 1 行目の header ＋ import 名の置換 ＋ `tools/port_jip_rev.py` の PATCHES ＋ print→dprint」と
完全に一致することを `tests/test_zsn_port_identity.py` で確認する。PATCHES の内容:

| file | 変更 | 区分 |
|---|---|---|
| `routing.py` | `ORIGIN_EDGE_ID="E0"` → `ORIGIN_EDGE_IDS`（config: `-E1`, `E1`）、`V2V_PREFIX_INITIAL_COMMON_PREFIX`・`V2V_ROUTE_FAMILY_MARKERS`・`SHELTER_BY_ENTRANCE_EDGE` を config から設定（family が空なら全経路を 1 つの family） | (a) 地図固有の値 |
| `routing.py` | `ALLOW_SAME_DESTINATION_CANDIDATES`（D17: 同じ避難地への別経路を候補に入れる）、`ALLOW_SAME_DESTINATION_UTURN`（同じ避難地への U ターンは既定で入れない） | (c) ZSN2027 で変更 |
| `routing.py` | `_get_edge_length` と `_collect_route_options` の route の edge 列を memo（結果は同じ。1 run 834 s → 215 s） | 性能のみ |
| `VehicleInfo.py` | `TSUNAMI_PREFER_NEWER`（D11・A12: 新しい視認時刻を優先）、`ROUTE_TABLE_PER_SHELTER`（D16: 表を避難地ごとのレコードに）、それに伴う旧 API の表の作り方 | (c) |
| `Shelter.py`、`arrival.py` | 徒歩の到着者を別に数える（A9）、到着の記録先を実際の到着 edge の避難地に（N4） | (c) |

jip_rev の flag は既定値が「修正前の動作」なので、runner の `_configure_modules` で config `[route_evaluation]` の値を明示的に設定する
（E7h_v3f と同じ: `fix_alternative_from_table`、`travel_time_offset=0`、`free_flow_speed=9.0`、`avg_window_s=300`、`route_info_ttl_s=300`、
`tcur_speed_mode="own_recent"`、`tcur_speed_since_signal`、`tcur_min_speed=0.12`、`fix_forward_target_update`、`require_table_for_candidates`）。
JIP の地図に固有の flag（`tcur_speed_since_x`、`fix_origin_edge` の分岐前判断、`tls_layout`、`initial_alt_share`、`depart_interval_s`、
`route_change_policy="per_junction"`）と、JIP の同調モデル（`P_follow`、`majority_require_positive_gain`）は使わない。

呼ばない関数: `is_route_time_difference_exceeding_threshold`、`find_alternative_route_calculated_time`（A2・A3 の不備のまま残っている）。

### Phase 3 で copy file（evacsim 由来）に加えた変更

| file | 変更 | 不備ID |
|---|---|---|
| `sim/vehicle_generation.py` | U ターン車両の生成で、Agent の引き継ぎを `transfer_agent_state`、VehicleInfo の引き継ぎを `transfer_vehicle_info_state`（通信可否と情報レコードを含む）にまとめた。戻り値を `(台数, 新しい車両 ID)` に | A4, A5 |

### runner の Phase 3 の変更

- 通信: 車両ごとの `v2v_communication` などをやめ、jip_rev の `process_communication_round` を 10 s ごとに 1 回実行（B13, B14, B15, B16, D6）。
  通信方式 `none` では通信機器を割り当てない。津波の視認は視認した step で記録し、V2V only では次の通信ラウンドで送る。
- 混雑情報の取得（A2）: 表を持つ通信可の車両について T_step ごとに `evaluate_route_maneuver_decision(apply_normalcy_threshold=False)` を呼び、
  最良の代替経路の短縮時間が `jam_gain_threshold_s`（D4: 0 s）を超えたら取得。表がなければ取得しない。副作用なし。
- 経路変更（A3）: S_rc > θ_rc のとき、同じ評価の最良候補を実行（前方の経路変更は setRoute と目的地・parking stop の更新、U ターンは車両の作り直し）。
  成功したときだけ数える（B19）。U ターンの候補は DICOMO2026 と同じ 6 本の道路でだけ作る（`uturn_allowed_edges`）。
- 満杯の避難地での U ターン（A16）は同じ実行関数で行い、理由 `shelter_full` として決意による変更と別に数える（D9 の数え方）。
- 向かい合い（B6・B7）: 逆走車線の車両の前方 50 m 以内から対向車線を向かってくる車両がいれば、両車両を 15 s の間 2.0 m/s 以下に。
- 到着: 記録先は実際の到着 edge の避難地（N4）。徒歩は車両の収容台数を消費しない（A9）。経路平均は毎 step 時間窓で計算し直す（A11）。
- 出力に `route_changes.csv`、summary に経路変更の内訳・情報の取得数・通信の統計・U ターン車両の挿入待ち（B21）を追加。

## 実行環境（2026-12-27）: libsumo

- `code/run_zsn2027.py` は、headless のとき libsumo を `traci` という module 名で登録してから package を読み込む
  （package の `import traci` はすべて libsumo になる）。`--gui` のときは socket TraCI ＋ sumo-gui。`--backend traci` で headless でも TraCI。
- runner は読み込まれた module と `--backend` が一致するかを確かめ、`run_config.json` の `sumo_backend` に記録する。
- 使っている TraCI 関数 54 個はすべて libsumo にある（例外の型 `exceptions.TraCIException` も同じ）。

## Phase 2（2026-12-27）: 行動モデル

| file | 変更 | 不備ID |
|---|---|---|
| `core/behavior_model.py`（新規） | 式1・4・6、観測した人数の数え方、行動の選択（θ の小さい順、実行不能なら次）、切断正規分布。TraCI に依存しない | A6, A7, A8, A17, D2, D3 |
| `sim/observation.py`（新規） | 同じ道路・反対方向の道路の車両と歩行者（乗り捨てた運転者）の位置を集める | A7 |
| `sim/initialization.py` | 属性は N(mean, sd²)。U・D・w は 0 で切断（逆関数法、共通乱数） | A1, D2 |
| `sim/abandonment.py` | 歩行者の生成に失敗したら、途中まで作った歩行者を取り除く | B17 |
| `runner.py` | 3 つの S を計算してから行動を選ぶ。逆走は実際に車線を移ったことを確かめてから数える。乗り捨ては歩行者の生成に成功したときだけ数え、車両は 60 s 車線を塞いでから取り除く。乗り捨ての記録（`abandonment.csv`）。自分で見た津波は通信の有無によらず取得。満杯の強制 U ターンは収容率 1.0 から。逆走中の車両の lane change mode を毎 step 上書きしない。衝突の件数を記録 | A8, B17, B18, B20, D14, D15, Q2, N3 |

`core/motivation.py` の `calculate_motivation_for_evacuation_action` 系（A6・A17 の不備を含む）は残っているが、runner からは呼ばない
（`tests/test_zsn_behavior.py` で確認）。B(t) と w·φ の表を作る関数（論文の式と一致を確認済み）はそのまま使う。

## 強制 U ターンの位置・U ターン車両の置き方（2026-12-27）

- `runner.py`: `within_shelter_check_distance`（避難地まで `behavior.full_shelter_check_distance` = 100 m 以内か）を強制 U ターンの条件に追加。
  U ターン車両の置き方と、元の地点から挿入地点までの距離を summary の `uturn_insertion` に記録。
- `sim/vehicle_generation.py`: `mirrored_position`・`uturn_depart_position` を追加し、U ターン車両の `departPos` を真向かいにした
  （jip_rev・DICOMO2026 の「元の lane の長さ − 位置 − 10 m」を置き換え。config の `uturn_depart_offset` は削除）。

## Phase 4（2026-12-27）

- `runner.py`: 運転者ごとの記録（`vehicles.csv`）、渋滞継続時間の集計（A14）、連続停止の監視（`monitor_stopped_vehicles`）、
  衝突の件数、情報伝達の指標（`record_information_metrics`）。SUMO に `--collision.action` を渡す。teleport は config で無効（-1）。
- 新規 tools: `aggregate.py`（集計）、`verify_runs.py`（検証）、`run_batch.py`（並列実行、Docker 対応）。

## v5（2027-01-02）で足した file

`sim/jam_state.py`・`sim/nearest_shelter.py`・`sim/road_scan.py`・`sim/sections.py` は ZSN2027 で新しく書いた（copy 元なし）。
jip_rev から移植した 6 file（`sim/routing.py`・`agents/VehicleInfo.py` など）は変えていない。区間の渋滞は、JIP の `tools/congestion_periods.py` が手元になかったため、SPEC v5 6.2 節の文章の定義から書いた。
