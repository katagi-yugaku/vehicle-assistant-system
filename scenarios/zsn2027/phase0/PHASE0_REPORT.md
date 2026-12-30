# ZSN2027 Phase 0 報告（2026-12-26）

コードは変更していない。このdirectoryには記録だけを置いた。

- `git_status_short_before.txt`: 作業前の `git status --short`（126行）
- `dicomo2026_diff_stat_before.txt`: 作業前の `git diff --stat -- scenarios/dicomo2026`（空 = 未commit変更なし。凍結testの基準）
- `head_commit.txt`: 作業前のHEAD（`66bdda9`）

参照したもの:
- 元repository: `scenarios/dicomo2026/map_one/simulation/runner_simulator.py`（全体）、`evacsim/core/motivation.py`、
  `evacsim/sim/{initialization,communication,arrival,vehicle_generation,abandonment,traffic_state,congestion,neighbors,routing}.py`、
  `evacsim/agents/{VehicleInfo,Shelter,Agent}.py`、`evacsim/maps/{edge_utils,map_loader}.py`、`configs/config_scenario_{1..5}.toml`、地図（net/rou/add）
- 論文時点: commit `1c82e6f` の同じfile（`git show`）
- jip_rev: `~/vehicle-assistant-system-rev`（branch `jip/revision-26S015f`、HEAD `81f1204`）。
  **`scenarios/jip_rev/code` は `35f9c7e` とHEADで差分なし**（未commitは `.w_test` のみ）。
  `revision/IMPL_TCUR_OWN_SPEED.md`、`paper_vs_impl_values.md`、`revision_options.py` 冒頭、`experiments/E7h_v3f.toml`・`E7r_v3h.toml`、
  `communication_round.py`、`VehicleInfo_round.py`、`routing.py`（定数・`evaluate_route_maneuver_decision`）、1-1-2 runnerの関数一覧

注意: 論文時点（`1c82e6f`）からHEADまでに、runner・`initialization.py`・`arrival.py`・`abandonment.py`・`traffic_state.py`・`congestion.py` は**変更なし**、
`motivation.py`・`Agent.py` はimport整形と未使用flagの追加だけ。`communication.py`・`VehicleInfo.py`・`routing.py`・`neighbors.py`・`vehicle_generation.py` は
大きく追加されているが、該当関数（津波比較、通信可否の既定値、混雑判定の比較式）は `git show 1c82e6f:...` で同じであることを確認した。

---

## 1. 不備一覧の再確認

「確認」= コードを読んで記述どおりと確認。行番号は2026-12-26の作業treeで、ずれはなかった（例外は備考）。

### A区分

| ID | 結果 | 備考（追加で分かったこと） |
|---|---|---|
| A1 | 確認 | `initialization.py` L267–274, L313–320。`random_true`（属性・通信）はPython `random`、正規分布は `np.random` で乱数系列も混在 |
| A2 | 確認 | 現在: L1477–1487が3要素tupleを返し常にTrue。runner L457–466は**毎step・渋滞前から**呼ばれるため、通信可の車両は生成直後のstepで混雑情報「取得」になり、A17により `T_jam` が渋滞遭遇時刻へ書き換わる。論文時点: `1c82e6f` の `routing.py` L976–988 が `congestion_flg` を返し、判定はL1194–1196の `time_gain > route_change_threshold` |
| A3 | 確認 | `routing.py` L255–304。全routeIDを「現在経路」とみなし、閾値を超えた**その（遅い方の）routeID**を返す。runnerは `setRouteID` を使い、目的地・parking stopを更新しない |
| A4 | 確認 | さらに、生成関数の中で旧Agentを `agent_list` と `agent_by_vehID_dict` から削除している。runnerがその後に旧Agentへ書く状態は**どこからも参照されず失われる** |
| A5 | 確認 | `VehicleInfo.py` L745。`generate_new_veh_based_on_route_time` は通信可否をcopyしない |
| A6 | 確認 | `motivation.py` L447–455、L324–325 |
| A7 | 確認 | None判定の順序 L516–519, L542–547。視認半径50の直書きはL496, L528, L554。netを確認: 車道laneは「lane 1 = 通常」「lane 2 = 逆走用」の構成で、`E122`・`E123`・`E124`、`-E1`、`-E110`〜`-E125` などはlane 2がない。`ww` の計算（L558）はtryの外 |
| A8 | 確認 | 例外時の `continue` はL555, L591, L640 |
| A9 | 確認 | `arrival.py` L100 |
| A10 | 確認 | `arrival.py` L60 |
| A11 | 確認 | runner L670 のみ |
| A12 | 確認 | `communication.py` L1017–1029。論文時点も同じ（`1c82e6f` L368–373）。さらに、E100での視認（runner L645）は「車両IDをkeyにしたdict」に新しいkeyを追加するため、受信済みの車両が自分で視認しても「最初の値」（他車の古い時刻）が使われ続ける |
| A13 | runner側は確認 | `arrival.py` L43 はsimulation時刻。**50 runの平均を車両IDごとに取ってからCDFにする集計**は `map_one/results/*` 側で、Phase 0ではまだ読んでいない（Phase 4で確認する） |
| A14 | 確認 | `Agent.py` L49 で初期値0.0、runner L990 |
| A15 | 確認 | HEADのfileは `{"E0":["E16"]}`、`b527323`・`1c82e6f` は `{"-E1":["E2","E3"],"E1":["E2","E3"]}`。dicomo2026側は直さない。`find_route.py` の絶対pathはL109, L126, L135 |
| A16 | 確認 | runner L288–327。代替先は `find_alternative_shelter_choice`（自由流速度11.0を直書き）。到着edge手前の `E107`・`E130` で毎step判定され、経路変更済みflagを見ない |
| A17 | 確認 | `motivation.py` L371–379 |

### B区分・C区分

| ID | 結果 | 備考 |
|---|---|---|
| B1 | 確認 | SUMOに `--seed` なし |
| B2 | 確認 | rou/addにvTypeなし。Uターン車両も同様。歩行者は `DEFAULT_PEDTYPE`（SUMO既定約1.39 m/s。表2は1.38 m/s）→ 追加N6 |
| B3 | 確認 | L971–972 |
| B4 | 確認 | L840–847。`VEHICLE_INTERVAL` は読み込むだけ |
| B5 | 確認 | L149 |
| B6 | 確認 | L153、減速は逆走車だけ |
| B7 | 確認 | 判定は「対向edgeの車両がlane 1、自車がlane 2」だけで、距離・前後関係を見ない |
| B8 | 確認 | `v_free=5.0`。`v_min` はすでに2.0。`get_local_density` の前後edgeの誤りも確認 |
| B9 | 確認 | L449 |
| B10 | 確認 | `VehicleInfo.v2v_avg_evac_time_by_route_by_recive_time` |
| B11 | 確認 | L865–902 |
| B12 | 確認 | L904–939 |
| B13 | 確認 | 相手側の通信可否を見ない |
| B14 | 確認 | |
| B15 | 確認 | |
| B16 | 確認 | 交差点内の車両で `get_around_edgeIDs` が例外になるかは未確認（runner L388–429はtryの外）。Phase 1の実行で確認する |
| B17 | 確認 | 失敗時は `(count, None, None)` を返し、runnerは車両を削除して成功数を加算する |
| B18 | 確認 | |
| B19 | 確認 | 経路が見つからない場合は生成関数が何もせず返り、runnerが加算する。候補が0件の場合は `to_edge_list[0]` のIndexErrorでexceptへ入り、加算されない（同じ「失敗」で扱いが2通り） |
| B20 | 確認 | |
| B21 | 確認 | さらに `departPos` を**元の（反対方向の）laneの長さ**から計算しており、新しい開始edgeの長さを使っていない |
| B22 | 確認 | さらに **s1とs3は `scenario_id` 以外が完全に同一**（どちらもU 400/150） |
| B23 | 確認 | 例: `normalcy_value_about_route_change_*`、`min_motivation_*`（`wrong_way_driving_min_motivation_value` は未使用）、`shelter_occupancy_rate_threshold_*`、`alpha`、`following_rate`、`shelter_*_capacity`、`vehicles_to_shelter_*` |
| B24 | 確認 | |
| C1 | 確認 | runner L212–235 |
| C2 | 確認 | runner L801 |

### 追加で見つけた不備（N）

重大度は暫定。A相当のもの（N1, N2）は、直す前に承認が必要。

| ID | 区分 | 内容 | 場所 | 結果への影響 |
|---|---|---|---|---|
| **N1** | A相当 | **通信不可の車両は、自分で視認した津波も含め、情報を一切取得しない。** 取得判定ブロック全体（runner L434）とモチベーションの情報項（`motivation.py` L310）が通信可否で囲まれている。E100での視認自体（runner L645）は通信可否と無関係に `VehicleInfo` に記録されるが、Agentの取得flagにならない | runner L434–469、`motivation.py` L310 | システム無し条件では全車両で `I_{i,a}=0`。システム有無の差に「視認した津波の効果」が混ざる |
| **N2** | A相当（要確認） | **乗り捨てた車両を即座にnetworkから削除している**（灰色に塗った直後にremove）。乗り捨て車両が道路を塞がない | runner L630 | 乗り捨てが後続車の流れを良くする方向に働く。論文の想定（車両を路上に残すか）を確認したい |
| N3 | B | 全車両に毎step `setLaneChangeMode(1024)` をかけている（`decline_edge_arrival_flag` を立てる処理がなく、条件が常に真）。逆走時の `setLaneChangeMode(512)`（L584）は次stepで上書きされる | runner L365–366 | 逆走の実行可否・挙動が意図と違う可能性 |
| N4 | B | 到着の記録先が実際の到着edge（E2/E3）ではなく、`VehicleInfo` の目的地。所要時間は `Agent` の目的地edgeから探した避難地に書く（2つがずれると別々の避難地に入る） | `arrival.py` L48, L55–66 | A3の修正後に目的地の更新漏れがあると、収容率と経路平均がずれる。到着edgeから決める |
| N5 | B | 渋滞判定の閾値（先行車探索100 m、gap 20 m、密度0.03、前方5台、速度2.0 m/s）が直書き | `congestion.py` `is_vehID_in_congested_edge` | 「渋滞に巻き込まれた時刻 t=0」の定義そのもの。configへ出して `run_config.json` に残す（値は変えない） |
| N6 | B | 歩行者の速度が表2（1.38 m/s）ではなくSUMO既定 | `abandonment.py` | 小。pedestrian vTypeを定義する |
| N7 | 記録 | `B(t)`・`φ` は0〜899 sの表で、900 s以降は899 sの値。到達後はほぼ上限なので影響は小さい | `motivation.py` | 原稿に書くかは任意 |
| N8 | 記録 | 出発地1（-E1）の200台は全員避難地A（容量100）、出発地2（E1）の200台は全員B（容量300）へ向かう設定 | runner L832–835 | 不備ではなく設定。原稿に明記が必要 |

---

## 2. jip_revから移植するもの

### 2.1 移植する関数・module（すべて `code/` 配下、commit `35f9c7e`）

| 用途 | 移植元 | 備考 |
|---|---|---|
| 通信ラウンド（V2V only / DTN、snapshot一括更新、連結成分内multi-hop） | `evacsim/sim/communication_round.py`（`execute_v2v_communication_round`、`v2shelter_communication`、`record_direct_tsunami_precursor_info`、`_build_undirected_communication_graph` ほか） | B13（参加者を通信可の車両に限定）、B14、B15、D6 |
| 情報レコード（不変レコード、source_time、TTL、deepcopy） | `evacsim/agents/VehicleInfo_round.py`（`InformationRecord`、`information_record_is_preferred`、`VehicleInfo`） | B10/B12（表全体に1時刻）、A12の「copyして渡す」部分。jip_revは `bootstrap()` で `sys.modules` を差し替えて読み込ませているが、zsn2027では直接importする |
| 通信相手の候補 | 1-1-2 runner `_build_candidate_neighbors`、`evacsim/sim/neighbors.py` | B16 |
| 経路の評価 | `evacsim/sim/routing.py`: `evaluate_route_maneuver_decision`、`_estimate_current_route_time`、`_evaluate_forward_route`、`_evaluate_u_turn_candidate`、`_evaluate_all_candidates`、`_time_from_current_to_divergence`、`OwnSpeedTracker`・`update_own_speed_tracker`・`get_own_recent_speed`、`update_target_after_forward_change` | A2の判定（gainの計算だけを使う）、A3。`apply_normalcy_threshold` は使わない |
| 経路変更の実行と記録 | 1-1-2 runner `_mark_successful_route_change`、`_mark_failed_route_change`、`_execute_set_route_edges`、`_execute_generated_vehicle_route_change`、`_record_route_change_event`、`_assert_route_change_consistency` | A4、B19 |
| 経路平均（時間窓300 s・最低3台）、到着時の更新 | 1-1-2 runner `get_avg_time_by_route`、jip_revの `arrival.py` | A10（`travel_time_offset=0`）、A11、D10 |
| Uターン車両の再生成 | jip_revの `vehicle_generation.py` | B21 |
| seed・生データ出力 | `revision_options.py`（`seed`、`save_raw`）、runnerの `raw.json` 出力 | B1の一部、A13の一部 |
| 坂道の速度制御 | `traffic_state.py`（密度係数・平滑化を含む） | B8 |

呼ばないもの: `is_route_time_difference_exceeding_threshold`、`find_alternative_route_calculated_time`、同調の `P_follow` 関係（`MAJORITY_EVENT_WEIGHTS` など）、`majority_require_positive_gain`。

### 2.2 jip_revの地図固有の定数・設定（dicomo2026の地図では一致しない）

| 定数・flag | 場所 | JIPの値 | ZSN2027での扱い（案） |
|---|---|---|---|
| `V2V_ROUTE_FAMILY_MARKERS` | `routing.py` L257 | E43, E25, E26, E7, E42, E41 / E22, E21, E23, E29, E8, E30 | configへ。dicomo2026の8経路（r_0〜r_7）から作る |
| `V2V_PREFIX_INITIAL_COMMON_PREFIX` | `routing.py` L255 | E0, E1, E20 | configへ（出発地ごとに -E1, E100 / E1, E120, E121） |
| `TCUR_PRE_X_EDGES`、`tcur_speed_since_x`、`POST_X_ENTRY_TIME` | `routing.py` L77–79 | E0, E1, E20 | X固有。使わない（`tcur_speed_since_signal` は信号の流入edgeから自動で決まるので使える。dicomo2026のnetには信号が5つある） |
| `ORIGIN_EDGE_ID`、`fix_origin_edge`、`fix_pre_x_alternatives`、`PRE_X_DECISION_EDGES`、`PRE_X_SKIP_EDGES` | `routing.py` L253、runner L210–211 | E0 / E1 | JIPの「分岐前・分岐後」の判断構造そのもの。ZSN2027では判断の契機が式1なので使わない |
| `SHELTER_BY_ENTRANCE_EDGE` | `routing.py` L3809 | E16→ShelterA_1, E13→ShelterA_2 | configへ: E2→ShelterA_1、E3→ShelterB_1 |
| `ROUTE_CHANGE_PROHIBITED_EDGES` | runner L497 | E13, E150, E16, E12, E5 | configへ。dicomo2026の値は未定（到着edge E2/E3と、その手前の扱いを決める必要がある） |
| `PAPER_TLS_IDS`、`X_JUNCTION_ID`、`tls_layout`、`tls_x_phase` | runner L185, L244 | X/Y/Z | 使わない（dicomo2026のnetの信号はそのまま） |
| `initial_alt_share`、`initial_route_b_share`、`depart_interval_s` | `revision_options.py` | 4経路の初期配分 | 使わない（生成はB4どおり一定5 s） |
| `route_change_policy` | `revision_options.py` | JIP本実験は `per_junction` | 判断事項D18 |

dicomo2026の地図の分岐（netと `rou.xml` の8経路から推定。**要確認**）:
- 出発地1（-E1 → E100）: E100の終点でE101 / E110に分かれる（X1）、E103の終点でE104 / E108に分かれる（Y1）
- 出発地2（E1 → E120 → E121）: E121の終点でE122 / -E116に分かれる（X2）、E127の終点でE128 / -E144に分かれる（Y2）
- 到着edge: E2（ShelterA_1、容量100）、E3（ShelterB_1、容量300）

### 2.3 移植で分かった論点（jip_rev側は変更しない）

| ID | 内容 | ZSN2027への影響 | JIPの条件でも起きるか |
|---|---|---|---|
| **P1** | 経路平均の表は `information_key="route_average_time"` の**1件だけ**で、避難地を区別しない。JIPは同じ避難地の2入口を `merge_route_info_within_shelters` で1つの表にしてから配るので問題にならない | dicomo2026では避難地AとBが別の表を持つ。A行きの車がAの表を持ったまま、B行きの車（Bの表）と通信すると、新しい方の表で丸ごと置き換わり、もう一方の避難地の表を失う（B11と同種） | 起きない（避難地が1つ） |
| **P2** | 候補の行き先は「必ずもう一方の入口」（§10.6）。同じ目的地への別経路は候補にならない | dicomo2026では同じ避難地への別経路がある（例: A行きのr_0とr_3、B行きのr_4とr_7）。A3の「最良の代替経路」に同じ避難地への別経路を含めるかが決まらない | JIPの設計どおり（起きない） |
| P3 | 津波情報は早い検知時刻を優先（`information_record_is_preferred`） | D11で論文どおり新しい方に変える | JIPは津波を扱わないので結果に関わらない |
| P4 | 評価関数は表を持たない車でも呼べる（候補が自由流で作られる場合がある） | A2の「テーブル未受信 → False」は、評価関数の外で受信の有無を判定する | `require_table_for_candidates=true` の4経路では候補が作られない |

---

## 3. 判断事項

依頼の表（D1〜D13）の既定案に加え、Phase 0で見つかった論点をD14〜D19として追加した。返答がなければ既定案で進める。

| ID | 決めること | 既定案 |
|---|---|---|
| D1 | `U`・`θ_va`・`w_tsu` の値 | 基準は `U` N(700, 150²)、その他の運転者の `θ_va` N(5500, 400²)、積極的な運転者の `w_tsu` N(650, 150²)。`U` を振る実験は平均200/400/600/800、標準偏差150固定 |
| D2 | `U`・`D`・`w` の負の抽選値 | 0で切断した正規分布（JIPの `truncate_theta` と同じ方法） |
| D3 | `M_min` | 下限なし（`−D_i` をそのまま） |
| D4 | 混雑情報の「取得」とみなす所要時間差 | 0 s（代替の方が早ければ成立） |
| D5 | C1（行動後のreset） | OFF（ONと比較できるようにする） |
| D6 | 1回の通信で届く範囲 | JIP改訂版と同じ（同じ回の連結成分内はmulti-hop） |
| D7 | 向かい合いと判定する距離 | 50 m |
| D8 | C2のteleport | 無効（`-1`）。stepごとに停止車両を監視しデッドロックを報告 |
| D9 | A16の強制変更 | 残す。決意による変更と別に数え、表でも別列 |
| D10 | JIPの設定（時間窓300 s・最低3台、TTL 300 s、自車の直近60 sの速度、下限0.12 m/s、表に値がある経路だけを候補） | 使う。原稿に書く設定として列挙 |
| D11 | 津波情報の時刻 | 論文どおり新しい時刻 |
| D12 | 閾値と `B(t)` の再調整 | 行う（依頼の手順どおり） |
| D13 | 改善の候補 | 1（3方式の比較）と2（情報伝達の指標）を入れる |
| **D14**（N1） | 通信不可の車両が**自分で視認した**津波情報を `I_{i,a}` に入れるか | 入れる（視認は通信と無関係。伝達はしない）。システム有無の差を通信の効果だけにするため。DICOMO2026からの変更点として記録 |
| **D15**（N2） | 乗り捨てた車両を路上に残すか | 論文の記述を確認したい。記述がなければDICOMO2026と同じく削除し、原稿に明記する |
| **D16**（P1） | 避難地A・Bの経路平均の表をどう持つか | 避難地ごとに別の表として持つ（`information_key` を避難地IDにする）。各表の中はJIPの設計どおり「表全体に1時刻」 |
| **D17**（P2） | 同じ避難地への別経路を代替候補に含めるか | 含める（A3の記述「最良の代替経路」「避難地が変わる場合は…」どおり）。jip_revの候補生成のうち「行き先は別の入口」の条件だけをconfigで外す |
| **D18** | 経路変更の回数 | 1台1回（DICOMO2026とJIPの既定 `once`）。JIP本実験の `per_junction` は使わない |
| **D19** | dicomo2026の分岐（X1=E100終点、Y1=E103終点、X2=E121終点、Y2=E127終点）と、経路変更を禁止するedge | 分岐は上記で確定。禁止edgeは到着edgeのE2・E3だけ |

---

## 4. Phase 1に進む前の実務的な注意

- 実行用venv `scenarios/IJDRR/ishinomaki/.venv/bin/python` は、このsessionのsandboxでは起動できなかった（python本体がrepository外へのsymlinkのため）。Phase 1でtestと試走を行うときはsandbox外での実行許可が必要になる。
- jip_rev（`~/vehicle-assistant-system-rev`）もsandboxの読み取り範囲外で、今回は個別に許可を得て読んだ。Phase 3でcopyするときも同じ。
