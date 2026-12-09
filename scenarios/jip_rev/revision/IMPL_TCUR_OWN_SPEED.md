# 実装修正の指示(2026-12-09)

1. T_cur を「自車の過去 N 秒の平均速度」で見積もる(§1〜§8)
2. 同調で従う車の行動:判断の記録と、損な U ターンを止めるフラグ(§9、査読 R2-2)
3. 2 経路の同調の従い方を 4 経路と同じ関数にそろえる(§10)
4. 信号を原稿 5.1.1 どおり X・Y・Z の 3 交差点だけにする(§11)
5. 前方変更の後に目的の入口を更新する(B4、§12)

5 つとも同じ再実行(§5 の 3)に入れる。実装の順は §10 → §9 → §1〜§8 の確認が楽(§9 の記録と案 B のフラグが共通の関数 1 か所で済む)。

対象:改訂ブランチ `jip/revision-26S015f` の `scenarios/jip_rev/`(E4h のコミット 4520e42 / 70b1e04 の続き)。
方針:**案 B を採用**(著者決定、12/09)。原稿 3.3 節の記述「運転者 i の車両の最近の平均速度」(D4)に実装を合わせる。
これまでと同じく、**フラグで切り替え、既定は元の動作**にする。

---

## 1. 背景(何が問題か)

分岐後(E20 より先)の正常性バイアスの判断で、今の経路の残り時間を次のように見積もっている。

```
T_cur = 残り距離 / v
v     = traci.edge.getLastStepMeanSpeed(今いる edge)   # 直前 1 ステップの、その edge 上の全車平均
        1.8 m/s 未満・取得失敗・非有限なら 1.8 m/s     # MIN_ROUTE_EVALUATION_SPEED
```
(`code/evacsim/sim/routing.py`:`_get_current_speed` 2323 行付近、`_estimate_current_route_time` 2407 行付近)

- 信号待ちや列での一時停止でも v ≈ 0 → 下限 1.8 m/s → 残り 2.6 km なら T_cur ≈ 1,430 s。
- 候補(U ターン)は表の経路平均から求めるので、短縮時間 T_cur − T_cand が過大(E4h-w300 の DTN で中央値 640〜790 s)。
- 原稿は「自車の最近の平均速度」で、実装と食い違っている(D4)。査読 R2-1(a)・R2-2・M4 の回答にも効く。

## 2. 仕様(新しい見積もり)

```
v_own(t) = (d(t) − d(t_ref)) / (t − t_ref)
  d(t)   : traci.vehicle.getDistance(vehID)(生成からの走行距離 [m])を毎ステップ記録した値
  t_ref  : max(t − N, 記録の最初の時刻)
  N      : tcur_speed_window_s(60 s で確定、12/10)

v = v_own                      … t − t_ref ≥ tcur_speed_min_history_s(既定 10 s)のとき
v = FREE_FLOW_SPEED            … 記録が短すぎるとき(生成直後。分岐後の判断では通常起きない)
v = max(v, tcur_min_speed)     … 下限(既定 1.8 m/s。元と同じ値)
T_cur = 残り距離 / v           … 残り距離の計算は変えない
```

- **通信しない車**は今までどおり `FREE_FLOW_SPEED`(変更しない)。
- 分岐後の**前方変更の候補**で「分岐点までの時間」に使う速度(`_time_from_current_to_divergence` の `current_route.current_speed`、2728 行付近)も同じ v になる。`CurrentRouteEstimate.current_speed` を差し替えれば自動でそろうので、別の速度を持ち込まないこと。
- **分岐前(E0/E1)の判断は変更しない**(表どうしの比較のまま)。
- **同調バイアスの判断も変更しない**(記録の追加と案 B のフラグは §9)。
- 記録はステップ時刻と走行距離の組で持ち、`N + 1` 秒より古いものは捨てる。キーは SUMO の vehID。到着した車・消えた車(U ターンの再生成で消える元の車)の記録は消す。U ターン後の車は経路変更済み(1 台 1 回)なので、新しい ID の記録が短くても判断には使われない。

## 3. 実装箇所

### 3.1 フラグ(`code/evacsim/sim/revision_options.py`)
`RevisionOptions` に追加し、`options_from_config` で読む。ファイル先頭のフラグ一覧のコメントにも追記。

| フラグ | 型 | 既定 | 意味 |
|---|---|---|---|
| `tcur_speed_mode` | str | `"edge_last_step"` | `"edge_last_step"`(元の動作)/ `"own_recent"`(案 B)。それ以外はエラーで止める |
| `tcur_speed_window_s` | float | 60.0 | N |
| `tcur_speed_min_history_s` | float | 10.0 | これより短い記録しかなければ自由流 |
| `tcur_min_speed` | float | 1.8 | 速度の下限(元の `MIN_ROUTE_EVALUATION_SPEED`) |

### 3.2 速度の記録と取得(`code/evacsim/sim/routing.py`)
- モジュール変数 `TCUR_SPEED_MODE`、`TCUR_SPEED_WINDOW_S`、`TCUR_SPEED_MIN_HISTORY_S` を追加。`MIN_ROUTE_EVALUATION_SPEED` は runner から `tcur_min_speed` で上書きする(既定 1.8 で今と同じ)。
- 記録用の小さなクラス(例:`OwnSpeedTracker`、`collections.deque` を vehID ごとに持つ)と、次の 3 関数を追加:
  - `update_own_speed_tracker(veh_ids, current_time)`:各車の `traci.vehicle.getDistance` を記録し、古い記録・いなくなった車を消す。**`TCUR_SPEED_MODE == "own_recent"` のときだけ**記録する(既定ではこの関数は何もしない)。
  - `get_own_recent_speed(veh_id, current_time) -> tuple[float | None, float]`:v_own と実際に使った窓の長さを返す。記録不足なら `(None, 窓長)`。
  - 単体テストで traci なしに試せるよう、記録・計算部分は traci に依存しない形にする(`getDistance` の呼び出しは update 関数の中だけ)。
- `_get_current_speed`:`TCUR_SPEED_MODE == "own_recent"` かつ通信する車なら `get_own_recent_speed` を使い、§2 の規則で v を決める。`edge_last_step` のときは**今のコードの経路を一切変えない**(後方互換の完全一致のため)。
- `CurrentRouteEstimate` に `speed_source`(`"edge_last_step"` / `"own_recent"` / `"own_recent_short_history"` / `"free_flow"` / `"floor"` など)と `speed_window_used` を足す。

### 3.3 runner(`code/scenarios/JIP/1-1-2/simulation/runner_simulator.py` と `1-1-4` の両方)
- 200〜211 行付近のモジュール設定に、§3.1 の 4 つを `_routing_module` へ渡す行を追加。
- `control_vehicles()` の先頭(`vehIDs` 取得の直後、通信ラウンドより前)で `_routing_module.update_own_speed_tracker(vehIDs, current_time)` を毎ステップ呼ぶ。
- `[RUN_CONFIG]`(1932 行付近)に `tcur_speed_mode`、`tcur_speed_window_s`、`tcur_speed_min_history_s`、`tcur_min_speed` を出力。

### 3.4 判断ログ(`routing.py` の `DECISION_LOGGER` 呼び出し、3430 行付近の `post_x` / `post_x_majority`)
次の項目を追加する(既存の項目は変えない)。
- `remaining_distance`、`v_used`、`v_source`、`v_window`
- `v_edge`:比較用に、モードにかかわらず `getLastStepMeanSpeed(今の edge)` の値も記録する(状態は変えない読み取りのみ)

### 3.5 ツール
- `tools/e2e_preflight.py`:条件表に `tcur_mode` と `N` の列を追加。
- `tools/analyze_decisions.py`:`post_x` について、`v_source` ごとの件数、`v_used` と `v_edge` の分布、承認された U ターンの短縮時間の中央値・四分位を条件 × 版ごとに出す。
- `tools/e2e_check.py`:§4.4 の検査を追加。

## 4. 確認(この順に行い、どれかが通らなければ実験に進まない)

### 4.1 単体テスト(traci なし)
1. 9 m/s 一定で走った記録 → v_own = 9.0。
2. 60 s 中 30 s 停止・30 s を 9 m/s → v_own = 4.5。
3. 記録が 20 s 分しかない → 20 s で割る(窓長 20 を返す)。
4. 記録が 5 s 分 → `None`(自由流になる)。
5. 60 s 完全停止 → 0 → 下限 1.8 が使われる(`v_source = "floor"`)。
6. N + 1 秒より古い記録が消えている。到着した車の記録が消えている。

### 4.2 後方互換(フラグ既定 = `edge_last_step`)
- E4h-w300 の `mu150_p010`(DTN と V2V only、シード 1)と E4h-ext の `mu050_p010`(シード 1)を今のコードで実行し、70b1e04 の出力と `raw.json`・`decisions.jsonl.gz` が**完全一致**すること。

### 4.3 動作確認(クラウドで 1 回ずつ、`own_recent`、N = 60)
- 同じ 2 条件で実行し、次を報告する:完了時刻、平均到着、経路変更の内訳(分岐前 / 分岐後の前方 / U ターン / 同調)、承認 U ターンの短縮時間の中央値、`v_source` の内訳。
- 期待:U ターンの短縮時間の中央値が数百 s から大きく下がる。下がらなければ原因を調べてから進む。

### 4.4 E2E(`revision/E2E_TEST_PLAN.md` の流れに追加)
- 実験定義 `experiments/e2e/` に `own_recent` の版を追加(2 経路 × DTN / V2V only × シード 1–2)。
- `e2e_check.py` に追加する検査:
  - `[RUN_CONFIG]` の `tcur_speed_mode` が定義どおり。
  - `post_x` の全記録で `t_cur == remaining_distance / v_used`(相対誤差 1e-6 以内)。
  - `v_used ≥ tcur_min_speed`。通信する車で `v_source == "edge_last_step"` が 0 件(`own_recent` の版)。
  - `own_recent` の版で、承認 U ターンの短縮時間の中央値が 400 s を超えたら WARN。

## 5. 実験

| 順 | 実験 | 中身 | 回数 | 目的 |
|---|---|---|---|---|
| 1 | E2E | §4.4 | 約 10 | 計算機での一連の流れの確認 |
| 2 | 感度(`E5t_tcur.toml`、新規) | 2 経路、W=300、θ 切断あり、μθ = 50 / 150 × P = 0.10 / 0.30 × DTN / V2V only × シード 1–10 × N = 30 / 60 / 120 | 240 | N = 60 の結論が N = 30 / 120 でも変わらないことの確認。今の版(`edge_last_step`)は E4h の同じシードを比較に使う。回答書用の比較表 |
| 3 | 本実験のやり直し | `E4h_heatmap.toml`(W=300)と `E4h_ext.toml` を `tcur_speed_mode = "own_recent"`、N = 60 で実行(`--set` で上書き、または新しい実験定義) | 2,500 + 1,500 | Fig.8/9・Fig.12 相当の差し替え |
| (4) | μθ=200 の切断ありの追加 | 案 A を採る場合のみ | 500 | |
| 2b | B4 の影響(`E5b_b4.toml`、新規) | 2 経路、W=300、θ 切断あり、μθ = 50 / 150 × P = 0.10 × DTN / V2V only × シード 1–10 × `fix_forward_target_update` = false / true(ほかは本実験と同じ新しいフラグ) | 80 | DTN − V2V only の差が B4 の修正で残るか・どれだけ縮むかを本実験の前に見る(§12.5) |
| 5 | 通信なしの基準線 | 本実験と同じ設定で通信なし。**経路情報を持たない車は判断しない(同調も含む)ので、μθ・P によらず結果は同じになるはず** → μθ = 150・350 × P = 0.10 の 2 条件 × シード 1–50 で十分(2 条件が一致することも確認) | 100 | M3:通信そのものの効果と DTN の上乗せを分ける。実験の定義 `E2_none.toml` は古い条件のままなので作り直す |
| 6 | 区間ごとの台数の推移 | `log_sections = true` で本実験の代表条件(μθ = 50・150・350 × P = 0.10・0.30)を数シード | 少数 | M1・R2-3:いつどこで渋滞したか(新しい図)。本実験に `log_sections` を付けるなら追加の実行は不要 |
| (7) | 4 経路の再実行 | 本実験と同じフラグで 1-1-4 の 5×5 格子。Fig.10/11 は DTN だけなので DTN のみ × シード 1–50 | 1,250 | 4 経路を再実行すると決めた場合のみ(§7) |

- 2・2b・3・5 は `majority_follow_mode = "best_maneuver"`、`tls_layout = "paper_xyz"`、`fix_forward_target_update = true`(2b は false との比較)、`log_decisions = true` で回す(§9.6、§10.5、§11.6、§12.6)。
- 分析のみで済むもの:R1-3(情報を運んだ車の避難時間)。`log_information` の伝達ログから「情報を渡した・運んだ車」と「受け取って経路を変えた車」の到着時刻を比べる集計を `tools/analyze_information.py` に追加する(本実験の出力を使う)。
- W=600 の感度は、時間が足りなければ今回は回さない(既存の W600 は `edge_last_step` 版であることを図と本文に注記)。
- 実験 ID に版が分かるよう `--name E4h-w300-tcurB` などを付ける。
- 規模の目安:3 は計 4,000 回で、ubuntu 56 並列なら 15〜18 時間。

## 6. 原稿・回答書に反映すること(実装後)

- 3.3 節:T_cur = 残り距離 ÷ 自車の過去 N 秒の平均速度(下限 1.8 m/s)。N の値を書く。表 1 にも N を追加。
- R2-1(a)・M4:今の経路は自車の走行から直接分かる(T_cur)、走っていない経路は共有情報で補う(T_cand)、という役割分担として説明する。
- 回答書の冒頭の開示:元の実装は「今いる道路の直前の全車平均速度」で、原稿の記述と違っていたこと。修正して再実行したこと。

## 7. 決めること・範囲外

- (決定済み、12/10)N = 60 s。感度実験 2 の N = 30 / 120 は、結論が N に依存しないことを示す頑健性の確認として回す(回答書用)。
- 下限 1.8 m/s を残すか(60 s 完全に止まっていた車だけに効く。残すなら原稿に書く)。
- 本実験で案 B のフラグ `majority_require_positive_gain` を on にするか(§9、12/11 まで)。
- (決定済み、12/10)同調で従う車の経路の選び方は、2 経路を 4 経路の方式(見積もり時間が最短の候補)にそろえる(§10)。
- (決定済み、12/10)信号は原稿どおり X・Y・Z の 3 交差点だけにする(§11)。黄の秒数(§11.2)は要決定。
- (決定済み、12/10)目的の入口の更新(B4)は実装を直す(§12)。
- (決定済み、12/10)車線数(E20 の 2 車線、E0 の一方通行)と車両の寸法・加減速度(Table 1 との違い)は対応しない。
- 坂道の速度制御の密度係数・平滑化(§12.7):原稿 Table 2 に追記するか、実装から外すか。
- 坂道の区間の長さ(原稿 200 m、実装 152.9 m と 210.5 m):原稿を実装に合わせるか。
- 「渋滞中の運転者」(原稿 4.1):原稿から削るか、渋滞の判定を実装に入れるか。
- θ の分布(案 A:μθ = 200 も切断ありで追加するか)。
- 4 経路を再実行するか(する場合は §5 の 7。旧来の通信方式のみの件 B5 もそこで扱う)。
- 範囲外(今回は触らない):E20 で判断しない仕様、分岐前に同調がない仕様(原稿に書く。§10.6)。

## 8. 完了の条件

- §4.1〜4.3 がすべて通り、結果を報告している。
- 変更をコミット・push し、`git diff --stat 70b1e04 HEAD -- scenarios/jip_rev/code` に、意図した変更以外が入っていない。
- E2E(§4.4)が計算機で FAIL 0。
- §9 の確認(§9.5)、§10 の確認(§10.4)、§11 の確認(§11.5)、§12 の確認(§12.5)がすべて通っている。

---

## 9. 同調で従う車の行動(査読 R2-2)

### 9.1 背景
- R2-2(必須):同調バイアスを正常性バイアスと別に作っているが、短縮時間 T_cur − T_alt が大きいほど経路変更の確率が上がるのが自然では。式 (2)・(3) の設計の理由を示すこと。
- 2 経路の実装:同調で従うと決まった車は、短縮時間を見ずに、**もう一方の入口へ U ターン**する(runner 1655〜1810 行付近 → `routing.find_uturn_shortest_route_to_current_shelter_group`、1850 行)。同調の判定を受けるのは正常性で変えなかった車(短縮時間 ≤ θ)なので、**U ターンの方が遅い車(短縮時間が負)も従い得る**。
- この判断は**ログに記録されていない**(`post_x_majority` を出すのは `evaluate_route_maneuver_decision` 経由の 4 経路だけ)。
- **2 経路と 4 経路で従い方が違う**(従うかどうかの判定は同じ。違うのは従うと決まった後の経路の選び方):
  - 2 経路:`find_uturn_shortest_route_to_current_shelter_group`。候補は同じ避難所の別の入口だけ(2 経路では 1 つしかない)。必ず U ターンで、選ぶ基準は距離(候補が 1 つなので実質的に選んでいない)。時間・表・T_cur は使わない。
  - 4 経路(runner 1785〜1810 行付近):`evaluate_route_maneuver_decision(apply_normalcy_threshold=False)`。候補は別の入口すべて × {前方変更、U ターン}。**見積もり時間が最短の候補**を選ぶ(前方変更もあり得る)。短縮時間は計算するが、**判定には使わない**(候補があれば承認。短縮時間が負でも実行)。
- 情報(2 経路分の表)を持たない車は、同調も含めて判断しない(runner の `len(...) < 2` の判定が両方の判断より前にある)。

### 9.2 方針
- **回答は案 A(設計の理由を説明する)を基本にする。** 正常性 = 情報にもとづく自分の判断(θ は変えるのに必要な最低限の得)、同調 = 周りの行動をまねる社会的影響として、2 段階のモデルと説明する。
- 実装では次の 2 つを行う。
  1. **同調の判断を記録する(必須)。** 「損な U ターン」がどれだけ起きているかを数え、回答書と案 B の判断に使う。
  2. **案 B のフラグを用意する(既定 off)。** 従うと決まっても、短縮時間 > 0 のときだけ実行する。本実験で on にするかは、感度実験(§5 の 2)の記録を見て **12/11 までに決める**。

### 9.3 実装:同調の判断の記録(`log_decisions` が true のとき)
§10 で 2 経路も `evaluate_route_maneuver_decision(apply_normalcy_threshold=False)` を通るので、記録はこの関数の `post_x_majority`(2 経路・4 経路共通)を拡張して行う。

- **従わなかった判定も記録する**:抽選で外れた場合は評価関数を呼ばないので、runner の同調の分岐で kind `"majority_draw"` の 1 行を出す。項目:`veh`、`edge`、`t`、`theta`、`n_rc`、`n_uturn`、`n_eff`(重み付きの観測数)、`p_eff`、`random`、`follow`(bool)。従った場合も同じ 1 行を出し、続けて `post_x_majority` が出る。
- `post_x_majority` に足す項目:`n_eff`、`p_eff`、`random`(runner から評価関数に渡すか、`majority_draw` と `veh`・`t` で突き合わせられるようにする)、選んだ候補の `maneuver`(前方 / U ターン)、`gain_chosen`(= 既存の `gain`)。§3.4 の `v_used` などもここに入る。
- `majority_follow_mode = "legacy_uturn"`(§10 の既定)で 2 経路を回すときは、記録のためだけに評価関数を呼び、`post_x_majority` の項目に加えて、実際に選んだ U ターン(`find_uturn_shortest_route_to_current_shelter_group` の結果)の `t_chosen` と `gain_chosen` を残す。選んだ経路が評価の候補にない場合は null にし、理由を残す。
- **記録のための計算で判断を変えないこと**(traci は読み取りのみ。乱数を使わない)。

### 9.4 実装:案 B のフラグ
- `revision_options` に `majority_require_positive_gain`(bool、既定 false)を追加。[RUN_CONFIG]・e2e_preflight の表にも出す。
- true のとき:
  - `evaluate_route_maneuver_decision(apply_normalcy_threshold=False)` の中で、最短候補の `gain ≤ 0` なら承認しない(`approved = False`)。2 経路(§10 の `best_maneuver`)・4 経路とも、この 1 か所で効く。
  - runner は承認されなかった場合、失敗として `_mark_failed_route_change(reason="majority", failure_reason="nonpositive gain")` で記録する。その出来事は観測済みのまま(同じ出来事で引き直さない。今と同じ)。
  - `majority_follow_mode = "legacy_uturn"` と組み合わせた場合はエラーで止める(案 B は `best_maneuver` が前提)。
- T_cur は §2 の設定(`tcur_speed_mode`)に従う。正常性の判断と同じ値を使うこと。

### 9.5 確認
1. `log_decisions` の on/off で、`raw.json`(到着時刻・経路変更)が完全一致する(記録が判断を変えていない)。
2. `majority_require_positive_gain = false` で、§4.2 と同じく 70b1e04 の出力と完全一致する。
3. 1 回の動作確認(2 経路、μθ=150・P=0.30、DTN と V2V only、シード 1、`own_recent`、`majority_follow_mode = "best_maneuver"`):フラグ off と on で次を報告する。
   - 同調の判定数、従った数、従った中で `gain_chosen ≤ 0` の数と割合
   - `gain_chosen` の分布
   - 完了時刻・平均到着
4. e2e_check に追加:
   - `majority_require_positive_gain = true` の版で、実行された同調の変更に `gain_chosen ≤ 0` が 0 件。
   - `follow = true` の件数と、raw.json の同調による経路変更(成功 + 失敗)の件数が一致する。

### 9.6 実験への反映
- 感度実験(§5 の 2)は `log_decisions = true`、案 B のフラグは off で回し、条件ごとに「同調で従った U ターンのうち `gain_chosen ≤ 0` の割合」を出す(`tools/analyze_decisions.py` に集計を追加)。
- 案 B を採ると決めた場合だけ、本実験(§5 の 3)で `majority_require_positive_gain = true` にする。

### 9.7 原稿・回答書(案 A の場合)
- 4.2 節に明記する:
  - 同調で従う車は、θ と比べずに、もう一方の入口へ向かう候補(前方変更・U ターン)のうち見積もり時間が最短のものを実行すること(§10 でそろえた後の規則。2 経路では事実上 U ターン)。
  - 経路情報を持たない車は、同調も含めて判断しないこと。
- R2-2 への回答:2 段階のモデルにした理由と文献を示し、記録から「同調で従った変更のうち損だった割合」を示す。

---

## 10. 2 経路の同調の従い方を 4 経路にそろえる(12/10 決定)

### 10.1 背景
- 従うかどうかの判定(50 m・60 s の観測、P = 1 − (1 − P_base)^N、1 回だけ抽選)は 2 経路と 4 経路で同じ。違うのは従うと決まった後の経路の選び方だけ:
  - 2 経路(runner 1655〜1810 行付近):`find_uturn_shortest_route_to_current_shelter_group`。もう一方の入口へ必ず U ターン。時間・表・T_cur は使わない。判断ログなし。
  - 4 経路(runner 1785〜1810 行付近):`evaluate_route_maneuver_decision(apply_normalcy_threshold=False)`。もう一方の入口へ向かう前方変更・U ターンのうち、見積もり時間が最短の候補。
- 同じモデルなのに別の関数になっていて、原稿に 1 つの規則として書けない。2 経路の分岐後には前方変更の候補がほぼないので、そろえても 2 経路の行動はほぼ変わらない見込み。

### 10.2 フラグ
- `revision_options` に `majority_follow_mode`(str):`"legacy_uturn"`(既定、今の 2 経路の動作)/ `"best_maneuver"`(4 経路と同じ)。それ以外はエラー。[RUN_CONFIG]・e2e_preflight の表にも出す。
- 4 経路の runner は最初から `best_maneuver` 相当。値を読んで [RUN_CONFIG] に出すだけで、`legacy_uturn` が指定されたらエラーで止める(4 経路に今の 2 経路の方式はない)。

### 10.3 実装(`1-1-2/simulation/runner_simulator.py` の同調の分岐)
1. `majority_follow_mode == "best_maneuver"` のとき、従うと決まった後の `find_uturn_shortest_route_to_current_shelter_group(...)` の代わりに、routing.py の既存関数 `get_best_route_maneuver_without_threshold(...)`(3501 行付近。中身は `evaluate_route_maneuver_decision(apply_normalcy_threshold=False)`、今は未使用)を呼ぶ。
2. 戻り値 `(from_edgeID, shelterID, to_edge_list, time_gain, _, route_edges_for_sumo)` の実行は、**2 経路の正常性の分岐(1450〜1560 行付近)と同じ書き方**にする:
   - `from_edgeID == current_edgeID` かつ `route_edges_for_sumo` があれば `_execute_set_route_edges`(前方変更、change_type `"route_change"`)
   - そうでなければ `_execute_generated_vehicle_route_change`(U ターン、change_type `"uturn"`)
   - 成功・失敗の記録は `reason="majority"`、`observed_event_ids`・`follow_random_value` を今と同じく渡す。
3. 候補がない(`from_edgeID` などが空)場合は `_mark_failed_route_change(reason="majority", failure_reason="no executable route-change maneuver")`(4 経路と同じ文言)。
4. 経路変更禁止の道路のチェックは、今の同調の分岐の先頭のまま(変更しない)。
5. 手前の E1/E20 用の分岐(`can_follow_by_route_id = current_edgeID in {"E1", "E20"}` 以降)は、`PRE_X_SKIP_EDGES` で手前で抜けるため実行されない。`majority_follow_mode` にかかわらず残してよいが、「実行されない(PRE_X_SKIP_EDGES のため)」とコメントを付ける。既定の動作を変えないため削除はしない。
6. `legacy_uturn` のときのコードの経路は一切変えない(§9.3 の記録の追加を除く)。

### 10.4 確認
1. `majority_follow_mode = "legacy_uturn"`(既定)で 70b1e04 の出力と完全一致(§4.2 と同じ 2 条件)。
2. 同じシードで `legacy_uturn` と `best_maneuver` を比べる(2 経路、μθ = 50・150、P = 0.10・0.30、DTN / V2V only、シード 1–3、`own_recent`、N = 60):
   - 同調で従った車について、行き先の入口・行動(前方 / U ターン)・実際の経路が一致する割合
   - 一致しない場合の内訳(前方変更が選ばれた、U ターンの経路が違う、候補なしで失敗、など)
   - 完了時刻・平均到着の差
   - 期待:行き先と行動はほぼ 100% 一致。違いが多ければ原因を調べてから本実験に進む。
3. e2e_check に追加:`best_maneuver` の版で、同調による変更の行き先が、従う前の目的の入口と必ず違うこと。

### 10.5 実験・原稿への反映
- 感度実験(§5 の 2)と本実験(§5 の 3)は `majority_follow_mode = "best_maneuver"` で回す。
- 4.2 節には、2 経路・4 経路共通の 1 つの規則として書く(§9.7)。

### 10.6 変えないもの(原稿に書く)
| 項目 | 原稿に書くこと |
|---|---|
| 候補の行き先は必ずもう一方の入口(「X へ戻って Z 経由で同じ A_1」の候補は作らない。4 経路のみ影響) | 経路を変えるときは目的の入口も変えること |
| 分岐前(E0/E1)に同調がない、E20 では判断しない(D14) | 同調の判定は分岐後だけ。分岐前は共有情報だけで判断すること |
| 情報を持たない車は同調でも判断しない | 判断(同調を含む)は経路情報を受け取ってから始めること |
| 2 経路には分岐後に曲がる先がない | 2 経路では分岐後の変更は U ターンになること |

---

## 11. 信号を原稿どおり X・Y・Z の 3 交差点だけにする(12/10 決定)

### 11.1 背景(今の net.xml)
- 原稿 5.1.1:X・Y・Z に同じ設定の信号。ある方向について青 35 s、黄 7.5 s、赤 42.5 s(赤 = 交差する流れの青 + 黄)。
- 実装(2 経路 `1-1-2/data/ishinomaki_one_two_one.net.xml`、4 経路 `1-1-4/data/ishinomaki_one_four_one.net.xml`):
  - X(918333600):周期 85 s、4 現示(35/10/35/5 s)。経路 A の直進は青 35・黄 10・赤 40 s。
  - Y(2223514512):周期 90 s。経路 A の動き(E41→E14)は常に青。
  - Z(2163628490):**信号なし**(priority)。4 経路では Y–Z の道(E38/−E38、priority 10)が優先で、経路 B 本線(E18→E19)が譲る側。
  - そのほか:918333092、2166920661、2163643376、4159128435、2177225809、1203996219(両構成)、2163628485(4 経路のみ、Y–Z の道の途中)に信号。**これらは脇道のない直線道路の途中の信号**(例:2163643376 は 2 本の道路のつなぎ目で、両方向が同時に青 79・黄 6・赤 5 s。横断歩道の信号に近い)。原稿にはない。
- 各交差点に入る道路(net.xml の connection から):
  | 交差点 | 2 経路 | 4 経路 |
  |---|---|---|
  | X | E20(出発側)、−E43(経路 A 側から戻る)、−E22(経路 B 側から戻る) | 同じ |
  | Y | E41(経路 A、X 側から)、−E14(入口 1 側から) | E41、−E14、E40(Z 側から) |
  | Z | E18(経路 B、X 側から)、−E19(入口 2 側から) | E18、−E19、−E38(Y 側から) |
  2 経路の Y と Z は、脇道のない 2 本の道路のつなぎ目(交差点ではない)。交差する車の流れがないので、現示 2 は「全方向赤」(横断歩行者などに相当)とし、両方向を現示 1 で同時に通す。各方向から見た青・黄・赤の秒数は X と同じになる(原稿の「ある方向について」の値と一致)。

### 11.2 仕様
- フラグ `tls_layout`(str):`"original"`(既定、今の net.xml のまま)/ `"paper_xyz"`。[RUN_CONFIG]・e2e_preflight の表にも出す。
- `paper_xyz` のとき:
  1. **X・Y・Z 以外の信号をすべて外す**(信号なしの優先道路の交差点にする)。
  2. **X・Y・Z に同じ 2 現示の固定周期信号**を置く。オフセットは 3 つとも 0(t = 0 に現示 1 の青から始まる)。
     - 交差点に入る道路(流入)を、**向かい合う 2 本(直進でつながる軸)**と**横から付く 1 本(脇道)**に分け、交互に青にする。
     - 現示 1:下の表の「現示 1」の流入が青 G 秒 → 黄 Y 秒。ほかの流入は赤。t = 0 に始まる。
     - 現示 2:「現示 2」の流入が青 G 秒 → 黄 Y 秒。現示 1 の流入は赤。
     - 1 つの流入から出るすべての動き(直進・右左折・U ターン)は、その流入の現示に従う。
     | 交差点 | 現示 1 | 現示 2 | 直進でつながる軸(net.xml の dir = s) |
     |---|---|---|---|
     | X | E20、−E43(軸) | −E22(脇道) | E20 → E43、−E43 → −E20 |
     | Y(4 経路) | E41(脇道。経路 A の流れ) | E40、−E14(軸) | E40 → E14、−E14 → −E40 |
     | Z(4 経路) | E18、−E19(軸) | −E38(脇道) | E18 → E19、−E19 → −E18 |
     | Y(2 経路) | E41、−E14(両方向) | なし(全方向赤) | 脇道なし |
     | Z(2 経路) | E18、−E19(両方向) | なし(全方向赤) | 脇道なし |
     - 4 経路の Y では、経路 A(E41 → E14)は軸ではなく**脇道からの右折**になる(E40–E14 の Y–Z の道が直進の軸)。経路 A の車が t = 0 から青になるよう、Y では脇道 E41 を現示 1 にした。
  3. 秒数:G = 35 s。**Y(黄)は要決定**:原稿の 7.5 s は、刻み 1 s のシミュレーションでは現示の切り替えがステップの境目でしか起きないため、そのまま入れると 8 s 相当になる見込み(実装時に確かめる)。次のどちらかにし、原稿の値も合わせる:
     - 案 i:黄 8 s → 赤 43 s、周期 86 s
     - 案 ii:黄 7 s → 赤 42 s、周期 84 s
     既定値は案 i(`tls_green_s = 35`、`tls_yellow_s = 8`)。両方フラグで変えられるようにする。
- 4 経路の Z は信号になるので、11.1 の「Y–Z の道が優先」の問題は信号で上書きされる。

### 11.3 実装方法(12/10 にクラウドの SUMO 1.20 で 2 経路の net を使って手順を確認済み)
- **元の net.xml は変えない。** 構成ごとに別の net を作る:
  - `1-1-2/data/ishinomaki_one_two_one_paper_tls.net.xml`、`1-1-4/data/ishinomaki_one_four_one_paper_tls.net.xml`
- **手順 1:netconvert で信号を付け外しする。**
  ```bash
  # 2 経路
  netconvert -s ishinomaki_one_two_one.net.xml \
    --tls.unset 918333092,2166920661,2163643376,4159128435,2177225809,1203996219 \
    --tls.set 2163628490 \
    -o ishinomaki_one_two_one_paper_tls.net.xml
  # 4 経路(Y–Z の道の途中の 2163628485 も外す)
  netconvert -s ishinomaki_one_four_one.net.xml \
    --tls.unset 918333092,2166920661,2163643376,4159128435,2177225809,1203996219,2163628485 \
    --tls.set 2163628490 \
    -o ishinomaki_one_four_one_paper_tls.net.xml
  ```
  - 2 経路で試した結果:信号は X・Y・Z の 3 か所だけ。外した交差点で経路上の動きは優先(`M`、例:E19→E33、E35→E36、E36→E6)。道路・車線の長さと制限速度は元と全件一致。違いは Z が信号になったことと、どこにもつながっていない点(10811285786、dead_end)が 1 つ消えたことだけ。SUMO で読み込めた。
  - 外した交差点は net.xml 上で `type="traffic_light"` の表示が残るが、tlLogic は消え、connection に `tl` が付かないので動作は優先道路の交差点と同じ。気になるなら `type` を `priority` に直す(必須ではない)。
  - `--tls.set` で付けた Z には netconvert が仮の秒数(2 経路では青 82・黄 3・赤 5 s)を入れる。秒数は手順 2 で上書きする。
  - 4 経路の net でも同じ結果になるか(外した交差点で経路上の動きが `M` か)を必ず確かめる。
- **手順 2:秒数を追加ファイルで与える。** `1-1-2/data/tls_paper.add.xml`、`1-1-4/data/tls_paper.add.xml`(新規)に、X・Y・Z の `<tlLogic id="…" type="static" programID="paper" offset="0">` を書く。現示は 4 つ(現示 1 の青 G・黄 Y、現示 2 の青 G・黄 Y)。
  - `state` は信号が制御する動き 1 つにつき 1 文字(G 青・y 黄・r 赤)で、並び順は **手順 1 で作った net.xml** の connection の `linkIndex`。11.2 の表(どの流入がどの現示か)から**スクリプトで生成**する(手で書かない)。U ターンの動きも、その流入の現示に従わせる。
  - SUMO は最後に読み込んだプログラムを使う。`programID` は既存と重ならない名前("off" は予約語)。
  - 代わりに netconvert の `-i`(`--tllogic-files`)で net.xml に直接入れてもよい。どちらかに統一する。
- **手順 3:sumocfg を作る。** `*_paper_tls.sumocfg`:新しい net、既存の add.xml・背景色、`tls_paper.add.xml` を読む。
- 手順 1〜3 を `tools/make_paper_tls_net.sh`(新規)にまとめ、生成物(net・add・sumocfg)もコミットする。netconvert の版(1.20)をスクリプトの先頭に書く。
- runner(両方):`tls_layout == "paper_xyz"` なら `SUMO_CFG` を `*_paper_tls.sumocfg` に切り替える(1-1-2 は 178 行、1-1-4 は 174 行付近)。`original` なら今のまま。
- **元の net の不具合(参考)**:元の net.xml を SUMO で読むと「X の tlLogic で tl-index 3 に青がない」という警告が出る(−E22 → −E20 の右折がずっと青にならない)。使う車がいないので結果には影響していない。新しい信号では、すべての動きに青が出ること(警告が出ないこと)を確認する。

### 11.4 原稿に書く値(案 i の場合)
- 5.1.1:信号は X・Y・Z の 3 か所のみ。同じ設定の 2 現示固定周期で、ある方向について青 35 s、黄 8 s、赤 43 s(周期 86 s、赤 = 交差する流れの青 + 黄)。オフセットはそろえた。
- 2 経路の Y と Z は脇道のない道路のつなぎ目なので、交差する流れの代わりに全方向赤の時間(横断歩行者などを想定)を置いたことを一文添える。

### 11.5 確認
1. `tls_layout = "original"`(既定)で 70b1e04 の出力と完全一致(§4.2 と同じ 2 条件)。
2. 新しい net で、netconvert と SUMO の読み込み時に信号関係の警告(青のない動き など)がないこと。カーブで速度を下げたという netconvert の警告は元の net と同じなので問題ない。SUMO を 1 回走らせて、信号のある交差点が X・Y・Z だけであること(`traci.trafficlight.getIDList()` を [RUN_CONFIG] に出す)。
3. X・Y・Z の各流入について、1 周期の青・黄・赤の秒数を `traci.trafficlight` で 1 周期分記録し、11.2 の値と一致すること(現示 1 の流入:青 35・黄 Y・赤 35 + Y、現示 2 の流入も同じ)。周期が 2 × (35 + Y) になっていること。
4. 信号を外した交差点で、経路上の動きが優先(`M`)であること。
5. 2 経路・4 経路とも全車が終了時刻(4,000 s)までに到着すること。
6. 1 回の比較(2 経路、μθ=150・P=0.10、DTN、シード 1、`own_recent`、`best_maneuver`):`original` と `paper_xyz` の完了時刻・平均到着・経路別の旅行時間・経路変更の内訳を報告する。

### 11.6 実験への反映
- 感度実験(§5 の 2)と本実験(§5 の 3)は `tls_layout = "paper_xyz"` で回す。4 経路を再実行する場合も同じ。

---

## 12. 前方変更の後に目的の入口を更新する(B4、12/10 決定)

### 12.1 背景(コードと 1 回の実行で確認済み。詳細はプロジェクトの `claude/B4_target_update_2026-12-10.md`)
- 目的の入口は Agent(`target_shelter`、`near_edgeID_by_target_shelter`)と VehicleInfo(`target_shelter`、`edgeID_connect_target_shelter`)の 2 か所にある。
- U ターンは車を作り直すので両方とも新しい入口になる(問題なし)。
- **前方変更では更新が漏れている**:
  - 分岐前(E0/E1)の前方変更(2 経路 runner 1361〜1368 行、4 経路 runner 1510〜1520 行付近):Agent の `target_shelter` だけ更新。Agent の `near_edgeID_by_target_shelter` と VehicleInfo の 2 つは古いまま。
  - 分岐後の前方変更(2 経路の正常性の分岐 1470 行付近、4 経路の `_execute_route_maneuver_decision` の前方変更、§10 で 2 経路にも入る同調の前方変更):どれも更新しない。
- 坂道の速度制御(式 (4)、2 経路 runner 1102〜1121 行)は VehicleInfo の `edgeID_connect_target_shelter` の「1 つ手前の道路」(E16 → E150、E13 → E12)で判定する。入口 1 から入口 2 に前方変更した車は、実際に登る E12 で制御を受けない。
- 1 回の比較(2 経路、μθ=150・P=0.10、DTN、W=300、9 m/s、シード 1。判断は両方とも同じ 109 件):E12 を通った 129 台のうち 91 台が制御なし → 修正すると E12 の通過時間の中央値 42 s → 154 s、分岐前に経路 B へ変えた 91 台の旅行時間の中央値 542 s → 860 s、平均到着 1,563 s → 1,637 s。完了時刻は 2,626 s で変わらず(最後の車は経路 A)。

### 12.2 フラグ
- `revision_options` に `fix_forward_target_update`(bool、既定 false)。[RUN_CONFIG]・e2e_preflight の表にも出す。

### 12.3 実装
- 共通の関数 `_update_target_after_forward_change(agent, veh_info, new_shelter_id, new_entrance_edge)` を 1 つ作り(2 経路・4 経路の両 runner から使えるよう evacsim 側に置く)、true のとき次の 4 つを書き換える:
  - `agent.set_target_shelter(new_shelter_id)`
  - `agent.set_near_edgeID_by_target_shelter(new_entrance_edge)`
  - `veh_info.set_target_shelter(new_shelter_id)`
  - `veh_info.set_edgeID_connect_target_shelter(new_entrance_edge)`
- `new_entrance_edge` は変更後の経路の最後の道路(E16 または E13。`route_after[-1]`)、`new_shelter_id` はその入口の避難所(E16 → ShelterA_1、E13 → ShelterA_2)。経路の最後の道路から決め、判断で使った ID とずれていたらエラーで止める。
- 呼ぶ場所:**前方変更(setRoute)が成功したすべての箇所**。
  - 2 経路:分岐前の前方変更、分岐後の正常性の前方変更、§10 の `best_maneuver` での同調の前方変更。
  - 4 経路:分岐前の前方変更、`_execute_route_maneuver_decision` の前方変更(正常性・同調の両方)。
- false のときは今のコードの経路を一切変えない(分岐前の Agent.target_shelter の更新も今のまま)。
- 判断ログ(`post_x`、`pre_x`、`post_x_majority`)に、変更後の `veh_target` と `veh_entrance_edge` を足す。

### 12.4 影響を受ける処理(参考)
- 坂道の速度制御(主な影響)。
- 避難所からの受信(目的の入口から 200 m 以内):変更後は新しい入口の近くで受け取れる。
- 到着の記録先(どちらの入口の表に入るか):2 つの表は台数で重み付けして合算するので、経路別平均への影響は小さい。

### 12.5 確認
1. `fix_forward_target_update = false`(既定)で 70b1e04 の出力と完全一致(§4.2 と同じ 2 条件)。
2. 12.1 と同じ 1 回の比較を、新しいフラグ一式(own_recent、best_maneuver、paper_xyz)で再現し、true のとき:
   - E150・E12 を通る車で速度制御なしが 0 台(runner に `log_sections` 相当の一時ログを入れて数える)
   - 前方変更した車の Agent と VehicleInfo の入口が、変更後の経路の終点と一致(全件)
3. e2e_check に追加:true の版で、到着した全車について「到着した入口」と「VehicleInfo の目的の入口」が一致すること。
4. §5 の 2b(80 回)で、条件ごとに DTN − V2V only の完了時刻・平均到着の差(95% CI)を false / true で並べて報告する。

### 12.6 実験への反映
- 感度実験(§5 の 2)・本実験(§5 の 3)・通信なしの基準線(§5 の 5)は `fix_forward_target_update = true` で回す。§5 の 2b で false との比較を行う。

### 12.7 あわせて原稿に関わる点
- 実装の坂道の速度は、式 (4) の v_gap に、半径 50 m の密度による係数(0.4〜1.0、`density_to_coeff`)を掛け、前の指令値との平滑化(α = 0.5、`smooth_speed_command`)をしてから `slowDown` で与えている。原稿 Table 2 にはない。原稿に追記するか、実装から外すかは要決定(§7)。外す場合はフラグを足して同じ再実行に入れる。
- 坂道の速度制御が避難完了の速さを左右する(E150 の通過 中央値 142 s)。5.2 節の説明と結果の考察で触れる。

---

## 13. 実装の記録(12/10、クラウドの SUMO 1.20 で確認)

### 13.1 入れたもの
| 指示書 | フラグ(既定 = 元の動作) | 主な場所 |
|---|---|---|
| §1〜§8 T_cur | `tcur_speed_mode`("edge_last_step")、`tcur_speed_window_s`(60)、`tcur_speed_min_history_s`(10)、`tcur_min_speed`(1.8) | routing.py `OwnSpeedTracker` / `update_own_speed_tracker` / `get_own_recent_speed`、`_estimate_current_route_time`。runner の `control_vehicles` の先頭で記録 |
| **13.3(追加)** | `tcur_speed_since_x`(false) | 窓の始まりを「X を過ぎて最初に分岐後の道路に入った時刻」より前にしない |
| **13.5(追加)** | `tcur_speed_since_signal`(false) | 窓の始まりを「最後に信号交差点を通過した時刻」より前にしない(X・Y・Z すべて) |
| §9 記録・案 B | `majority_require_positive_gain`(false。`best_maneuver` が前提、違えばエラー) | `RouteManeuverDecision.approved`、判断ログ `majority_draw` と `post_x_majority` の追加項目 |
| §10 | `majority_follow_mode`("legacy_uturn") | 1-1-2 runner `_execute_majority_best_maneuver`。4 経路は値を [RUN_CONFIG] に出すだけ |
| §11 | `tls_layout`("original")、`tls_green_s`(35)、`tls_yellow_s`(8。整数のみ) | tools/make_paper_tls_net.py → `*_paper_tls.net.xml` / `tls_paper.add.xml` / `*_paper_tls.sumocfg`。実行時に evacsim/sim/paper_tls.py が秒数を設定し、信号が X・Y・Z だけか確かめる |
| §12 B4 | `fix_forward_target_update`(false) | routing.py `update_target_after_forward_change`(経路の終点 E16/E13 から決め、判断の ID とずれたら止める)。両 runner の前方変更の成功箇所すべて |
| ツール | `--nodelist` / `--exclude` / `--sbatch-extra=...` | run_experiment.py(配列ジョブに付ける。集計ジョブには --exclude と --sbatch-extra だけ) |

- 判断ログの post_x / post_x_majority に `remaining_distance`、`v_used`、`v_source`(edge_last_step / own_recent / floor / own_recent_short_history / free_flow)、`v_window`、`v_edge`、`maneuver`、`best_shelter`、`best_edge`、`veh_target`、`t_best` を足した。
- 4 経路の runner にも判断ログ(log_decisions)を入れた(post_x・post_x_majority・majority_draw、12/10 に pre_x・pre_x_no_info も追加)。
- 信号の青の文字:優先の動き(信号を外したときの state が O/M)は G、譲る動き(右折・U ターン)は g。青の流入が 1 本だけの現示はすべて G。
- 4 経路の runner は元は legacy 通信だけだったが、12/10 に round 単位の通信を移植した(§13.6)。

### 13.2 確認の結果
1. 単体テスト 8 件(速度の窓・記録不足・停止・窓の切り詰め・フラグの検査・入口の更新)すべて通過(`PYTHONPATH=code python3 -m pytest tools/tests -q`)。
2. **後方互換**:2 経路、μθ=150・P=0.10、DTN、W=300、9 m/s、シード 1、log_decisions・log_information あり。元のコードと新しいコード(新フラグはすべて既定)で raw.json が完全一致、tripinfo.xml は先頭のパス以外一致、information.jsonl.gz 一致、decisions.jsonl.gz は既存の 18,655 行が全項目一致(新しい行 majority_draw 79・post_x_majority 8 が増えただけ)。
3. 信号:両構成で信号は X・Y・Z の 3 つだけ。各流入で 1 周期 = 青 35・黄 8・赤 43(周期 86 s)、黄 7 にすると 35/7/42(周期 84)。外した交差点で経路上の動きはすべて優先。元の X の program "0" が net に残るので「tl-index 3 に青がない」の警告は出続けるが、動いているのは "paper"。
4. 1 回ずつの動作確認(2 経路、上と同じ条件、DTN、シード 1):

| 版 | 完了 | 平均到着 | 分岐前の変更 | 分岐後の承認 | 同調の成功 |
|---|---|---|---|---|---|
| 新フラグなし | 2,626 | 1,563 | 91 | 10 | 8 |
| 信号・同調・B4 だけ(T_cur は元) | 2,658 | 1,627 | 92 | 11 | 9 |
| + T_cur 自車 60 s(窓に X より前を含む) | **3,516** | **1,843** | 43 | **152**(E43 で 128、E22 で 21) | 12 |
| + T_cur 自車 60 s(窓は X を過ぎてから) | 2,633 | 1,636 | 84 | 6 | 15 |

   4 経路(legacy 通信、全フラグ、窓に X より前を含む):400 台到着、完了 3,003 s。分岐後の承認 76 のうち E43 の U ターン 43。同調 84(前方変更 81)。

   4 経路(legacy 通信、シード 1)の追加確認:

| 版 | 完了 | 平均到着 | 分岐後の承認(内訳) | 同調の成功(前方 / U ターン) |
|---|---|---|---|---|
| 新フラグなし | 2,946 | 1,640 | 54(E41 前方 45 ほか) | 69(62 / 7) |
| 信号・B4(T_cur は元) | 2,877 | 1,663 | 41(前方 40) | 79(72 / 7) |
| + T_cur 自車 60 s(窓に X より前を含む) | 3,003 | 1,676 | 76(**E43 の U ターン 43**) | 84(81 / 3) |
| + T_cur 自車 60 s(窓は X を過ぎてから) | 2,826 | 1,659 | 38(すべて前方) | 95(95 / 0) |

### 13.3 見つかったこと:X の信号待ちが T_cur に入る(要決定 → 既定の実験は「X を過ぎてから」にした)
- §2 のとおり窓を「過去 60 s」にすると、X の手前(E20)で信号待ち・渋滞していた時間が窓に入る。X を青で抜けた直後(E43・E22、その道路は 7 m/s 前後で流れている)でも過去 60 s の平均は 1.8 m/s の下限に張り付き、T_cur = 残り 1,500 m ÷ 1.8 ≒ 850 s と見積もる。U ターンの見積もり(X へ戻ってもう一方の経路)は 440 s 程度なので、θ を超えて X 直後で U ターンする車が 1 回で 150 台前後になる。
- 運転者は今走っている道路が流れていれば引き返さないはずで、これは「分岐後の経路で自分が経験した速さ」というモデルの意図と違う。そのため `tcur_speed_since_x = true`(窓の始まりを X を過ぎた時刻より前にしない。X を過ぎて 10 s 未満は自由流)を追加し、v2 の実験定義(E4h_heatmap_v2・E4h_ext_v2・E2_none_v2・E5t・E5b・E2E)はすべて true にした。
- E5t に、N = 60 s で窓に X より前を含む版(`*_n060_all`、80 回)を足し、両者を比べられるようにした(E5t は 320 回)。
- 原稿 3.3 節の書き方の案:「T_cur は、残りの距離を、分岐後の経路で自車が直近 N 秒(N = 60 s)に走った平均速度で割って求める。分岐を過ぎて 10 s 未満なら自由流速度を使う」。
- 元に戻すとき:各 toml の `tcur_speed_since_x = true` を消す(または投入時に `--set tcur_speed_since_x=false`)。

### 13.5 信号を過ぎるたびに窓を切る(12/10 追加、v2 の実験定義はすべて on)
- 13.3 の `tcur_speed_since_x` は X だけが対象で、Y・Z の信号待ちは窓に残っていた。Y を過ぎた E14、Z を過ぎた E19 などで、道路は 6 m/s 超で流れているのに自車の速度が 2.5 m/s 以下で見積もる判断が、2 経路で 110 件、4 経路で 358 件あった。
- `tcur_speed_since_signal`(既定 false)を追加:信号が制御する流入 edge から出た時刻(= 信号交差点を通過した時刻)を車ごとに記録し、窓の始まりをそれより前にしない。通過後 10 s 未満は自由流。原稿・net の信号(paper_xyz では X・Y・Z)すべてに効く。
- 確認(シード 1、全フラグ):

| 構成 | 版 | 完了 | 平均到着 | 分岐後の承認 | 「流れているのに遅い」判断 |
|---|---|---|---|---|---|
| 2 経路 | 窓に X より前を含む | 3,516 | 1,843 | 152 | 236 |
| 2 経路 | X 以降 | 2,633 | 1,636 | 6 | 110(E14 93、E19 12) |
| 2 経路 | **信号ごとに切る** | 2,624 | 1,631 | 5 | **8** |
| 4 経路 | X 以降 | 2,826 | 1,659 | 38 | 358(E14 188、E41 140) |
| 4 経路 | **信号ごとに切る** | 2,826 | 1,659 | 38 | **171**(E41 140、E42 24) |

- 4 経路で残る E41・E42 は、Y の手前の待ち行列(Y を過ぎる前)で遅かった車。待ち行列はまだその車の経路の先にあるので、窓に入れたままでよいと判断した。
- 原稿 3.3 節の案:「T_cur は、残りの距離を、自車が直近 N 秒(N = 60 s)に走った平均速度で割って求める。ただし窓は最後に信号交差点を通過した時刻以降に限り、通過して 10 s 未満なら自由流速度を使う(直前の信号での停止を、その先の経路の混雑と取り違えないため)」。

### 13.6 4 経路への round 単位の通信の移植(12/10)
- 1-1-4 の runner に 1-1-2 と同じ round 単位の通信(`process_communication_round`、伝達の記録 `log_information`)を移した。`supported_modes` の制限を外し、legacy のときはコードの経路を変えない。分岐前の判断ログ(pre_x / pre_x_no_info)も 1-1-2 と同じ形で出すようにした。
- 確認(4 経路、μθ=150・P=0.10、シード 1、v2 の修正一式):
  - legacy:移植の前後で raw.json が完全一致。判断ログは pre_x 系の行が増えただけで、ほかの行は全件一致。
  - V2V only と DTN:どちらも 400 台到着、完了 2,834 s・平均到着 1,677 s で**同じ値**。経路変更の数と内訳も同じ(情報による 34、同調 103、すべて前方変更)。
- 理由:4 経路では分岐後に前方変更で逃げられるので U ターンがほぼ起きず、X の手前(E0/E1/E20)へ情報を運ぶ車がいない。分岐前で経路情報を持つ車は両方式とも 0 台(2 経路の DTN では E0・E1 で 2,500 台・ラウンド程度が持っている)。情報を持つ車は E26・E7 より先(避難所側)だけで、DTN が多く運んだ分も E7・E26 で 1 割弱にとどまり、判断を変えるほどではなかった。
- 原稿・回答書への含意:2 経路での DTN の利点は「U ターンした車が情報を X の手前へ運ぶ」ことに依存している。4 経路で同じ差が出るかは 1 回では言えないが、構造上は差が小さい見込み。E4r で確かめる。
- 実験定義:`experiments/E4r_4route.toml`(35 条件を定義、`--conditions` で選ぶ)、`experiments/e2e/E2E_rev1210_4r.toml`(legacy 2 版 + V2V only・DTN、8 回)。

### 13.4 同調で従った判断の短縮時間(R2-2 の材料)
- 上の 6 回分の記録では、同調で従った判断の短縮時間(T_cur − 選んだ候補)の中央値は約 −280 s、**短縮 ≤ 0 の割合は約 92%**。同調で従う車の大半は、自分の見積もりでは損な U ターンをしている。案 A で説明するか案 B(`majority_require_positive_gain`)にするかは、E5t の記録(analyze_decisions.py の「同調と分岐後の判断」の表)で 12/11 に決める。
