# ZSN2027 シミュレーション

DICOMO2026 の津波避難シミュレーション（`scenarios/dicomo2026`、発表済みで凍結）の不備を直し、
ZSN2027 の結果を計算し直すための自己完結した実装。元の `evacsim` は読み込まない。

- 出所と copy 元 commit: [CODE_ORIGIN.md](CODE_ORIGIN.md)
- DICOMO2026 からの変更点（原稿に書くもの）: [CHANGES_FROM_DICOMO2026.md](CHANGES_FROM_DICOMO2026.md)
- 今の仕様（v5）: [SPEC_v5_penetration.md](SPEC_v5_penetration.md)。v5 より前の動作は `configs/base_20270101-1400_v5keys.toml`
- Phase 0 の再確認の記録: [phase0/PHASE0_REPORT.md](phase0/PHASE0_REPORT.md)

## 構成

```
code/run_zsn2027.py     1 run の入口（PYTHONHASHSEED=0 と SUMO_HOME を設定して zsn2027sim.runner を呼ぶ）
code/zsn2027sim/        evacsim から copy して直した package ＋ config / seeds / diagnostics / provenance / runner
configs/base.toml       全 parameter（未知の key はエラー）
data/                   地図・需要（dicomo2026 の地図と、逆走用の車線を整えた地図 v2 = 既定。需要 file は commit b527323 の内容）
data/net_v2/            地図 v2 の変更点（tools/build_net_v2.sh で作り直せる）
experiments/            計算機での実験定義（v5: pilot_demand_v5 150 run、main_v5 1,300 run、heatmap_v5 7,350 run、calib_va_v5 250 run、sensitivity_v5 2,700 run。smoke.toml = 動作確認 12 run。main.toml などは v5 より前の定義）
tests/                  回帰 test（pytest）
tools/                  再現性の確認など
results/                出力（既定: results/<run.name>/seed_<seed>/）
phase0/                 Phase 0 の記録（作業前の git status、凍結 test の基準）
```

## 実行（repository root から）

実行用 Python は `scenarios/IJDRR/ishinomaki/.venv/bin/python`（3.11.9、numpy）。SUMO は既定で repository の `sumo/`（1.20.0）。

```bash
PY=scenarios/IJDRR/ishinomaki/.venv/bin/python

# 1 run（システム有、R=0.5、seed 1）
$PY scenarios/zsn2027/code/run_zsn2027.py --config scenarios/zsn2027/configs/base.toml --seed 1

# 条件の上書き（例: システム無、R=0.9、U の平均 200）
$PY scenarios/zsn2027/code/run_zsn2027.py --config scenarios/zsn2027/configs/base.toml --seed 1 \
  --set condition.v2v_capable_rate=0.0 --set condition.active_rate=0.9 \
  --set attributes.active.U.mean=200.0 --set attributes.cautious.U.mean=200.0 \
  --output-dir scenarios/zsn2027/results/example

# 同じ seed の 2 run の一致を確認
$PY scenarios/zsn2027/tools/check_reproducibility.py RUN_DIR_A RUN_DIR_B

# test（SUMO を起動する 2 件は ZSN_SKIP_SLOW=1 で飛ばせる）
PYTHONDONTWRITEBYTECODE=1 $PY -m pytest -p no:cacheprovider scenarios/zsn2027/tests
```

1 run（3,500 s、400 台）は手元の Mac で約 12 秒（libsumo）。TraCI（socket）だと約 3.6 分。

**SUMO の接続方式**: headless の既定は libsumo（SUMO を Python から直接呼ぶ。結果は TraCI と完全に一致することを
`tests/test_zsn_backend.py` で確認）。GUI で動作を確かめるときは `--gui`（TraCI ＋ sumo-gui）を使う:

```bash
# GUI での動作確認（user test）。sumo-gui が開き、同じ seed なら headless と同じ結果になる
$PY scenarios/zsn2027/code/run_zsn2027.py --config scenarios/zsn2027/configs/base.toml --seed 1 --gui \
  --output-dir scenarios/zsn2027/results/gui_check
```

headless でも TraCI で動かすときは `--backend traci`。

通信方式は `--set condition.communication_mode="none"`（または `"v2v_only"`、`"v2v_dtn"`）で切り替える。
jip_rev から移植したコードの確認: `$PY scenarios/zsn2027/tools/port_jip_rev.py --check`、候補の確認: `tools/probe_candidates.py`。

## 研究室の server（Docker）

ZSN2027 専用の image（`docker/Dockerfile`。Python 3.11.9、SUMO 1.20.0 ＋ libsumo、numpy 2.1.3。Mac の開発環境と同じ版）を使う。
`scenarios/zsn2027` は image に入れず、container に mount する（コードを変えても image を作り直す必要はない）。
実験（Slurm）の投入は `RUN_ON_SERVER.md`（`tools/run_experiment.py --docker zsn2027-sumo:1.20.0`）。

```bash
# 1 回だけ（repository root で。SUMO の build に 10〜20 分）
docker build -t zsn2027-sumo:1.20.0 scenarios/zsn2027/docker

# 1 run（引数は run_zsn2027.py と同じ。出力先は scenarios/zsn2027/results/ の下）
scenarios/zsn2027/tools/docker_run.sh --config scenarios/zsn2027/configs/base.toml --seed 1 \
  --output-dir scenarios/zsn2027/results/docker_check/seed_1
```

- container の中では SUMO_HOME=/opt/sumo-1.20.0 の libsumo を使う（repository の `sumo/` は image にない）。
- image には git がないので、host の commit と `scenarios/zsn2027` の未 commit 状態を環境変数で渡し、`run_config.json` に記録する。
- container は呼び出した user の uid/gid で動く（結果 file の所有者がその user になる）。
- 旧版の手順にあった `docker/Dockerfile.ijdr` の image は使わない（commit されている版には numpy がなく、作業ツリーの版は commit されていない file を必要とする）。

## 出力（1 run の directory）

| file | 内容 |
|---|---|
| `run_config.json` | seed と各乱数 stream の seed、解決済みの全 config、`--set`、SUMO の command、git commit と `scenarios/zsn2027` の未 commit 状態、code の hash、入力 file の sha256、Python・numpy・SUMO の版、PYTHONHASHSEED |
| `summary.json` | 通信方式、生成・到着（車／徒歩）・未到着の運転者数、経路変更の内訳、情報の取得数、通信の統計、U ターン車両の挿入待ち、行動の件数、teleport 数、避難地ごとの到着数（車／徒歩）、走行中に観測した vType・最大速度・車長、捕まえた TraCI 例外の件数、読み込んだ module |
| `arrivals.csv` | 到着ごとの SUMO ID・運転者番号・手段・到着時刻 |
| `agents.csv` | 運転者ごとの型・乱数・θ・w・U・D（初期値） |
| `abandonment.csv` | 乗り捨てごとの運転者・時刻・位置・残りの徒歩距離・車両を取り除いた時刻（B20） |
| `route_changes.csv` | 経路変更の試行ごと（成功・失敗、理由 motivation / shelter_full、前方 / U ターン、短縮時間、前後の経路） |
| `vehicles.csv` | 運転者ごとの出発予定・実際の出発・到着・手段・避難地・所要時間・渋滞継続時間・行動・情報の取得時刻・最大の連続停止時間（A13・A14） |
| `information_timeseries.csv` | 10 s ごとの情報の保持台数・割合・情報源からの最大距離、運転者の取得数（D13-2） |
| `information_receipts.csv` | 運転者ごと・情報ごとの最初の受信時刻・遅れ・hop 数（D13-2） |
| `run.log` | 1 run の標準出力（`tools/run_batch.py` で実行したとき） |
| `tripinfo.xml` | SUMO の tripinfo |
| `zsn2027_vtypes.add.xml` | config から作った vType |


## 集計・検証・まとめて実行

```bash
# 1 条件を複数 seed で並列実行（中断しても同じ command で続きから。--docker で server の image を使う）
$PY scenarios/zsn2027/tools/run_batch.py --name main/dtn_R0.5 --seeds 1-50 --jobs 8 --set condition.active_rate=0.5

# 条件ごとの集計（所要時間の CDF を run ごとに求めて平均し 95% 信頼区間、指標の平均と信頼区間）
$PY scenarios/zsn2027/tools/aggregate.py --out OUT --group "dtn_R0.5=scenarios/zsn2027/results/main/dtn_R0.5/seed_*"

# 行動（経路変更・強制 U ターン・乗り捨て・逆走）の時間ごと・場所ごと・run ごとの分布（CSV と図。計算機の集計では CSV だけ）
$PY scenarios/zsn2027/tools/action_distribution.py --out OUT --group "none=scenarios/zsn2027/runs/<実験ID>/out/<条件>/seed_*"

# 検証の項目（運転者の保存、通信なし、収容率、情報の取得、属性の抽選、vType）
$PY scenarios/zsn2027/tools/verify_runs.py --out OUT/verification.md RUN_DIR ...
```

## 進捗

| Phase | 内容 | 状態 |
|---|---|---|
| 0 | 不備の再確認と記録 | 完了 |
| 1 | フォルダ作成、実行できる状態、再現性（A15, B1–B5, B22–B24） | 完了 |
| 2 | 行動モデル（A1, A6–A8, A16, A17, B17, B18, B20, C1, D2, D3, D14, D15, Q2, N3） | 完了（判断待ちの点あり） |
| 3 | 情報伝達と経路判断（jip_rev の移植、A2–A5, A9–A12, B6–B16, B19, B21） | 完了（判断待ちの点あり） |
| 4 | 出力・集計・検証（A13, A14, C2, D8, D13-2）、再調整の案 | 完了（再調整は承認待ち。逆走の衝突の問題あり） |
| 5 | 本番 run の準備 | 未着手 |

## 計算機での実行（Phase 5）

`RUN_ON_SERVER.md` を参照。`tools/run_experiment.py` が凍結・投入・集計・メールまで行う。
