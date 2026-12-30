# 計算機（Slurm）での実行手順: ZSN2027

ZSN2027 に必要なものは、すべて `scenarios/zsn2027/` にある（地図・需要・config・コード・道具）。
ほかの directory（`evacsim/`、`scenarios/dicomo2026/` など）は読み込まない。
実行するコードは、投入時に `scenarios/zsn2027/runs/<実験ID>/frozen/` に凍結する。投入後にファイルを変えても、実行中のジョブには影響しない。

必要なもの: Python 3.9 以上（3.11 推奨。3.10 以下は `tomli` が必要）、numpy、SUMO 1.20（libsumo があれば速い）。

## 1. 取り込み

著者が Mac で `scenarios/zsn2027/` を commit・push したあと、計算機で:
```bash
cd ~/vehicle-assistant-system
git pull                                    # または git fetch + 必要なブランチを checkout
ls scenarios/zsn2027/experiments            # main.toml・smoke.toml があること
```
`results/`・`runs/` は `.gitignore` で git に入らない（計算機で作られる）。

## 2. 環境の確認（初回）

```bash
python3 --version
python3 -c "import numpy; print('numpy ok')"
sumo --version | head -1                    # 1.20 系
echo "$SUMO_HOME"                           # 空でも、sumo が PATH にあればその場所から探す
python3 -c "import os,sys; sys.path.append(os.path.join(os.environ.get('SUMO_HOME',''),'tools')); import libsumo; print('libsumo ok')"
```
- libsumo が読み込めない場合: 実験定義（`experiments/*.toml`）の `backend = "libsumo"` を `"traci"` にする（約 18 倍遅い。2,100 run で 56 並列 2〜2.5 時間）。
- 別の Python を使う場合: `export ZSN_PYTHON=/path/to/python`。
- 投入のときにも同じ確認を自動で行い、読み込めなければ投入しない（`--skip-preflight` で飛ばせる）。

## 3. メールの設定（初回。JIP 改訂版と同じ）

```bash
ls -l ~/.config/evac-mail/gmail.ini         # 権限 600。[smtp] に user / app_password / to
```
宛先を一時的に変えるだけなら `export EVAC_MAIL_TO=<宛先>`。アドレスとパスワードはリポジトリに入れない。
設定ファイルがなければメールは送らず、集計ジョブの log（`runs/<実験ID>/slurm/finalize_*.out`）に本文を出す。

## 4. 動作確認（12 run、数分）

```bash
cd ~/vehicle-assistant-system
python3 scenarios/zsn2027/tools/run_experiment.py scenarios/zsn2027/experiments/smoke.toml --print-only   # 投入しないで確認
python3 scenarios/zsn2027/tools/run_experiment.py scenarios/zsn2027/experiments/smoke.toml               # 投入
```
- 信号あり・なし × 通信方式 3 × R = 0.5 × seed 901〜902（本実験の seed とは別）。
- 終わるとメール `[zsn2027] <実験ID>_smoke SUCCESS` が届き、本文に条件ごとの指標と検証の結果（FAIL 0）が入る。
- 進み具合: `python3 scenarios/zsn2027/tools/experiment_status.py scenarios/zsn2027/runs/<実験ID>`、`squeue -u $USER`。
- 取り消し: 投入時に表示される番号を `scancel`。

## 5. 本実験（2,100 run）

**再調整（D12）の値が承認され、`configs/base.toml` に入ってから投入する。**
```bash
python3 scenarios/zsn2027/tools/run_experiment.py scenarios/zsn2027/experiments/main.toml --print-only
python3 scenarios/zsn2027/tools/run_experiment.py scenarios/zsn2027/experiments/main.toml --max-parallel 56
```
- 42 条件（信号あり・なし × 通信方式 3 × 運転者の構成 7）× seed 1〜50。
- 計算機の MaxArraySize（1001）に合わせ、1,000 タスクごとの配列 3 本と、全部が終わったあとの集計ジョブ 1 本が入る。
- 目安: libsumo で 1 run 約 10〜15 s → 56 並列で 10 分前後。traci なら 2〜2.5 時間。
- 結果は約 1 GB（1 run 約 0.5 MB）。`df -h ~` で空きを確認。

主な option:

| option | 意味 | 既定 |
|---|---|---|
| `--partition` | Slurm の partition（環境変数 `ZSN_PARTITION` でも可） | ubuntu |
| `--max-parallel` | 配列ごとの同時実行数 | 32 |
| `--mem` / `--time` | 1 タスクのメモリ・上限時間 | 2G / 00:30:00 |
| `--exclude` | 使わないノード | なし |
| `--seeds` / `--conditions` | seed・条件を絞る（例: `--seeds 1-2 --conditions tls_dtn_R0.5`） | 全部 |
| `--ref` | 凍結する git の commit（例: `origin/main`）。なければ作業ツリーから copy | なし |
| `--container` | apptainer の image（.sif）。各タスクを `apptainer exec` で回す | なし |
| `--name` | 実験の名前（同じ分に同じ名前だと止まる） | 実験定義の name |

## 6. 置き場所

| 場所 | 中身 |
|---|---|
| `runs/<実験ID>/final/` | `summary.md`（メールの本文）、`metrics.csv`、`cdf_travel_time.csv`、`cdf_arrival_time.csv`、`conditions.json`、`verification.md`、`status.json` |
| `runs/<実験ID>/out/<条件>/seed_<seed>/` | 1 run の出力（`run_config.json`・`summary.json`・`vehicles.csv` など）、`run.log`、`status.txt` |
| `runs/<実験ID>/frozen/` | 実行に使ったコード（凍結した時点の commit は `manifest.json` と各 `run_config.json` に記録） |
| `runs/<実験ID>/slurm/` | sbatch の script と Slurm の log |

## 7. 失敗したとき

- メールの件名が `INCOMPLETE` / `FAILED` なら、本文に失敗したタスクの `run.log` の末尾が出る。
- 集計だけやり直す: `python3 scenarios/zsn2027/runs/<実験ID>/frozen/scenarios/zsn2027/tools/finalize_experiment.py scenarios/zsn2027/runs/<実験ID> --dry-run-mail`
- 一部のタスクだけやり直す: そのタスクの `out/<条件>/seed_<seed>/` を消してから
  `python3 scenarios/zsn2027/runs/<実験ID>/frozen/scenarios/zsn2027/tools/run_task.py scenarios/zsn2027/runs/<実験ID> <タスク番号>`
  （タスク番号は `tasks.tsv` の 1 列目）。終わったら集計をやり直す。

## 8. 手元（Mac）で同じ流れを確かめる

```bash
SUMO_HOME=$(pwd)/sumo ZSN_USE_CURRENT_PYTHON=1 scenarios/IJDRR/ishinomaki/.venv/bin/python \
  scenarios/zsn2027/tools/run_experiment.py scenarios/zsn2027/experiments/smoke.toml --local --jobs 7 --dry-run-mail
```
`--local` は Slurm を使わずに同じタスクを並列に回し、集計まで行う（メールは `--dry-run-mail` で送らない）。
