# 計算機（Slurm）での実行手順: ZSN2027

ZSN2027 に必要なものは、すべて `scenarios/zsn2027/` にある（地図・需要・config・コード・道具）。
ほかの directory（`evacsim/`、`scenarios/dicomo2026/` など）は読み込まない。
実行するコードは、投入時に `scenarios/zsn2027/runs/<実験ID>/frozen/` に凍結する。投入後にファイルを変えても、実行中のジョブには影響しない。

**Docker で回す。** 計算機の SUMO（1.23 の開発版、libsumo なし）は使わない。
開発・テスト・再調整に使った版（Python 3.11.9、SUMO 1.20.0 + libsumo、numpy 2.1.3）を image にそろえる
（`scenarios/zsn2027/docker/Dockerfile`）。コードは image に入れず、repository を同じ path で mount する。
login node の Python（3.9 以上。3.10 以下は `tomli` が必要）は投入するだけで、計算には使わない。

## 1. 取り込み

著者が Mac で `scenarios/zsn2027/` を commit・push したあと、計算機で:
```bash
cd ~/vehicle-assistant-system
git pull --no-edit                          # エディタを開かずにマージする
ls scenarios/zsn2027/tools/build_docker_image.sh   # あること
```
`results/`・`runs/`・`docker/*.tar` は `.gitignore` で git に入らない（計算機で作られる）。

## 2. image の build（初回だけ。計算 node の上で）

計算機の構成（2026-12-31 に確認）:

| node | docker | 使う |
|---|---|---|
| login node（hendel） | daemon に接続できない | 使わない（投入だけ） |
| chopin（24 CPU） | `/usr/bin/docker` 26.0.2。NFS の home を mount して自分の uid で書ける | ○ |
| paganini（32 CPU） | `/snap/bin/docker` 29.10.0（snap 版。PATH にないので script が足す）。同上 | ○ |
| elgar（32 CPU） | `/usr/bin/docker`。起動時に `docker.socket` が `Failed to resolve group docker` で失敗していた（12-16 から）。2026-12-31 に socket を作り直して使えるようにした（image の指紋も一致）。**elgar を再起動すると再発しうる**（管理者に連絡済みかを確認） | ○（再起動後は要確認） |
| bach・wagner（CentOS 7。wagner 14 CPU） | elgar と同じ原因（起動時に `docker.socket` が失敗）。2027-01-01 に socket を作り直して使えるようにした（image の指紋・SUMO 1.20.0・NFS への書き込みを確認）。**再起動すると再発しうる** | ○（再起動後は要確認） |

docker の確認（各 node で）: `ls -ln /var/run/docker.sock` が `0 1001` なら使える。`0 0` なら起動時の失敗が残っているので、その node で `sudo systemctl restart docker.socket`（管理者の了解をとって）。

login node では docker を使えないので、build は sbatch で chopin に投げる（10〜20 分）:
```bash
cd ~/vehicle-assistant-system
sbatch -p ubuntu -w chopin scenarios/zsn2027/tools/build_docker_image.sh
squeue -u $USER                                            # 消えたら終わり
tail -5 scenarios/zsn2027/docker/build_*.out              # SUMO 1.20.0、libsumo 1.20.0、numpy 2.1.3、fingerprint、OK
```
`scenarios/zsn2027/docker/` に `zsn2027-sumo-1.20.0.tar`（image）と `.tar.fingerprint`（image の中身の指紋）ができる。
paganini は、実験の最初のタスクでこの tar を読み込む（同じ node では 1 回だけ）。
各タスクは、node の image の指紋が投入時と一致するかを確かめ、違えば失敗する（別の image で回った run が混ざらない）。
Dockerfile を変えたら、build し直してから投入する。

## 3. メールの設定（初回。JIP 改訂版と同じ）

```bash
ls -l ~/.config/evac-mail/gmail.ini         # 権限 600。[smtp] に user / app_password / to
```
集計ジョブは、この directory を container に読み取り専用で mount して送る。
宛先を一時的に変えるだけなら `export EVAC_MAIL_TO=<宛先>`。アドレスとパスワードはリポジトリに入れない。
設定ファイルがなければメールは送らず、集計ジョブの log（`runs/<実験ID>/slurm/finalize_*.out`）に本文を出す。

## 4. 動作確認（12 run、数分）

login node の Python が 3.10 なので、投入の script のために `tomli` を入れておく（初回だけ）:
```bash
python3 -m pip install --user tomli
```

```bash
cd ~/vehicle-assistant-system
D="--docker zsn2027-sumo:1.20.0 --docker-tar scenarios/zsn2027/docker/zsn2027-sumo-1.20.0.tar --partition basic"
python3 scenarios/zsn2027/tools/run_experiment.py scenarios/zsn2027/experiments/smoke.toml $D --print-only   # 投入しないで確認
python3 scenarios/zsn2027/tools/run_experiment.py scenarios/zsn2027/experiments/smoke.toml $D               # 投入
```
- `--print-only` では `docker: zsn2027-sumo:1.20.0（指紋 sumo1.20.0-…）` と、sbatch のコマンド（`--exclude=elgar`）が表示される。
- 信号あり・なし × 通信方式 3 × R = 0.5 × seed 901〜902（本実験の seed とは別）。
- 終わるとメール `[zsn2027] <実験ID>_smoke SUCCESS` が届き、本文に条件ごとの指標と検証の結果（FAIL 0）が入る。
- 進み具合: `python3 scenarios/zsn2027/tools/experiment_status.py scenarios/zsn2027/runs/<実験ID>`、`squeue -u $USER`。
- 取り消し: 投入時に表示される番号を `scancel`。
- タスクが exit 3 で失敗したら、その node の image が違う（または読み込めない）。`runs/<実験ID>/slurm/task_*.out` に指紋が出る。

### Docker を使わない場合

login node と計算 node の Python で SUMO 1.20.0 の libsumo を読み込めるなら、`--docker` を付けずに投入できる
（`SUMO_HOME`・`ZSN_PYTHON` は投入時の値が sbatch の script に入る）。投入時に同じ確認をし、読み込めなければ投入しない。
libsumo がなければ実験定義の `backend` を `"traci"` にする（約 18 倍遅い）。**SUMO の版は 1.20.0 にそろえる。**

## 5. 本実験（2,100 run）

再調整 v4（D12、2027-01-01）の値が `configs/base.toml` に入っている（t1・t2 = 733・828、B(t) の表 3,500 s、θ_va = 5450・5950）。
投入の前に `git pull --no-edit` で取り込み、`grep -n -E "^t1|^t2|^table_max|theta_va|known_full" scenarios/zsn2027/configs/base.toml` で値を確かめる。
```bash
D="--docker zsn2027-sumo:1.20.0 --docker-tar scenarios/zsn2027/docker/zsn2027-sumo-1.20.0.tar --partition basic"
python3 scenarios/zsn2027/tools/run_experiment.py scenarios/zsn2027/experiments/main.toml $D --print-only
python3 scenarios/zsn2027/tools/run_experiment.py scenarios/zsn2027/experiments/main.toml $D --max-parallel 200
```
- 42 条件（信号あり・なし × 通信方式 3 × 運転者の構成 7）× seed 1〜50。
- 計算機の MaxArraySize（1001）に合わせ、1,000 タスクごとの配列 3 本と、全部が終わったあとの集計ジョブ 1 本が入る。
- partition basic = bach・chopin・elgar・paganini・wagner の 5 台。`--max-parallel 200` は上限で、実際の同時実行数は空いている CPU の数で決まる。
- 目安: 動作確認で 1 run 平均 24 s（docker の起動を含む）→ 100 並列なら約 10 分。
- 再起動のあとなどで docker が使えない node は、`D` に `--exclude <node>`（例: `--exclude elgar,bach`）を足す。使えない node に当たったタスクは exit 3 で失敗する。
- 結果は約 1 GB（1 run 約 0.5 MB）。`df -h ~` で空きを確認。

## 5a. 感度分析 v2（7,050 run。2027-01-01 からはこちらを使う）

```bash
D="--docker zsn2027-sumo:1.20.0 --docker-tar scenarios/zsn2027/docker/zsn2027-sumo-1.20.0.tar --partition basic"
python3 scenarios/zsn2027/tools/run_experiment.py scenarios/zsn2027/experiments/sensitivity_v2.toml $D --print-only
python3 scenarios/zsn2027/tools/run_experiment.py scenarios/zsn2027/experiments/sensitivity_v2.toml $D --max-parallel 200
```
- 141 条件 × seed 1〜50。配列 8 本と集計 1 本。結果は約 3.5 GB。

## 5b. 感度分析（1,600 run。旧版）

```bash
D="--docker zsn2027-sumo:1.20.0 --docker-tar scenarios/zsn2027/docker/zsn2027-sumo-1.20.0.tar --partition basic"
python3 scenarios/zsn2027/tools/run_experiment.py scenarios/zsn2027/experiments/sensitivity.toml $D --print-only
python3 scenarios/zsn2027/tools/run_experiment.py scenarios/zsn2027/experiments/sensitivity.toml $D --max-parallel 200
```
- 32 条件 × seed 1〜50。基準（信号あり、R = 0.5、再調整後の値）から 1 つの値だけを動かす。値の一覧は `experiments/sensitivity.toml` の冒頭。
- 基準そのものは本実験の `tls_<通信方式>_R0.5` なので、本実験と対にして比べる（同じ seed）。
- 配列 2 本（1,000・600）と集計 1 本。本実験と同時に投入してよい（実験 ID は名前で分かれる）。

主な option:

| option | 意味 | 既定 |
|---|---|---|
| `--partition` | Slurm の partition（環境変数 `ZSN_PARTITION` でも可） | ubuntu |
| `--max-parallel` | 配列ごとの同時実行数 | 32 |
| `--mem` / `--time` | 1 タスクのメモリ・上限時間 | 2G / 00:30:00 |
| `--exclude` | 使わないノード | なし |
| `--seeds` / `--conditions` | seed・条件を絞る（例: `--seeds 1-2 --conditions tls_dtn_R0.5`） | 全部 |
| `--ref` | 凍結する git の commit（例: `origin/main`）。なければ作業ツリーから copy | なし |
| `--docker` | docker の image。各タスクと集計を `docker run` で回す（環境変数 `ZSN_DOCKER_IMAGE` でも可） | なし |
| `--docker-tar` | `tools/build_docker_image.sh` が作った tar（横に `.fingerprint`）。`--docker` には必須 | なし |
| `--docker-run-arg` | `docker run` に足す引数（例: `--docker-run-arg=--userns=keep-id`） | なし |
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
