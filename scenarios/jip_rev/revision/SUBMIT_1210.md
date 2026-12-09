# 12/10 の修正の投入手順(JIP 26-S015f)

`revision/IMPL_TCUR_OWN_SPEED.md` の §1〜§12 を実装した版を、計算機(hendel / Slurm)で回す手順。
実装の記録と確認の結果は `IMPL_TCUR_OWN_SPEED.md` の §13。

## まとめて実行(12/10 夕方まで無人)

Mac で 0 章のコミット・push をしたあと、計算機で次の 4 行だけ実行する。
`tools/run_all_1210.sh` が「確認 → elgar の確認 → E2E → 判定 → 本実験 6 本の投入 → メール」まで進める(1〜4 章を自動で行う)。

```bash
cd ~/vehicle-assistant-system && git fetch origin && git archive origin/jip/revision-26S015f scenarios/jip_rev | tar -x
cd scenarios/jip_rev
nohup bash tools/run_all_1210.sh > run_all_1210.log 2>&1 &
tail -f run_all_1210.log      # 「elgar OK」「E2E の終了を待つ」まで見えたら切断してよい
```
- E2E が不合格なら本実験は投入せずに止まり、「run_all_1210 STOPPED」のメールが届く。
- 合格すると「run_all_1210 SUBMITTED」のメール(実験 ID・elgar の扱い・ノードごとの実行数)。
- ノード(12/10 に計算機の Slurm の設定を確認):全ノードの重みは 1 で同じ、メモリは割り当てに数えない設定(CR_CPU)。
  重みが同じなら Slurm は slurm.conf のノードの順に埋めるので、同時実行数を 32〜48 に絞ると chopin・paganini で収まり、elgar などに回らなかった。
  スクリプトはパーティション basic(bach 20・chopin 24・elgar 32・paganini 32・wagner 14 = 122 コア)の各ノードに確認用のジョブ(sbatch -w)を出し、
  python・sumo・共有ディスクが使えたノードだけを使う(通らないノードは --exclude)。同時実行の上限は通ったノードのコア数の合計。
  11/19 に bach でジョブが起動しなかったことがあるので、毎回確かめる。パーティションは EVAC_PARTITION で変えられる。
  投入順:E5t → E5b → E2w → 通信なし → E4h-ext-v2 → E4h-heatmap-v2(先に投入したものが先に走る)。
  srun -w elgar はジョブの割り当てまでは進むがステップの起動で止まった(elgar からログインノードへの接続の問題とみられる)。sbatch のジョブには影響しない。

## 0. Mac:コミットと push

```bash
cd ~/vehicle-assistant-system-rev
git status --short scenarios/jip_rev          # 下の「変えたファイル」だけが出ること
git add scenarios/jip_rev ':!scenarios/jip_rev/revision/_tmp'   # _tmp(作業用の圧縮ファイル)は入れない
git commit -m "jip_rev: T_cur own speed, majority best_maneuver, paper TLS (X/Y/Z), B4 target update, sbatch node options

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
Claude-Session: https://claude.ai/code/session_01C7mgjKebDUCAHGjsfAoLZb"
git push origin HEAD:jip/revision-26S015f
```

変えたファイル:
- code/evacsim/sim/revision_options.py(フラグ 11 個)、routing.py(自車速度・案 B・入口の更新・ログ項目)、paper_tls.py(新規)
- code/scenarios/JIP/1-1-2/simulation/runner_simulator.py、1-1-4/simulation/runner_simulator.py
- code/scenarios/JIP/1-1-2/data/、1-1-4/data/ に生成物(`*_paper_tls.net.xml`、`*_paper_tls.sumocfg`、`tls_paper.add.xml`)
- tools/run_all_1210.sh(新規、まとめて実行)、tools/make_paper_tls_net.py(新規)、tools/tests/test_revision_1210.py(新規)、run_experiment.py(ノード指定)、
  e2e_preflight.py、e2e_check.py、analyze_decisions.py
- experiments/E5t_tcur.toml、E5b_b4.toml、E4h_heatmap_v2.toml、E4h_ext_v2.toml、E2_none_v2.toml、
  e2e/E2E_rev1210.toml、e2e/E2E_rev1210_4r.toml(すべて新規。v1 の toml は変えていない)

## 1. 計算機:取り込みと確認

```bash
cd ~/vehicle-assistant-system
git fetch origin && git archive origin/jip/revision-26S015f scenarios/jip_rev | tar -x
cd scenarios/jip_rev
git log -1 --oneline origin/jip/revision-26S015f

# 単体テスト(traci なし、数秒)
PYTHONPATH=code python3 -m pytest tools/tests -q            # 8 passed
# 信号の生成物の検査(netconvert は使わない。X・Y・Z だけ、state の並び)
python3 tools/make_paper_tls_net.py --check
# 実験定義(タスク数とフラグの表)
for f in experiments/e2e/E2E_rev1210.toml experiments/e2e/E2E_rev1210_4r.toml experiments/E5t_tcur.toml \
         experiments/E5b_b4.toml experiments/E4h_heatmap_v2.toml experiments/E4h_ext_v2.toml experiments/E2_none_v2.toml \
         experiments/E2w_window_v2.toml; do
  python3 tools/e2e_preflight.py "$f" | grep -E "^== |エラー"
done
```
期待するタスク数:12 / 8 / 320 / 80 / 2,500 / 1,000 / 100(E2w_window_v2 は 160)。

## 2. elgar を使うための確認(今回の計算のため)

今回の投入では `run_experiment.py` に足した `--nodelist`(配列ジョブを指定ノードだけで走らせる)と
`--exclude`(指定ノードを使わない)で、**E4h-ext-v2(1,000 回)をすべて elgar に割り当て**、
E4h-heatmap-v2 などは elgar 以外に回す。こうすると elgar が空いている限り必ず使われ、他の実験と取り合わない。

```bash
# 2-1 ノードの状態(elgar が idle / mix / alloc なら使える。down / drain / fail なら下の 2-3)
sinfo -N -p ubuntu -o "%N %T %c %C %m %E"
scontrol show node elgar | grep -E "State|CPUTot|CPUAlloc|RealMemory|Reason|Partitions"
# 2-2 elgar で実行環境と共有ディスクが見えるか(以前の「elgar が使われない」の原因切り分け)
srun -p ubuntu -w elgar --time=00:05:00 bash -lc \
  'hostname; python3 -c "import traci, sumolib, numpy, tomli; print(\"py ok\")"; sumo --version | head -1; ls -d ~/vehicle-assistant-system/scenarios/jip_rev/runs && echo "mount ok"'
# 2-3 drain / down のとき(管理者権限が必要。理由を見てから)
#   sudo scontrol update nodename=elgar state=resume
```
- 2-2 が通らない(python や sumo がない、runs が見えない)なら、elgar を使っても失敗するだけなので、
  4 章の `--nodelist=elgar` を外し、`--exclude=elgar` も外して全ノードで回す。
- elgar のコア数(2-1 の `%c`)を `ELGAR_CPUS` に入れておく。

```bash
ELGAR_CPUS=$(sinfo -N -n elgar -h -o "%c" | head -1); echo "elgar cpus=${ELGAR_CPUS}"
```

## 3. E2E(20 回。全部通ってから 4 章へ)

```bash
tools/server_run.sh experiments/e2e/E2E_rev1210.toml --max-parallel 12 --nodelist=elgar
tools/server_run.sh experiments/e2e/E2E_rev1210_4r.toml --max-parallel 8 --exclude=elgar   # 4 経路:legacy / V2V only / DTN
# 終わったら(メールが届いたら)
python3 tools/e2e_check.py runs/<E2E-rev1210 の実験ID>
python3 tools/e2e_check.py runs/<E2E-rev1210-4r の実験ID>
```
- E2E-rev1210 を elgar に回すのは、elgar で実際に走ることを最初に確かめるため。
  `grep -h host= runs/<実験ID>/slurm/task_*.out | sort | uniq -c` で host=elgar になっていること。
- 新しい判定:N1(信号は X・Y・Z だけ)、N2(T_cur の速度の出どころ)、N3(同調の行き先)、N4(案 B)、N5(同調の件数)。

## 4. 判断用の実験と本実験(同時に投入)

θ は全条件で 0 で切った切断正規分布(本体 E4h_heatmap_v2 も)・N = 60 s・窓は最後に信号を過ぎてから(`tcur_speed_since_x` / `tcur_speed_since_signal = true`、IMPL §13.3・§13.5)・案 B なし(案 A)で本実験も同時に回す。E5t / E5b の結果で N や案 B を変えると決めた場合だけ、本実験を回し直す。

```bash
# 判断用(12/11 の判断に使う。elgar 以外)
tools/server_run.sh experiments/E5t_tcur.toml   --max-parallel 40 --exclude=elgar     # 320 回
tools/server_run.sh experiments/E5b_b4.toml     --max-parallel 40 --exclude=elgar     # 80 回
# 本実験
tools/server_run.sh experiments/E4h_heatmap_v2.toml --max-parallel 48 --exclude=elgar # 2,500 回
tools/server_run.sh experiments/E4h_ext_v2.toml --max-parallel "${ELGAR_CPUS}" --nodelist=elgar   # 1,000 回、elgar だけ
tools/server_run.sh experiments/E2_none_v2.toml --max-parallel 20 --exclude=elgar     # 100 回
# システム側の時間窓の効果(累積 / W=200・300・600 × V2V only / DTN)
tools/server_run.sh experiments/E2w_window_v2.toml --max-parallel 40 --exclude=elgar  # 160 回
```
- `--max-parallel` は配列ごとの上限。ノードの空きに合わせて変えてよい(`squeue -u $USER -t R | wc -l`)。
- 投入前に確かめるだけなら、末尾に `--print-only`(sbatch の行に `--nodelist=elgar` / `--exclude=elgar` が入っていること)。
- elgar が途中で止まったときは、残りを別ノードに回す:
  `scancel <配列ID>` → `tools/server_run.sh experiments/E4h_ext_v2.toml --name E4h-ext-v2b --exclude=elgar`
  (同じシードを最初から回し直す。完了済みの分は `runs/` に残るので、集計はどちらか一方を使う)

## 4b. 4 経路(1-1-2 の本実験の結果が出てから)

1-1-2 のヒートマップ(DTN − V2V only の差)から、差が大きく 95% CI が 0 をまたがないセルを 2〜3 個、差がないセルを 1 個選ぶ。
`experiments/E4r_4route.toml` には 1-1-2 と同じ 35 条件がすべて入っているので、`--conditions` で選ぶだけでよい。

```bash
# 例:4 条件 × 2 方式 × 50 シード = 400 回
tools/server_run.sh experiments/E4r_4route.toml --conditions mu050_p030,mu100_p030,mu050_p010,mu250_p010 \
    --max-parallel 48
```
- 4 経路はシード 1 で 1 回 5〜10 分(2 経路の約半分)。400 回なら 48 並列で 1 時間前後。
- 4 経路では U ターンがほぼ起きないため、X より手前に情報を運ぶ車がいない。round 単位の通信では分岐前で表を持つ車が 0 台で、
  V2V only と DTN の差は分岐後の判断だけに出る(IMPL §13.6)。

## 5. 進み具合と集計

```bash
squeue -u $USER -o "%.18i %.30j %.8T %.10M %R"
# ノードごとの実行数(elgar が使われているか)
squeue -u $USER -t R -h -o "%N" | sort | uniq -c
# 終わったら(集計ジョブがメールを送る)。判断の集計を追加で見る:
python3 tools/analyze_decisions.py runs/<E5t の実験ID> --out results/<E5t の実験ID>/decisions
python3 tools/analyze_decisions.py runs/<E5b の実験ID> --out results/<E5b の実験ID>/decisions
# 本実験の 7×5 の図(μθ=50/100 を足す)
python3 tools/merge_grid_results.py --base results/<E4h-heatmap-v2 の結果> \
    --ext results/<E4h-ext-v2 の結果> --out results/E4h-v2-merged
```
