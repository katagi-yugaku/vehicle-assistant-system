#!/usr/bin/env bash
# 12/10 の 1-1-2 の実験を、確認 → elgar の確認 → E2E → (合格なら)本実験まで、無人で一気に進める。
#
#   cd ~/vehicle-assistant-system/scenarios/jip_rev
#   nohup bash tools/run_all_1210.sh > run_all_1210.log 2>&1 &
#   tail -f run_all_1210.log        # 進み具合(切断してもジョブは続く)
#
# 流れ
#   (起動前に origin/jip/revision-26S015f を取り込んでおく)
#   1. 単体テスト・信号の生成物・実験定義を確認(どれか失敗したら止まる)
#   2. elgar:12/10 の確認では全ノードの重みは 1 で同じ、メモリは数えない設定(CR_CPU)。同じ重みなら Slurm は
#      slurm.conf のノードの順に埋めるので、同時実行数を絞ると chopin・paganini で収まって elgar に回らない。
#      そこで E4h-ext-v2(1,000 回)を --nodelist=elgar で elgar に固定し、最初に投入する。
#      ほかの実験は除外せず、同時実行の上限をパーティションのコア数(ubuntu = 88)にして elgar にも回るようにする。
#      先に sbatch -w elgar で python・sumo・共有ディスクを確認し、通らなければ固定しない(ログとメールに理由を書く)
#   3. E2E-rev1210(12 回)を投入し、終わるまで待って tools/e2e_check.py で判定
#   4. 合格なら E5t・E5b・E4h-heatmap-v2・E4h-ext-v2・E2-none-v2・E2w-window-v2(計 4,160 回)を投入
#      不合格なら本実験は投入せず止まる(EVAC_SKIP_GATE=1 で判定を無視して投入)
#   5. 投入した実験 ID・配列ジョブ ID・elgar の扱いをメールで送る(各実験の結果は、終わり次第それぞれの集計ジョブがメールする)
set -uo pipefail

HERE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"     # scenarios/jip_rev
cd "${HERE}"
PY="${EVAC_PYTHON:-python3}"
BRANCH="${EVAC_BRANCH:-jip/revision-26S015f}"
PART="${EVAC_PARTITION:-ubuntu}"
ELGAR="${EVAC_ELGAR_NODE:-elgar}"
STAMP="$(date +%Y%m%d-%H%M)"
SUMMARY="${HERE}/run_all_1210_${STAMP}.md"
log() { echo "[$(date '+%m-%d %H:%M:%S')] $*"; echo "- $(date '+%H:%M') $*" >> "${SUMMARY}"; }
mail() {  # 件名, 本文ファイル
  [[ -f "${HOME}/.config/evac-sim/mail.env" ]] && source "${HOME}/.config/evac-sim/mail.env"
  "${PY}" tools/notify_mail.py --subject "$1" --body-file "$2" || echo "(メール送信に失敗)"
}
die() { log "停止: $*"; mail "[evac-sim] run_all_1210 STOPPED" "${SUMMARY}"; exit 1; }
echo "# run_all_1210(${STAMP})" > "${SUMMARY}"

# ---- 1. 取り込みと確認 ----------------------------------------------------
# 取り込み(git fetch + git archive)は、このスクリプトを書き換えないよう、起動前に手で行う(SUBMIT_1210.md)。
repo="$(git rev-parse --show-toplevel 2>/dev/null || (cd ../.. && pwd -P))"
log "コミット $(cd "${repo}" && git log -1 --oneline "origin/${BRANCH}")"
if "${PY}" -c "import pytest" 2>/dev/null; then
  PYTHONPATH=code "${PY}" -m pytest tools/tests -q || die "単体テストが失敗"
else
  log "pytest がないので単体テストは飛ばす(クラウドでは 8 件合格済み)"
fi
"${PY}" tools/make_paper_tls_net.py --check > /dev/null || die "信号の生成物の検査が失敗"
SPECS="experiments/e2e/E2E_rev1210.toml experiments/E5t_tcur.toml experiments/E5b_b4.toml experiments/E4h_heatmap_v2.toml
       experiments/E4h_ext_v2.toml experiments/E2_none_v2.toml experiments/E2w_window_v2.toml"
for f in ${SPECS}; do "${PY}" tools/e2e_preflight.py "$f" | grep -q "エラー 0 件" || die "実験定義の確認が失敗: $f"; done
log "単体テスト・信号・実験定義 OK"

# ---- 2. elgar ------------------------------------------------------------
sinfo -N -p "${PART}" -o "%N %T %c %C %m %e %w" | tee -a "${SUMMARY}"     # %e = 空きメモリ、%w = 重み
ELGAR_STATE="$(sinfo -h -N -n "${ELGAR}" -p "${PART}" -o "%T" | head -1)"
ELGAR_CPUS="$(sinfo -h -N -n "${ELGAR}" -p "${PART}" -o "%c" | head -1)"
USE_ELGAR=0
if [[ -z "${ELGAR_STATE}" ]]; then
  log "elgar はパーティション ${PART} にない → 使わない"
elif [[ "${ELGAR_STATE}" =~ ^(down|drain|drained|draining|fail|failing|maint) ]]; then
  log "elgar の状態 ${ELGAR_STATE}(理由: $(scontrol show node "${ELGAR}" | grep -o 'Reason=.*'))→ 使わない。管理者が sudo scontrol update nodename=${ELGAR} state=resume で戻せる"
else
  # srun は elgar からログインノードへの接続が要り、12/10 の確認ではステップの起動で止まった。
  # 実際のジョブと同じ sbatch で試す(--wait で終わるまで待つ。最大 10 分)。
  TEST_OUT="${HERE}/elgar_check_${STAMP}.out"
  timeout 600 sbatch --wait -p "${PART}" -w "${ELGAR}" --cpus-per-task=1 --mem=1G --time=00:05:00 \
    --job-name=va_elgar_check --output="${TEST_OUT}" \
    --wrap "hostname; ${PY} -c 'import traci, sumolib, numpy, tomli; print(\"py-ok\")'; sumo --version | head -1; ls -d '${HERE}/runs' >/dev/null && echo mount-ok" \
    > /dev/null 2>&1; RC=$?
  CHECK="$(cat "${TEST_OUT}" 2>/dev/null)"
  echo "${CHECK}" | sed 's/^/    elgar: /' | tee -a "${SUMMARY}"
  if [[ ${RC} == 124 ]] && [[ "${ELGAR_STATE}" =~ ^(alloc|mix) ]]; then
    USE_ELGAR=1; log "elgar は使用中(${ELGAR_STATE})で 10 分以内に確認できなかった → 固定する(空き次第 elgar で走る)"
  elif echo "${CHECK}" | grep -q py-ok && echo "${CHECK}" | grep -q mount-ok; then
    USE_ELGAR=1; log "elgar OK(${ELGAR_STATE}、${ELGAR_CPUS} コア)(重み $(sinfo -h -N -n "${ELGAR}" -o "%w" | head -1))→ E4h-ext-v2 を --nodelist で elgar に固定する"
  else
    log "elgar の確認ジョブが通らなかった(rc=${RC}、${TEST_OUT})→ 固定しない。sbatch でも elgar でジョブが動かないので、管理者に elgar の slurmd・共有ディスクを見てもらう"
  fi
fi
if [[ ${USE_ELGAR} == 1 ]]; then
  ON_ELGAR=(--nodelist="${ELGAR}"); OFF_ELGAR=(); ELGAR_PAR="${ELGAR_CPUS:-16}"
else
  ON_ELGAR=(); OFF_ELGAR=(); ELGAR_PAR=48
fi

# 各配列の同時実行の上限。全ノードのコア数の合計にして、重みの小さいノードが埋まったら elgar にもあふれるようにする
MAXPAR="${EVAC_MAX_PARALLEL_ALL:-$(sinfo -h -N -p "${PART}" -o "%c" | awk '{s+=$1} END {print (s>0?s:64)}')}"
log "各実験の同時実行の上限 ${MAXPAR}(パーティション ${PART} のコア数の合計)"

# ---- 投入の共通関数 ---------------------------------------------------------
submit() {  # spec, 追加引数... → 実験 ID を返す
  local spec="$1"; shift
  local out; out="$(tools/run_experiment.sh "${spec}" --ref "origin/${BRANCH}" "$@" 2>&1)"
  echo "${out}" | tail -4
  local id; id="$(echo "${out}" | sed -n 's/^\[experiment\] \([^ ]*\).*/\1/p' | head -1)"
  [[ -n "${id}" ]] && echo "${out}" | grep -q '^\[submitted\]' || { echo "${out}"; return 1; }
  log "投入 ${id}  $(echo "${out}" | grep '^\[submitted\]' | cut -c1-120)  $*"
  echo "${id}" > "${HERE}/.last_submitted_id"
}
wait_done() {  # 実験 ID(配列ジョブと集計ジョブが終わるまで待つ)
  local m="runs/$1/manifest.json"
  local ids; ids="$("${PY}" -c "import json;s=json.load(open('${m}'))['slurm'];print(','.join(s['array_job_ids']+[s['finalize_job_id']]))")"
  while [[ -n "$(squeue -h -j "${ids}" 2>/dev/null)" ]]; do sleep 120; done
}

# ---- 3. E2E ----------------------------------------------------------------
submit experiments/e2e/E2E_rev1210.toml --max-parallel 12 || die "E2E の投入に失敗"
E2E_ID="$(cat "${HERE}/.last_submitted_id")"
log "E2E の終了を待つ(30〜60 分)"
wait_done "${E2E_ID}"
grep -h "host=" "runs/${E2E_ID}"/slurm/task_*.out 2>/dev/null | grep -o "host=[^ ]*" | sort | uniq -c | tee -a "${SUMMARY}"
if "${PY}" tools/e2e_check.py "runs/${E2E_ID}" > "runs/${E2E_ID}/e2e_check.txt" 2>&1; then
  log "E2E 合格(runs/${E2E_ID}/e2e_check.txt)"
else
  tail -30 "runs/${E2E_ID}/e2e_check.txt" >> "${SUMMARY}"
  [[ "${EVAC_SKIP_GATE:-0}" == 1 ]] || die "E2E 不合格のため本実験は投入しない(runs/${E2E_ID}/e2e_check.txt)"
  log "E2E 不合格だが EVAC_SKIP_GATE=1 のため続ける"
fi

# ---- 4. 本実験 ---------------------------------------------------------------
# elgar に固定する E4h-ext-v2 を最初に投入し、elgar のコアを先に確保する(後から投入した配列があふれて来ても取られない)
# 判断用(E5t・E5b)と小さい実験を先に、いちばん大きい E4h-heatmap-v2 を最後に投入する(先に投入したものが先に走る)
submit experiments/E4h_ext_v2.toml     --max-parallel "${ELGAR_PAR}" ${ON_ELGAR[@]+"${ON_ELGAR[@]}"} || log "E4h-ext-v2 の投入に失敗"
submit experiments/E5t_tcur.toml       --max-parallel "${MAXPAR}" ${OFF_ELGAR[@]+"${OFF_ELGAR[@]}"} || log "E5t の投入に失敗"
submit experiments/E5b_b4.toml         --max-parallel "${MAXPAR}" ${OFF_ELGAR[@]+"${OFF_ELGAR[@]}"} || log "E5b の投入に失敗"
submit experiments/E2w_window_v2.toml  --max-parallel "${MAXPAR}" ${OFF_ELGAR[@]+"${OFF_ELGAR[@]}"} || log "E2w-window-v2 の投入に失敗"
submit experiments/E2_none_v2.toml     --max-parallel "${MAXPAR}" ${OFF_ELGAR[@]+"${OFF_ELGAR[@]}"} || log "E2-none-v2 の投入に失敗"
submit experiments/E4h_heatmap_v2.toml --max-parallel "${MAXPAR}" ${OFF_ELGAR[@]+"${OFF_ELGAR[@]}"} || log "E4h-heatmap-v2 の投入に失敗"
squeue -u "${USER:-$(whoami)}" -h -t R -o "%N" | sort | uniq -c | sed 's/^/    running on: /' | tee -a "${SUMMARY}"
log "投入完了。各実験は終わり次第、集計ジョブがメールを送る"
mail "[evac-sim] run_all_1210 SUBMITTED" "${SUMMARY}"
