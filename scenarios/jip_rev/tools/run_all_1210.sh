#!/usr/bin/env bash
# 12/10 の 1-1-2 の実験を、確認 → ノードの確認 → E2E → (合格なら)本実験まで、無人で一気に進める。
#
#   cd ~/vehicle-assistant-system/scenarios/jip_rev
#   nohup bash tools/run_all_1210.sh > run_all_1210.log 2>&1 &
#   tail -f run_all_1210.log        # 進み具合(切断してもジョブは続く)
#
# 流れ
#   (起動前に origin/jip/revision-26S015f を取り込んでおく)
#   1. 単体テスト・信号の生成物・実験定義を確認(どれか失敗したら止まる)
#   2. ノード:パーティション basic(bach・chopin・elgar・paganini・wagner、122 コア)の各ノードに確認用のジョブを出し、
#      通ったノードだけを使う(通らないノードは --exclude)。同時実行の上限は通ったノードのコア数の合計。
#      重みは全ノード 1 なので、上限を絞らなければ elgar を含む全ノードに回る(EVAC_PARTITION で変更可)
#   3. E2E-rev1210(12 回)を投入し、終わるまで待って tools/e2e_check.py で判定
#   4. 合格なら E5t・E5b・E4h-heatmap-v2・E4h-ext-v2・E2-none-v2・E2w-window-v2(計 4,160 回)を投入
#      不合格なら本実験は投入せず止まる(EVAC_SKIP_GATE=1 で判定を無視して投入)
#   5. 投入した実験 ID・配列ジョブ ID・使ったノードをメールで送る(各実験の結果は、終わり次第それぞれの集計ジョブがメールする)
set -uo pipefail

HERE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"     # scenarios/jip_rev
cd "${HERE}"
PY="${EVAC_PYTHON:-python3}"
BRANCH="${EVAC_BRANCH:-jip/revision-26S015f}"
PART="${EVAC_PARTITION:-basic}"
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

# ---- 2. ノードの確認 ---------------------------------------------------------
# 12/10 の確認:重みは全ノード 1、メモリは割り当てに数えない(CR_CPU)。重みが同じなら slurm.conf の順に埋まるので、
# 同時実行数を絞ると elgar などに回らない。パーティション basic(bach・chopin・elgar・paganini・wagner、122 コア)の
# 各ノードに確認用のジョブを 1 本ずつ出し(python・sumo・共有ディスク)、通ったノードだけを使い、
# 同時実行の上限を通ったノードのコア数の合計にする。11/19 に bach でジョブが起動しなかったことがあるので、全ノードを毎回確かめる。
sinfo -N -p "${PART}" -o "%N %T %c %C %m %e %w" | tee -a "${SUMMARY}"     # %e = 空きメモリ、%w = 重み
NODES="$(sinfo -h -N -p "${PART}" -o "%N" | sort -u)"
declare -A NODE_CPUS NODE_RC
CHECK_DIR="${HERE}/node_check_${STAMP}"; mkdir -p "${CHECK_DIR}"
for n in ${NODES}; do
  st="$(sinfo -h -N -n "$n" -p "${PART}" -o "%T" | head -1)"
  NODE_CPUS[$n]="$(sinfo -h -N -n "$n" -p "${PART}" -o "%c" | head -1)"
  if [[ "${st}" =~ ^(down|drain|drained|draining|fail|failing|maint) ]]; then
    NODE_RC[$n]="state=${st}"; continue
  fi
  ( timeout 600 sbatch --wait -p "${PART}" -w "$n" --cpus-per-task=1 --time=00:05:00 \
      --job-name=va_node_check --output="${CHECK_DIR}/$n.out" \
      --wrap "hostname; ${PY} -c 'import traci, sumolib, numpy, tomli; print(\"py-ok\")'; sumo --version | head -1; ls -d '${HERE}/runs' >/dev/null && echo mount-ok" \
      > /dev/null 2>&1; echo $? > "${CHECK_DIR}/$n.rc" ) &
done
wait
OK_NODES=(); BAD_NODES=(); MAXPAR_OK=0
for n in ${NODES}; do
  out="$(cat "${CHECK_DIR}/$n.out" 2>/dev/null)"
  if [[ -z "${NODE_RC[$n]:-}" ]] && grep -q py-ok <<< "${out}" && grep -q mount-ok <<< "${out}"; then
    OK_NODES+=("$n"); MAXPAR_OK=$(( MAXPAR_OK + ${NODE_CPUS[$n]:-0} ))
    log "ノード $n OK(${NODE_CPUS[$n]} コア、$(grep -m1 -i sumo <<< "${out}"))"
  else
    BAD_NODES+=("$n")
    log "ノード $n を使わない(${NODE_RC[$n]:-rc=$(cat "${CHECK_DIR}/$n.rc" 2>/dev/null)}、出力: $(tr '\n' ' ' <<< "${out}" | cut -c1-120))"
  fi
done
(( ${#OK_NODES[@]} > 0 )) || die "使えるノードがない(${CHECK_DIR})"
if (( ${#BAD_NODES[@]} > 0 )); then
  NODE_OPT=(--exclude="$(IFS=,; echo "${BAD_NODES[*]}")")
else
  NODE_OPT=()
fi
MAXPAR="${EVAC_MAX_PARALLEL_ALL:-${MAXPAR_OK}}"
log "使うノード: ${OK_NODES[*]}(${MAXPAR_OK} コア)/ 除外: ${BAD_NODES[*]:-なし}。各実験の同時実行の上限 ${MAXPAR}"

# ---- 投入の共通関数 ---------------------------------------------------------
submit() {  # spec, 追加引数... → 実験 ID を返す
  local spec="$1"; shift
  local out; out="$(tools/run_experiment.sh "${spec}" --ref "origin/${BRANCH}" --partition "${PART}" "$@" 2>&1)"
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
submit experiments/e2e/E2E_rev1210.toml --max-parallel 12 ${NODE_OPT[@]+"${NODE_OPT[@]}"} || die "E2E の投入に失敗"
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
# 12/11 の判断に使う E5t・E5b と小さい実験を先に、大きい E4h-ext-v2・E4h-heatmap-v2 を後に投入する(先に投入したものが先に走る)
submit experiments/E5t_tcur.toml       --max-parallel "${MAXPAR}" ${NODE_OPT[@]+"${NODE_OPT[@]}"} || log "E5t の投入に失敗"
submit experiments/E5b_b4.toml         --max-parallel "${MAXPAR}" ${NODE_OPT[@]+"${NODE_OPT[@]}"} || log "E5b の投入に失敗"
submit experiments/E2w_window_v2.toml  --max-parallel "${MAXPAR}" ${NODE_OPT[@]+"${NODE_OPT[@]}"} || log "E2w-window-v2 の投入に失敗"
submit experiments/E2_none_v2.toml     --max-parallel "${MAXPAR}" ${NODE_OPT[@]+"${NODE_OPT[@]}"} || log "E2-none-v2 の投入に失敗"
submit experiments/E4h_ext_v2.toml     --max-parallel "${MAXPAR}" ${NODE_OPT[@]+"${NODE_OPT[@]}"} || log "E4h-ext-v2 の投入に失敗"
submit experiments/E4h_heatmap_v2.toml --max-parallel "${MAXPAR}" ${NODE_OPT[@]+"${NODE_OPT[@]}"} || log "E4h-heatmap-v2 の投入に失敗"
squeue -u "${USER:-$(whoami)}" -h -t R -o "%N" | sort | uniq -c | sed 's/^/    running on: /' | tee -a "${SUMMARY}"
log "投入完了。各実験は終わり次第、集計ジョブがメールを送る"
mail "[evac-sim] run_all_1210 SUBMITTED" "${SUMMARY}"
