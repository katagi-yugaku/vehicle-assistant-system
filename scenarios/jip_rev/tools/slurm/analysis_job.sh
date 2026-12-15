#!/usr/bin/env bash
# 終わった実験の生データ(runs/<実験ID>)を追加で解析し、結果をメールで送るジョブ。
# tools/run_analysis.sh から sbatch で投入される(直接は呼ばない)。
#   analysis_job.sh JIP_REV RUN_ROOT LAYOUT BASE_RUN BASE_VARIANT CONDITIONS DRY_RUN_MAIL
#   (使わない引数は "-")
#
# 1. analyze_r13.py           R1-3:車ごとの到着時刻の差(DTN − V2V only、通信なしがあれば DTN − 通信なし)
# 2. analyze_sections.py      R2-3・M1:区間ごと・時刻ごとの台数
# 3. check_prex_delivery.py   分岐前で情報を受け取った車が条件によらず同じかの確認
# 4. plot_r13.py              R1-3 の図と要約
# 5. notify_mail.py           件名 [evac-sim] <実験ID> ANALYSIS
# sbatch はスクリプトをコピーして実行するので、場所は引数の JIP_REV から決める。
set -uo pipefail

JIP_REV="$1"; RUN_ROOT="$(cd -- "$2" && pwd -P)"; LAYOUT="$3"; BASE_RUN="$4"; BASE_VARIANT="$5"
CONDITIONS="$6"; DRY_RUN_MAIL="$7"
TOOLS="${JIP_REV}/tools"
PY="${EVAC_PYTHON:-python3}"
EXP_ID="$(basename "${RUN_ROOT}")"
OUT="${JIP_REV}/results/${EXP_ID}/analysis"
mkdir -p "${OUT}"
LOG="${OUT}/analysis.log"
exec > >(tee -a "${LOG}") 2>&1
[[ -f "${HOME}/.config/evac-sim/mail.env" ]] && source "${HOME}/.config/evac-sim/mail.env"

echo "== analysis ${EXP_ID} (${LAYOUT}) on $(hostname) at $(date '+%F %T')"
echo "   tools: $(cat "${JIP_REV}/.analysis_commit" 2>/dev/null || echo '?')"
T0=$(date +%s)

R13_ARGS=(--layout "${LAYOUT}" --out "${OUT}/r13")
SEC_ARGS=(--layout "${LAYOUT}" --out "${OUT}/sections")
[[ "${BASE_RUN}" != "-" ]] && R13_ARGS+=(--base-run "${BASE_RUN}") && SEC_ARGS+=(--extra-run "${BASE_RUN}")
[[ "${BASE_VARIANT}" != "-" ]] && R13_ARGS+=(--base-variant "${BASE_VARIANT}")
[[ "${CONDITIONS}" != "-" ]] && R13_ARGS+=(--conditions "${CONDITIONS}") && SEC_ARGS+=(--conditions "${CONDITIONS}")

# 3 つの解析を並べて走らせる(ジョブは 3 CPU)。
# 引数なしの wait は tee(上の exec のプロセス置換)まで待って終わらないので、PID を指定して待つ。
PIDS=()
HAS_INFO=0; find "${RUN_ROOT}/${LAYOUT}" -name information.jsonl.gz -print -quit | grep -q . && HAS_INFO=1
if [[ ${HAS_INFO} -eq 1 ]]; then
  ( "${PY}" "${TOOLS}/analyze_r13.py" "${RUN_ROOT}" "${R13_ARGS[@]}" > "${OUT}/r13.log" 2>&1; echo "analyze_r13 exit=$?" ) &
  PIDS+=($!)
  ( "${PY}" "${TOOLS}/check_prex_delivery.py" "${RUN_ROOT}" --layout "${LAYOUT}" --out "${OUT}/prex" > "${OUT}/prex.log" 2>&1; echo "check_prex_delivery exit=$?" ) &
  PIDS+=($!)
else
  echo "information.jsonl.gz がないので R1-3 と分岐前の確認は省きます"
fi
( "${PY}" "${TOOLS}/analyze_sections.py" "${RUN_ROOT}" "${SEC_ARGS[@]}" > "${OUT}/sections.log" 2>&1; echo "analyze_sections exit=$?" ) &
PIDS+=($!)
wait "${PIDS[@]}"
[[ -s "${OUT}/r13/r13_summary.csv" ]] && { "${PY}" "${TOOLS}/plot_r13.py" "${OUT}/r13"; echo "plot_r13 exit=$?"; }
echo "elapsed $(( $(date +%s) - T0 )) s"

# ---- メール ----
BODY="${OUT}/mail_body.txt"
{
  echo "実験: ${EXP_ID}(追加の解析、構成 ${LAYOUT})"
  echo "解析: $(date '+%FT%T') / ホスト: $(hostname) / 所要 $(( $(date +%s) - T0 )) s"
  echo "解析したコード: $(cat "${JIP_REV}/.analysis_commit" 2>/dev/null || echo '?')"
  echo "比較の基準(通信なし): ${BASE_RUN} (${BASE_VARIANT})"
  echo "結果: ${OUT}"
  echo "車ごとの表(添付なし、大きいため): ${OUT}/r13/r13_vehicles.csv"
  for md in "${OUT}/r13/r13_brief.md" "${OUT}/prex/prex.md" "${OUT}/r13/r13_summary.md" "${OUT}/sections/sections.md"; do
    [[ -s "${md}" ]] && { echo; cat "${md}"; }
  done
  for lg in r13 prex sections; do
    if [[ -s "${OUT}/${lg}.log" ]] && grep -qiE 'error|traceback|warn' "${OUT}/${lg}.log"; then
      echo; echo "== ${lg}.log(警告・エラーの行、最大 20 行)"; grep -iE 'error|traceback|warn' "${OUT}/${lg}.log" | head -20
    fi
  done
} > "${BODY}"

ATTACH=("${OUT}"/r13/figs/*.png "${OUT}/r13/r13_summary.csv" "${OUT}/r13/r13_brief.md"
        "${OUT}/prex/prex_runs.csv" "${OUT}/prex/prex_by_seed.csv" "${OUT}/prex/prex.md"
        "${OUT}/sections/sections_mean.csv" "${OUT}/sections/sections_peaks.csv" "${OUT}/sections/sections.md"
        "${OUT}"/sections/figs/*.png)
MAIL=(--subject "[evac-sim] ${EXP_ID} ANALYSIS" --body-file "${BODY}" --attach "${ATTACH[@]}")
[[ "${DRY_RUN_MAIL}" == 1 ]] && MAIL+=(--dry-run)
"${PY}" "${TOOLS}/notify_mail.py" "${MAIL[@]}"
echo "== analysis done"
