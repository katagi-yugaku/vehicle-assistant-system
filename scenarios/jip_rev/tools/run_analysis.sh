#!/usr/bin/env bash
# 終わった実験に追加の解析(R1-3・区間の台数・分岐前の受け取り)をかけ、結果をメールで送る。
#
#   cd ~/vehicle-assistant-system/scenarios/jip_rev
#   tools/run_analysis.sh runs/<実験ID> [オプション]
#
# オプション:
#   --base-run runs/<通信なしの実験ID>   R1-3 で DTN − 通信なし も出す(同じ条件名の回だけ)。区間の図にも重ねる
#   --base-variant <版>                  通信なしの版名(E6n-v3 は none)
#   --layout 1-1-2|1-1-4                 既定 1-1-2
#   --conditions a,b                     条件を絞る(既定はすべて)
#   --partition basic  --mem 8G  --exclude <ノード>
#   --local                              sbatch を使わずこの場で実行する(小さな実験や確認用)
#   --dry-run-mail                       メールを送らずに本文・添付名を表示する
#   --print-only                         投入せずに sbatch の行を表示する
#   --no-fetch                           origin から取り込まない(手元の tools をそのまま使う)
#
# - 実行前に server_run.sh と同じ方法で origin/<ブランチ> の scenarios/jip_rev を取り込む(解析スクリプトを最新にする)。
# - 結果は results/<実験ID>/analysis/ に置き、件名「[evac-sim] <実験ID> ANALYSIS」で送る。
#   宛先は gmail.ini の to(EVAC_MAIL_TO があればそちら)。
# 例(E6h-v3 に通信なし E6n-v3 を合わせる):
#   tools/run_analysis.sh runs/20261215-0134_E6h-v3_1eef4bd --base-run runs/<E6n-v3 の実験ID> --base-variant none
set -euo pipefail

usage() { sed -n '2,24p' "$0"; exit 1; }
[[ $# -ge 1 ]] || usage
RUN="$1"; shift
LAYOUT=1-1-2; BASE_RUN=-; BASE_VARIANT=-; CONDITIONS=-; PARTITION="${EVAC_PARTITION:-basic}"; MEM=8G
EXCLUDE=""; LOCAL=0; DRY=0; PRINT=0; FETCH=1
while [[ $# -gt 0 ]]; do
  case "$1" in
    --base-run) BASE_RUN="$(cd -- "$2" && pwd -P)"; shift 2 ;;
    --base-variant) BASE_VARIANT="$2"; shift 2 ;;
    --layout) LAYOUT="$2"; shift 2 ;;
    --conditions) CONDITIONS="$2"; shift 2 ;;
    --partition) PARTITION="$2"; shift 2 ;;
    --mem) MEM="$2"; shift 2 ;;
    --exclude) EXCLUDE="$2"; shift 2 ;;
    --local) LOCAL=1; shift ;;
    --dry-run-mail) DRY=1; shift ;;
    --print-only) PRINT=1; shift ;;
    --no-fetch) FETCH=0; shift ;;
    -h|--help) usage ;;
    *) echo "不明な引数: $1" >&2; usage ;;
  esac
done

HERE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"      # scenarios/jip_rev
RUN_ROOT="$(cd -- "${RUN}" && pwd -P)"
[[ -d "${RUN_ROOT}/${LAYOUT}" ]] || { echo "ERROR: ${RUN_ROOT}/${LAYOUT} がありません" >&2; exit 1; }
[[ "${BASE_RUN}" != - && "${BASE_VARIANT}" == - ]] && echo "注意: --base-variant がないと、通信なしの版が 1 つのときだけ使えます"

if [[ ${FETCH} -eq 1 ]]; then
  BRANCH="${EVAC_BRANCH:-jip/revision-26S015f}"
  REPO="$(cd "${HERE}" && git rev-parse --show-toplevel 2>/dev/null || (cd "${HERE}/../.." && pwd -P))"
  echo "== 取り込み (origin/${BRANCH})"
  (cd "${REPO}" && git fetch origin && git archive "origin/${BRANCH}" scenarios/jip_rev | tar -x)
  (cd "${REPO}" && git log -1 --oneline "origin/${BRANCH}") | tee "${HERE}/.analysis_commit"
fi
for f in analyze_r13.py analyze_sections.py check_prex_delivery.py plot_r13.py notify_mail.py slurm/analysis_job.sh; do
  [[ -f "${HERE}/tools/${f}" ]] || { echo "ERROR: tools/${f} がありません(push・取り込みを確認)" >&2; exit 1; }
done

ARGS=("${HERE}" "${RUN_ROOT}" "${LAYOUT}" "${BASE_RUN}" "${BASE_VARIANT}" "${CONDITIONS}" "${DRY}")
echo "== 解析: $(basename "${RUN_ROOT}") (${LAYOUT}) → ${HERE}/results/$(basename "${RUN_ROOT}")/analysis"
if [[ ${LOCAL} -eq 1 ]]; then
  bash "${HERE}/tools/slurm/analysis_job.sh" "${ARGS[@]}"
  exit $?
fi
CMD=(sbatch --parsable --job-name="va_$(basename "${RUN_ROOT}" | cut -c1-40)_analysis" --partition="${PARTITION}"
     --cpus-per-task=3 --mem="${MEM}" --output="${RUN_ROOT}/analysis_%j.out")
[[ -n "${EXCLUDE}" ]] && CMD+=(--exclude="${EXCLUDE}")
CMD+=("${HERE}/tools/slurm/analysis_job.sh" "${ARGS[@]}")
if [[ ${PRINT} -eq 1 ]]; then printf '%q ' "${CMD[@]}"; echo; exit 0; fi
JOB="$("${CMD[@]}")"
echo "   投入: ジョブ ${JOB}(終わると「[evac-sim] $(basename "${RUN_ROOT}") ANALYSIS」が届きます)"
echo "   進み具合: squeue -j ${JOB} / ログ: ${RUN_ROOT}/analysis_${JOB}.out"
