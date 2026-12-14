#!/usr/bin/env bash
# v3 §4b(2026-12-14):パーティション basic を使う前の確認。計算機(ログインノード)で実行する。
#   1. 各ノードで srun が起動し、sumo 1.20.0 と python の traci / sumolib / numpy / tomli が使えるか
#   2. 12/10 以降のジョブの MaxRSS の最大値 → 本実験の --mem を決める(1.5 GB 未満なら 2G、以上なら 4G)
#
#   cd ~/vehicle-assistant-system/scenarios/jip_rev && tools/check_basic_nodes.sh
#   NODES="chopin elgar" tools/check_basic_nodes.sh      # ノードを絞る
# 出力の最後に、run_experiment に渡す --exclude と --mem の候補を出す。
set -uo pipefail
NODES="${NODES:-bach chopin elgar paganini wagner}"
PARTITION="${PARTITION:-basic}"
PY="${EVAC_PYTHON:-python3}"
SINCE="${SINCE:-2026-12-10}"

echo "== 1. 各ノードの実行環境(srun -p ${PARTITION} -w <node> --time=00:05:00)"
bad=()
for n in ${NODES}; do
  # srun のステップが起動しないノード(以前の bach)で止まらないよう、6 分で打ち切る
  out="$(timeout 360 srun -p "${PARTITION}" -w "${n}" --time=00:05:00 --mem=1G -c 1 -J va_envcheck \
        bash -c "hostname; sumo --version 2>&1 | head -1; ${PY} -c 'import traci, sumolib, numpy, tomli; print(\"IMPORT_OK\")' 2>&1 | tail -1" 2>&1)"
  rc=$?
  ver="$(grep -o 'Version [0-9][0-9.]*' <<<"${out}" | head -1)"
  imp="$(grep -c IMPORT_OK <<<"${out}")"
  if [[ ${rc} -ne 0 || "${ver}" != "Version 1.20.0" || "${imp}" -lt 1 ]]; then st=NG; bad+=("${n}"); else st=OK; fi
  printf '  %-9s %s  rc=%s  sumo=%s  import=%s  | %s\n' "${n}" "${st}" "${rc}" "${ver:-?}" \
    "$([[ ${imp} -ge 1 ]] && echo ok || echo NG)" "$(tr '\n' ' ' <<<"${out}" | cut -c1-160)"
done

echo "== 2. ${SINCE} 以降のジョブの MaxRSS(sacct -u \$USER -S ${SINCE})"
sacct -u "${USER}" -S "${SINCE}" --format=JobName%32,MaxRSS,Elapsed -P -n > /tmp/va_sacct_$$.txt 2>&1
max_gb="$(awk -F'|' '
  function gb(x,  v, u) { if (x == "") return -1; u = substr(x, length(x)); v = substr(x, 1, length(x) - 1) + 0;
    if (u == "K") return v / 1048576; if (u == "M") return v / 1024; if (u == "G") return v; if (u == "T") return v * 1024;
    return (x + 0) / 1073741824 }
  { g = gb($2); if (g > m) { m = g; name = $1; el = $3 } n += (g >= 0) }
  END { if (n == 0) print "none"; else printf "%.3f %s %s %d\n", m, name, el, n }' /tmp/va_sacct_$$.txt)"
rm -f /tmp/va_sacct_$$.txt
if [[ "${max_gb}" == "none" ]]; then
  echo "  MaxRSS の記録がありません(sacct の出力を確認してください)"; mem="4G"
else
  read -r g name el cnt <<<"${max_gb}"
  echo "  最大 MaxRSS = ${g} GB(${name}、${el}、記録 ${cnt} 行)"
  mem="$(awk -v g="${g}" 'BEGIN { print (g < 1.5) ? "2G" : "4G" }')"
fi

echo "== 3. 本実験の投入オプションの候補"
excl="$(IFS=,; echo "${bad[*]:-}")"
echo "  --partition basic --mem=${mem}${excl:+ --exclude=${excl}}"
[[ -n "${excl}" ]] && echo "  (NG のノード: ${excl} を除外。報告に書くこと)"
exit 0
