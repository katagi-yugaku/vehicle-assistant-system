#!/usr/bin/env bash
# ZSN2027 地図 v2 を作り直す（2026-12-28 承認）。
#   bash scenarios/zsn2027/tools/build_net_v2.sh            # repository root から
# 元の地図（dicomo2026 からの copy、未変更）に、逆走用の車線の変更点（data/net_v2/*.xml）だけを読み込ませる。
# 処理の option は元の地図の header（netedit 1.20.0）に記録されているものと同じにする。
# 往復の変換（変更点なし）で変わるのは、どの道路にもつながっていない孤立点 10811285786 が消えることと
# convBoundary だけ（tests/test_zsn_network.py で確認）。
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
REPO="$(cd "$HERE/../.." && pwd)"
SUMO_HOME="${SUMO_HOME:-$REPO/sumo}"
export SUMO_HOME
DATA="$HERE/data"
"$SUMO_HOME/bin/netconvert" \
  --sumo-net-file "$DATA/ishinomaki_two_shelter.net.xml" \
  --edge-files "$DATA/net_v2/wrong_way_lane.edg.xml" \
  --connection-files "$DATA/net_v2/wrong_way_lane.con.xml" \
  --offset.disable-normalization true \
  --no-turnarounds true \
  --junctions.corner-detail 5 \
  --junctions.limit-turn-speed 5.5 \
  --rectangular-lane-cut false \
  --walkingareas false \
  --geometry.min-radius.fix.railways false \
  --geometry.max-grade.fix false \
  --output.street-names false \
  --no-warnings true \
  --output-file "$DATA/ishinomaki_two_shelter_v2.net.xml"
echo "wrote $DATA/ishinomaki_two_shelter_v2.net.xml"
