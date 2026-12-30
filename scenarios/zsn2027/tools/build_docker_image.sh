#!/bin/bash
#SBATCH --job-name=zsn_docker_build
#SBATCH --cpus-per-task=8
#SBATCH --mem=8G
#SBATCH --time=01:00:00
#SBATCH --output=scenarios/zsn2027/docker/build_%j.out
# ZSN2027 の docker image を計算 node の上で build し、共有の home に tar と指紋を置く。
# 計算機の login node では docker を使えないので、sbatch で計算 node に投げる（repository root で）:
#
#   sbatch -p ubuntu -w chopin scenarios/zsn2027/tools/build_docker_image.sh
#   cat scenarios/zsn2027/docker/build_<ジョブ番号>.out
#
# 作るもの（git には入らない）:
#   scenarios/zsn2027/docker/zsn2027-sumo-1.20.0.tar              docker save した image
#   scenarios/zsn2027/docker/zsn2027-sumo-1.20.0.tar.fingerprint  image の指紋（run_experiment.py --docker が読む）
# ほかの node（paganini など）は、実験のタスクの冒頭でこの tar を読み込む。
set -euo pipefail
export PATH="$PATH:/snap/bin"
cd "${SLURM_SUBMIT_DIR:-$(pwd)}"
IMAGE="${IMAGE:-zsn2027-sumo:1.20.0}"
TAR="${TAR:-scenarios/zsn2027/docker/zsn2027-sumo-1.20.0.tar}"

echo "host=$(hostname) docker=$(command -v docker) image=$IMAGE"
docker version --format 'docker client {{.Client.Version}} / server {{.Server.Version}}'
docker build -t "$IMAGE" scenarios/zsn2027/docker
docker run --rm --network none "$IMAGE" sumo --version | head -1
docker run --rm --network none "$IMAGE" python3 -c \
  "import sys; sys.path.append('/opt/sumo-1.20.0/tools'); import libsumo, numpy; print('libsumo', libsumo.getVersion(), 'numpy', numpy.__version__)"
docker save -o "$TAR.tmp" "$IMAGE"
mv "$TAR.tmp" "$TAR"
docker run --rm --network none --entrypoint cat "$IMAGE" /opt/zsn2027-image.fingerprint > "$TAR.fingerprint"
ls -l "$TAR" "$TAR.fingerprint"
echo "fingerprint: $(cat "$TAR.fingerprint")"
echo "OK"
