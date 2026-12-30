#!/bin/sh
# Run one ZSN2027 simulation in the ZSN2027 image (scenarios/zsn2027/docker/Dockerfile).
# Experiments on Slurm use tools/run_experiment.py --docker instead (see RUN_ON_SERVER.md).
#
#   # 1 回だけ（repository root で）: image を作る
#   docker build -t zsn2027-sumo:1.20.0 scenarios/zsn2027/docker
#
#   # 1 run（引数は run_zsn2027.py にそのまま渡す。出力先は scenarios/zsn2027/results/ の下にする）
#   scenarios/zsn2027/tools/docker_run.sh --config scenarios/zsn2027/configs/base.toml --seed 1 \
#       --output-dir scenarios/zsn2027/results/docker_check/seed_1
#
# - The image has Python 3.11.9, SUMO 1.20.0 with libsumo (SUMO_HOME=/opt/sumo-1.20.0) and numpy 2.1.3.
#   scenarios/zsn2027 is not copied into the image; it is bind-mounted at /workspace/scenarios/zsn2027.
# - The image has no git: the host commit and the status of scenarios/zsn2027 are passed as
#   ZSN_GIT_COMMIT / ZSN_GIT_STATUS and recorded in run_config.json.
# - The container runs as the calling user so that the result files are owned by that user.
# - IMAGE can be overridden: IMAGE=my-image:tag scenarios/zsn2027/tools/docker_run.sh ...
set -eu

IMAGE="${IMAGE:-zsn2027-sumo:1.20.0}"
REPO_ROOT="$(cd "$(dirname "$0")/../../.." && pwd)"
cd "$REPO_ROOT"

ZSN_GIT_COMMIT="$(git rev-parse HEAD 2>/dev/null || echo unknown)"
ZSN_GIT_STATUS="$(git status --porcelain -- scenarios/zsn2027 2>/dev/null || true)"

exec docker run --rm \
    --user "$(id -u):$(id -g)" \
    -e HOME=/tmp \
    -e ZSN_GIT_COMMIT="$ZSN_GIT_COMMIT" \
    -e ZSN_GIT_STATUS="$ZSN_GIT_STATUS" \
    -v "$REPO_ROOT/scenarios/zsn2027:/workspace/scenarios/zsn2027" \
    -w /workspace \
    --entrypoint python3 \
    "$IMAGE" \
    scenarios/zsn2027/code/run_zsn2027.py "$@"
