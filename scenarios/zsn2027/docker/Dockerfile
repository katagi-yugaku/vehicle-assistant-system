# ZSN2027 の実行用 image: Python 3.11.9、SUMO 1.20.0（libsumo つき）、numpy 2.1.3。
#
# Mac の開発環境（repository の sumo/ = 1.20.0、.venv = Python 3.11.9・numpy 2.1.3）と版をそろえる。
# コード・地図・config は image に入れない。実行時に repository を同じ path で mount する
# （tools/run_experiment.py --docker が mount と uid/gid を指定する）。
#
#   # 計算機（login node では docker を使えない）: 計算 node の上で build し、tar と指紋を共有の home に置く
#   sbatch -p ubuntu -w chopin scenarios/zsn2027/tools/build_docker_image.sh
#   # docker を使える machine で直接: docker build -t zsn2027-sumo:1.20.0 scenarios/zsn2027/docker
#
# 1 段目で SUMO を source から build し、2 段目には sumo・tools（libsumo を含む）・data だけを copy する。
# build の手順は docker/Dockerfile.ijdr（作業ツリーの版）と同じ。

FROM python:3.11.9-bookworm AS sumo-builder

ARG SUMO_VERSION=1.20.0
ENV DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-o", "pipefail", "-c"]

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential ca-certificates cmake curl libxerces-c-dev swig zlib1g-dev \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /opt
RUN curl -fsSLO "https://sumo.dlr.de/releases/${SUMO_VERSION}/sumo-src-${SUMO_VERSION}.tar.gz" \
    && tar -xzf "sumo-src-${SUMO_VERSION}.tar.gz" \
    && rm "sumo-src-${SUMO_VERSION}.tar.gz"

WORKDIR /opt/sumo-${SUMO_VERSION}
# SUMO 1.20.0 は新しい SWIG で消えた Python 2 の名前を使っている
RUN sed -i 's/PyInt_FromLong/PyLong_FromLong/g' src/libsumo/libsumo_typemap.i
RUN cmake -S . -B build \
        -DPython_EXECUTABLE=/usr/local/bin/python3 \
        -DPython_ROOT_DIR=/usr/local \
        -DENABLE_PYTHON_BINDINGS=ON \
        -DCHECK_OPTIONAL_LIBS=OFF \
        -DENABLE_FOX=OFF \
        -DENABLE_PROJ=OFF \
        -DCMAKE_BUILD_TYPE=Release \
    && cmake --build build --target sumo libsumo --parallel "$(nproc)"


FROM python:3.11.9-bookworm AS zsn2027

ARG SUMO_VERSION=1.20.0
ENV DEBIAN_FRONTEND=noninteractive \
    PYTHONDONTWRITEBYTECODE=1 \
    PYTHONUNBUFFERED=1 \
    PIP_DISABLE_PIP_VERSION_CHECK=1 \
    SUMO_HOME=/opt/sumo-1.20.0 \
    PATH="/opt/sumo-1.20.0/bin:${PATH}" \
    HOME=/tmp

RUN apt-get update && apt-get install -y --no-install-recommends libxerces-c3.2 zlib1g \
    && rm -rf /var/lib/apt/lists/* \
    && python3 -m pip install --no-cache-dir numpy==2.1.3

COPY --from=sumo-builder /opt/sumo-${SUMO_VERSION}/bin/sumo /opt/sumo-${SUMO_VERSION}/bin/sumo
COPY --from=sumo-builder /opt/sumo-${SUMO_VERSION}/tools /opt/sumo-${SUMO_VERSION}/tools
COPY --from=sumo-builder /opt/sumo-${SUMO_VERSION}/data /opt/sumo-${SUMO_VERSION}/data

# 版と libsumo・traci が使えることを、build のときに確かめる（だめなら build が失敗する）
RUN python3 --version \
    && sumo --version | head -1 \
    && python3 -c "import sys; sys.path.append('/opt/sumo-1.20.0/tools'); import libsumo, traci, numpy; \
print('libsumo', libsumo.getVersion(), 'numpy', numpy.__version__)"

# image の指紋: SUMO・libsumo の binary と Python の package の sha256。tools/run_experiment.py --docker は、
# 各 node の image がこの指紋で投入時と一致するかを確かめる（docker の image ID は image store によって表し方が違う）
RUN { sha256sum /opt/sumo-1.20.0/bin/sumo /opt/sumo-1.20.0/tools/libsumo/*.so; python3 --version; \
      python3 -m pip freeze --all; } | sha256sum | cut -c1-16 | sed 's/^/sumo1.20.0-/' > /opt/zsn2027-image.fingerprint \
    && cat /opt/zsn2027-image.fingerprint

WORKDIR /tmp
