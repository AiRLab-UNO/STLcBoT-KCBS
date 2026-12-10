# STL-BOW / STLcBoT-KCBS multi-robot planner (ICRA 2026) -- headless replication image.
#
# Build:
#   docker build --progress=plain -t osrr/airlab-uno__stlcbot-kcbs:demo .
# Run the default demo (6 planner combos x simple_4n, circle_4n, bugtrap_8n, forest_8n; 3 runs each,
# solver_time limit 10 s; ~1 min total), then single-robot BOW test and a PNG render of one plan):
#   docker run --rm --name osrr_stlbow --user $(id -u):$(id -g) -v $PWD/out:/out osrr/airlab-uno__stlcbot-kcbs:demo
# Knobs (env vars): ENVS="simple_4n circle_4n bugtrap_8n forest_8n"  RUNS=3  SOLVER_TIME=10  PLANNERS="KRRT KBOW STRRT STBOW PPRRT PPBOW"
# Ends with "[demo] RESULT: PASS|FAIL". Shell: docker run --rm -it ... bash
#
# Notes: the upstream repo gitignores limbo/ although BOW includes "limbo/limbo.hpp";
# limbo (resibots, header-only) is cloned at a pinned commit and added to the include path.
# BOW.h includes limbo's experimental cboptimizer.hpp before limbo.hpp, so stock limbo fails
# ('acquiopt' is not a member of 'limbo::tag'): cboptimizer.hpp is patched to include limbo.hpp
# first, and USE_NLOPT is defined globally so the NLopt optimizers are always enabled.
FROM ubuntu:24.04

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake git ca-certificates \
        libeigen3-dev libyaml-cpp-dev \
        libboost-system-dev libboost-filesystem-dev libboost-program-options-dev libboost-serialization-dev \
        libnlopt-cxx-dev libnlopt-dev libfcl-dev libccd-dev \
        python3 python3-numpy python3-matplotlib python3-yaml bc \
    && rm -rf /var/lib/apt/lists/*

ARG LIMBO_COMMIT=43c67a6999a40a3349aa6d0f152f853e028ed509
RUN git clone https://github.com/resibots/limbo.git /opt/limbo \
    && cd /opt/limbo && git checkout ${LIMBO_COMMIT} && rm -rf .git \
    && sed -i '0,/#include/s//#include <limbo\/limbo.hpp>\n#include/' src/limbo/experimental/bayes_opt/cboptimizer.hpp

COPY . /ws
WORKDIR /ws
RUN cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_FLAGS="-I/opt/limbo/src -DUSE_NLOPT=" \
    && cmake --build build -j"$(nproc)"

ENV MPLBACKEND=Agg
CMD ["bash", "/ws/docker/run_demo.sh"]
