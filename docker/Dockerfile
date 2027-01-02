# syntax=docker/dockerfile:1-labs

ARG ROS_DISTRO=jazzy

FROM ros:${ROS_DISTRO} AS base

ARG ROS_DISTRO
ENV DEBIAN_FRONTEND=noninteractive \
    PATH="/usr/local/go/bin:${PATH}" \
    ROS_OVERLAY=/root/ibis_ws
WORKDIR ${ROS_OVERLAY}/src

RUN --mount=type=cache,target=/var/cache/apt,sharing=locked \
    --mount=type=cache,target=/var/lib/apt,sharing=locked \
    apt-get update && \
    apt-get install -y --no-install-recommends \
        ca-certificates \
        ccache \
        ffmpeg \
        python3-pip \
        wget && \
    wget -q https://go.dev/dl/go1.22.4.linux-amd64.tar.gz && \
    tar -C /usr/local -xzf go1.22.4.linux-amd64.tar.gz && \
    rm go1.22.4.linux-amd64.tar.gz && \
    rm -rf /tmp/* /var/tmp/* && \
    mkdir -p ${ROS_OVERLAY}/src

FROM base AS deps

ARG ROS_DISTRO
ENV CRANE_DEPS_WS=/root/crane_deps_ws
WORKDIR ${CRANE_DEPS_WS}/src

COPY dependency_${ROS_DISTRO}.repos ./crane/
COPY docker/patches/speak_ros-jazzy-rosidl.patch /tmp/speak_ros-jazzy-rosidl.patch

RUN --mount=type=cache,target=/var/cache/apt,sharing=locked \
    --mount=type=cache,target=/var/lib/apt,sharing=locked \
    vcs import . < crane/dependency_${ROS_DISTRO}.repos && \
    git -C speak_ros apply /tmp/speak_ros-jazzy-rosidl.patch && \
    apt-get update && \
    rosdep update && \
    rosdep install -iy --from-paths . --ignore-src && \
    cd ${CRANE_DEPS_WS} && \
    . /opt/ros/${ROS_DISTRO}/setup.sh && \
    colcon build \
        --merge-install \
        --install-base /opt/crane_deps \
        --packages-select proto2ros \
        --cmake-args -DCMAKE_BUILD_TYPE=Release && \
    . /opt/crane_deps/setup.sh && \
    colcon build \
        --merge-install \
        --install-base /opt/crane_deps \
        --packages-skip proto2ros proto2ros_tests \
        --cmake-args -DCMAKE_BUILD_TYPE=Release && \
    rm -rf ${CRANE_DEPS_WS}/build ${CRANE_DEPS_WS}/log

FROM deps AS system-deps

WORKDIR /root/ibis_ws/src

# OS dependencies change only when package manifests change, not on every source edit.
COPY --parents */package.xml */*/package.xml ./crane/

RUN --mount=type=cache,target=/var/cache/apt,sharing=locked \
    --mount=type=cache,target=/var/lib/apt,sharing=locked \
    apt-get update && \
    rosdep install -iy \
        --from-paths crane ${CRANE_DEPS_WS}/src \
        --ignore-src

# 開発用コンテナ（scripts/dev-container.sh）。ソースは含めず、ワークスペースを bind mount して使う。
FROM system-deps AS dev

ARG CWM_REVISION=0655d362d09239598470dd404520536a342e573c

# cwm ws build は python3-colcon-override-check の --allow-overriding を使う。
RUN --mount=type=cache,target=/var/cache/apt,sharing=locked \
    --mount=type=cache,target=/var/lib/apt,sharing=locked \
    apt-get update && \
    apt-get install -y --no-install-recommends gdb python3-colcon-override-check python3-venv

# ROS が使う Python パッケージを上書きしないよう、cwm は専用の venv に入れる。
RUN python3 -m venv /opt/cwm && \
    /opt/cwm/bin/pip install --no-cache-dir \
        "git+https://github.com/HansRobo/colcon-worktree-manager.git@${CWM_REVISION}" && \
    ln -s /opt/cwm/bin/cwm /usr/local/bin/cwm

# 引数なしの colcon でも CI と同じ構成にする。並列数は 4 パッケージ × 6 ジョブまで。
COPY <<'EOT' /etc/crane-dev/colcon-defaults.yaml
build:
  base-paths: [src]
  symlink-install: true
  parallel-workers: 4
  cmake-args:
    - -DCMAKE_BUILD_TYPE=Release
    - -DBUILD_TESTING=ON
    - -DCMAKE_DISABLE_PRECOMPILE_HEADERS=ON
    - -DCMAKE_C_COMPILER_LAUNCHER=ccache
    - -DCMAKE_CXX_COMPILER_LAUNCHER=ccache
test:
  base-paths: [src]
  parallel-workers: 4
EOT

ENV COLCON_DEFAULTS_FILE=/etc/crane-dev/colcon-defaults.yaml \
    MAKEFLAGS=-j6 \
    CCACHE_MAXSIZE=5G \
    CCACHE_NOHASHDIR=1 \
    CCACHE_COMPILERCHECK=content

# docker exec は ENTRYPOINT を通らないので、ROS の環境はここで読む（/opt/crane_deps は jazzy まで連鎖する）。
COPY --chmod=755 <<'EOT' /usr/local/bin/crane-dev-entry
#!/bin/bash
[[ -n ${CRANE_DEV_PID_FILE:-} ]] && echo "$$" >"$CRANE_DEV_PID_FILE"
unset CRANE_DEV_PID_FILE
source /opt/crane_deps/setup.bash
exec "$@"
EOT

FROM system-deps AS build

ARG ROS_DISTRO
ENV ROS_OVERLAY=/root/ibis_ws \
    CCACHE_DIR=/root/.ccache \
    CCACHE_MAXSIZE=500M \
    CCACHE_COMPRESS=1 \
    CCACHE_COMPRESSLEVEL=6 \
    CCACHE_BASEDIR=/root/ibis_ws \
    CCACHE_NOHASHDIR=1 \
    CCACHE_COMPILERCHECK=content
WORKDIR ${ROS_OVERLAY}/src

COPY . crane

RUN --mount=type=cache,id=crane-ccache,target=/root/.ccache,sharing=locked \
    cd ${ROS_OVERLAY} && \
    . /opt/ros/${ROS_DISTRO}/setup.sh && \
    . /opt/crane_deps/setup.sh && \
    ccache --zero-stats && \
    colcon build \
        --base-paths src/crane \
        --cmake-args \
            -DCMAKE_BUILD_TYPE=Release \
            -DBUILD_TESTING=ON \
            -DCMAKE_DISABLE_PRECOMPILE_HEADERS=ON \
            -DCMAKE_C_COMPILER_LAUNCHER=ccache \
            -DCMAKE_CXX_COMPILER_LAUNCHER=ccache && \
    ccache --show-stats

# 単体テストの失敗をイメージのビルド失敗として検出する。配布するイメージには含めない。
FROM build AS unit-test

RUN cd ${ROS_OVERLAY} && \
    . /opt/ros/${ROS_DISTRO}/setup.sh && \
    . /opt/crane_deps/setup.sh && \
    colcon test \
        --base-paths src/crane \
        --event-handlers console_cohesion+ && \
    colcon test-result --verbose

FROM system-deps AS scenario

ENV ROS_OVERLAY=/root/ibis_ws
WORKDIR ${ROS_OVERLAY}/src

COPY --from=build ${ROS_OVERLAY}/install ${ROS_OVERLAY}/install
# system-deps が置いた package.xml を残さない
RUN rm -rf crane && mkdir crane
