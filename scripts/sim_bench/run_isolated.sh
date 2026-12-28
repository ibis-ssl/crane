#!/usr/bin/env bash
# 走行試験のスクリプトを、外部ネットワークの無い Docker の名前空間でシミュレータに対して実行する。
#
# Vision・Tracker・指令のマルチキャストは名前空間の lo から出ないので、実機のネットワークへ漏れない。
# ホストの経路設定（setup-multicast.sh）は要らず、NAME を変えれば複数を同時に走らせられる。
#
# 使い方: run_isolated.sh <コマンド> [引数...]
#   例: NAME=y0 CM4_ARGS="--path-follow" run_isolated.sh \
#         scenario_test/run_motion_bench.sh bench_straight_y 45
#
# 環境変数:
#   NAME            実行の名前（同時に走らせるときは変える。既定 bench）
#   WS              crane をビルドしたワークスペース（既定はこのスクリプトのあるワークスペース）
#   SIM_ROBOT_MODEL legacy・orion・orion8（既定 orion）。機体・Vision の設定をそろえ、crane にも渡す
#   SIM_IMAGE       simulator-cli のイメージ
#   SIM_ARGS        simulator-cli の追加引数
#   GEOMETRY        コートの形状（既定 2020B）
#   REALISM         Vision の劣化の設定（既定は legacy なら None、それ以外は Orion）
#   CM4_IMAGE       cm4-sim のイメージ
#   CM4_ARGS        cm4-sim の追加引数（既定は legacy 以外なら compose と同じ経路追従の設定）
#   IBIS_LOG_DIR    bag の保存先（既定 ~/ibis_logs/sim）
#   BENCH_ENV       コンテナへ渡す環境変数の名前（空白区切り。例 "BENCH_CFG ACCEL_LIMIT"）
set -eu

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd "$SCRIPT_DIR/../.." && pwd)"
WS="${WS:-$(cd "$REPO/../.." && pwd)}"
NAME="${NAME:-bench}"
PREFIX="simbench-$NAME"
LOG_DIR="${IBIS_LOG_DIR:-$HOME/ibis_logs/sim}"
RCST_SITE="${RCST_SITE:-$REPO/scenario_test_env/lib/python3.12/site-packages}"
BENCH_IMAGE="${BENCH_IMAGE:-crane-sim-bench:local}"
SIM_IMAGE="${SIM_IMAGE:-ghcr.io/ibis-ssl/framework-simulatorcli:6b0f852}"
CM4_IMAGE="${CM4_IMAGE:-ghcr.io/ibis-ssl/orion-cm4-sim:ff1c40aa6c5fb446231bb2e2e528780897889643}"

export SIM_ROBOT_MODEL="${SIM_ROBOT_MODEL:-orion}"
MODEL_ARGS=()
if [ "$SIM_ROBOT_MODEL" = legacy ]; then
    REALISM="${REALISM:-None}"
else
    REALISM="${REALISM:-Orion}"
    MODEL_ARGS=(--ibis-robot-model "$SIM_ROBOT_MODEL")
    CM4_DEFAULT="--path-follow --path-brake-lag-ms 100"
    if [ "$SIM_ROBOT_MODEL" = orion8 ]; then CM4_DEFAULT+=" --body-map 0.993,0.089,0.102,0.88"; fi
    CM4_ARGS="${CM4_ARGS-$CM4_DEFAULT}"
fi

[ -d "$RCST_SITE/rcst" ] || {
    echo "error: rcst がありません（make scenario-test-setup を実行するか、RCST_SITE を指定する）" >&2
    exit 1
}
docker image inspect "$BENCH_IMAGE" >/dev/null 2>&1 ||
    docker build -t "$BENCH_IMAGE" "$SCRIPT_DIR" >&2

# shellcheck disable=SC2329 # trap から呼ぶ
cleanup() {
    docker rm -f "$PREFIX-crane" "$PREFIX-sim" "$PREFIX-cm4" "$PREFIX-tracker" "$PREFIX-net" >/dev/null 2>&1 || true
}
# 同じ名前の実行が残っていれば、消さずに止まる
if [ -n "$(docker ps -aq --filter "name=^$PREFIX-(crane|sim|cm4|tracker|net)$")" ]; then
    echo "error: NAME=$NAME のコンテナが既にあります（実行中か、前回の残り）。別の NAME を使うか docker rm してください" >&2
    exit 1
fi
trap cleanup EXIT
mkdir -p "$LOG_DIR"

# 名前空間の持ち主。--network none なので lo しか無い
docker run -d --name "$PREFIX-net" --network none --cap-add NET_ADMIN --entrypoint bash "$BENCH_IMAGE" \
    -c 'ip link set lo multicast on && ip route add 224.0.0.0/4 dev lo && exec sleep infinity' >/dev/null
sleep 0.5
NET="container:$PREFIX-net"

# shellcheck disable=SC2086 # 複数の引数に分ける
docker run -d -t --name "$PREFIX-sim" --network "$NET" --entrypoint tini "$SIM_IMAGE" -- \
    ./bin/simulator-cli -g "${GEOMETRY:-2020B}" --realism "$REALISM" "${MODEL_ARGS[@]}" \
    --ibis-port 12346 --ibis-team-color yellow ${SIM_ARGS:-} >/dev/null
# shellcheck disable=SC2086
docker run -d -t --name "$PREFIX-cm4" --network "$NET" --entrypoint tini "$CM4_IMAGE" -- \
    cm4_sim --in-port-base 12400 --out-addr 127.0.0.1 --out-port 12346 \
    --feedback-port-base 50100 --multicast-if 127.0.0.1 ${CM4_ARGS:-} >/dev/null
docker run -d --name "$PREFIX-tracker" --network "$NET" roboticserlangen/autoref:2025.1.0 \
    --vision-port 10020 --tracker-port 11010 --gc-port 11003 >/dev/null

ENV_ARGS=()
for v in ${BENCH_ENV:-}; do ENV_ARGS+=(-e "$v"); done
MOUNTS=(-v "$WS:$WS" -v "$LOG_DIR:$LOG_DIR" -v "$RCST_SITE:/opt/rcst:ro")
# cwm の worktree は、変更していないパッケージを元のワークスペースの install から読む
if [ -n "${BASE_WS:-}" ]; then MOUNTS+=(-v "$BASE_WS:$BASE_WS:ro"); fi

rc=0
docker run --name "$PREFIX-crane" --network "$NET" --ipc private --shm-size 1g \
    --user "$(id -u):$(id -g)" -w "$REPO" "${MOUNTS[@]}" "${ENV_ARGS[@]}" \
    -e HOME=/tmp -e ROS_LOG_DIR=/tmp/ros -e WS="$WS" -e IBIS_LOG_DIR="$LOG_DIR" -e SIM=true -e SIM_ROBOT_MODEL \
    -e SIM_SETUP_ARGS="${SIM_SETUP_ARGS:-}" -e PYTHONPATH=/opt/rcst -e PYTHONDONTWRITEBYTECODE=1 \
    --entrypoint bash "$BENCH_IMAGE" -c '"$@"' bash "$@" || rc=$?

for c in sim cm4; do docker logs "$PREFIX-$c" >"$LOG_DIR/$NAME-$c.log" 2>&1 || true; done
for f in motion_bench_launch identify_launch; do
    docker cp "$PREFIX-crane:/tmp/$f.log" "$LOG_DIR/$NAME-launch.log" >/dev/null 2>&1 || true
done
exit "$rc"
