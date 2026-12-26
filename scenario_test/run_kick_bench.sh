#!/usr/bin/env bash
# 実機 8 番機で、仮想ボールへの回り込み試験を実行し、rosbag を残して必ず止める。
#
# 使い方: run_kick_bench.sh <シナリオ名>[,<シナリオ名>...] <1 シナリオの上限秒数> [launch の追加引数...]
#   例: WS=~/workspace/ibis_ws/worktrees/xxx_ws run_kick_bench.sh old_static,kick_static 120
#
# - シナリオは crane_sessions/config/kick_bench.yaml（CRANE_KICK_BENCH_CONFIG で差し替え可）。
# - 全試行が終わるか上限秒数を過ぎたら、自分が起動した launch だけを止める。
# - 既定は仮想ボール。フィールドに実ボールとほかの機体がないことを確かめてから実行すること。
# - 実ボールのシナリオ（real_*）は、最後の引数に virtual_ball:=false を付ける。球を蹴るので、球の飛ぶ先にも人がいないこと。
set -u

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SCENARIO="${1:?シナリオ名}"
LIMIT="${2:?上限秒数}"
shift 2

WS="${WS:-$HOME/workspace/ibis_ws}"
LOG_ROOT="${IBIS_LOG_DIR:-$HOME/ibis_logs}"
LAUNCH_LOG="$(mktemp -t kick_bench_launch.XXXXXX.log)"
cd "$WS" || exit 1
set +u # ROS の setup.bash は未定義変数を参照する
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
# shellcheck disable=SC1091
source install/setup.bash
set -u

# 別の crane が動いていると、両方の指令が同じ機体へ届く
if pgrep -f "crane_sender/ibis_sender_node|crane_bringup crane.launch.xml" >/dev/null; then
    echo "error: 別の crane が動いています" >&2
    exit 1
fi

# 電池交換などで CM4 が再起動すると、制御プロセスは止まったままになる
ROBOT_URL="${ROBOT_URL:-http://192.168.20.108:8000}"
if ! curl -s -m 3 "$ROBOT_URL/status" | grep -q '"running":true'; then
    echo "error: 機体の制御が動いていません（$ROBOT_URL/start への POST が必要）" >&2
    exit 1
fi

BAGS_BEFORE="$(find "$LOG_ROOT" -mindepth 3 -maxdepth 3 -type d -name 'rosbag2_*' 2>/dev/null | sort)"

setsid ros2 launch crane_bringup crane.launch.xml \
    initial_session:=ROBOT_TEST virtual_ball:=true speak:=false \
    sim:=false \
    tracker_port:=11010 referee_port_override:=11003 \
    "$@" >"$LAUNCH_LOG" 2>&1 &
LPID=$!

cleanup() {
    # bag を閉じてから、プロセスグループごと SIGKILL（ros2 launch は SIGINT で止まらない）
    pkill -INT -g "$LPID" -f "ros2 bag record" 2>/dev/null && sleep 1
    kill -9 -- "-$LPID" 2>/dev/null
}
trap cleanup EXIT
trap 'exit 1' INT TERM

sleep 20 # ノード起動と受信（Vision・Tracker・feedback）の安定待ち
timeout 10 ros2 topic pub --once /session_injection std_msgs/msg/String "{data: KICK_BENCH}" >/dev/null 2>&1
sleep 1
for name in ${SCENARIO//,/ }; do
    timeout 10 ros2 topic pub --once /kick_bench/scenario std_msgs/msg/String "{data: ${name}}" >/dev/null 2>&1
    timeout "$LIMIT" ros2 topic echo /kick_bench/status --field data 2>/dev/null |
        grep -m1 "\"scenario\":\"${name}\".*\"phase\":\"FINISHED\"" >/dev/null ||
        echo "warning: ${name} が上限秒数までに終わりませんでした" >&2
done
trap - EXIT
cleanup
sleep 1

LATEST="$(comm -13 <(printf '%s\n' "$BAGS_BEFORE") <(find "$LOG_ROOT" -mindepth 3 -maxdepth 3 -type d -name 'rosbag2_*' 2>/dev/null | sort) | tail -1)"
if [ -z "$LATEST" ]; then
    echo "error: 今回の走行で rosbag が作られていません（$LAUNCH_LOG を参照）" >&2
    exit 1
fi
if [ ! -f "$LATEST/metadata.yaml" ]; then
    "$SCRIPT_DIR/recover_bag.sh" "$LATEST" || {
        echo "error: bag の復旧に失敗しました: $LATEST" >&2
        exit 1
    }
fi
echo "done scenario=${SCENARIO} bag=${LATEST} log=${LAUNCH_LOG}"
