#!/usr/bin/env bash
# 実機 8 番機で走行制御ベンチの 1 走行を実行し、rosbag を残して必ず止める。
#
# 使い方: run_motion_bench.sh <シナリオ名> <走行秒数> [launch の追加引数...]
#   例: run_motion_bench.sh bench_straight_y 45 position_control_config_version:=3
#
# - SIM=true でシミュレータ用に起動する（SIM_SETUP_ARGS は sim_bench_setup.py の引数）。
# - 設定ファイルは CRANE_TEST_PLANNER_CONFIG で motion_bench.yaml を指定する。
# - 起動した launch は、終了時（通常・異常とも）に自分が起動したプロセスグループだけ kill -9 で止める（他のプロセスは触らない）。
#   （launch / bag record は SIGINT で止まらない）
# - ワークスペースのルート（src/ のある場所）で実行すること。bag はそこに保存される。
set -u

# cd する前にスクリプトの場所を絶対パスで確定する（相対パスで起動されても recover_bag.sh を見つけるため）
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SCENARIO="${1:?シナリオ名}"
DURATION="${2:?走行秒数}"
shift 2

WS="${WS:-$HOME/workspace/ibis_ws}"
CFG="${BENCH_CFG:-$WS/src/crane/crane_sessions/config/motion_bench.yaml}"
LOG_ROOT="${IBIS_LOG_DIR:-$HOME/ibis_logs}"
cd "$WS" || exit 1
set +u # ROS の setup.bash は未定義変数を参照する
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
# shellcheck disable=SC1091
source install/setup.bash
set -u

export CRANE_TEST_PLANNER_CONFIG="$CFG"

# SIM=true ならシミュレータで走らせる（scripts/sim_bench/run_isolated.sh から使う）。既定は実機
SIM="${SIM:-false}"
REFEREE_PID=""
if [ "$SIM" = true ]; then
    # shellcheck disable=SC2086 # 複数の引数に分ける
    python3 "$SCRIPT_DIR/sim_bench_setup.py" ${SIM_SETUP_ARGS:-} || exit 1
    python3 "$SCRIPT_DIR/sim_bench_setup.py" --referee >/dev/null 2>&1 &
    REFEREE_PID=$!
fi

# 今回の走行で作られた bag だけを選ぶため、起動前の bag を控えておく
BAGS_BEFORE="$(find "$LOG_ROOT" -mindepth 3 -maxdepth 3 -type d -name 'rosbag2_*' 2>/dev/null | sort)"

# 起動待ちの間に referee の状態で機体が動き出さないよう ROBOT_TEST で起動する
setsid ros2 launch crane_bringup crane.launch.xml \
    initial_session:=ROBOT_TEST \
    sim:="$SIM" record:=true \
    tracker_port:=11010 referee_port_override:=11003 \
    "$@" >"/tmp/motion_bench_launch.log" 2>&1 &
LPID=$!

cleanup() {
    # プロセスグループごと SIGKILL（ros2 launch は SIGINT で止まらない）
    kill -9 -- "-$LPID" 2>/dev/null
    if [ -n "$REFEREE_PID" ]; then kill "$REFEREE_PID" 2>/dev/null; fi
}
trap cleanup EXIT INT TERM

sleep 20 # ノード起動と受信（Vision・Tracker・feedback）の安定待ち
# ROBOT_TEST のままでは走行指令が出ないので、Web UI と同じ /session_injection で TEST へ入る。
# 1 回だけの配信は受け手に届く前に終わることがあるので、続けて送る。
# シナリオの受け手（TestSession）は TEST に入ってから現れるので、送れるまで TEST からやり直す。
send() {
    timeout 6 ros2 topic pub --rate 10 --times 5 "$1" std_msgs/msg/String "{data: $2}" >/dev/null 2>&1
}
started=false
for _ in 1 2 3 4; do
    send /session_injection TEST
    if send /test_planner/scenario "$SCENARIO"; then
        started=true
        break
    fi
done
if [ "$started" = false ]; then
    echo "error: TEST に入れず、シナリオを始められませんでした（/tmp/motion_bench_launch.log を参照）" >&2
    exit 1
fi
sleep "$DURATION"
# kill -9 で止めると rosbag2 が metadata.yaml を書かないので、今回の bag を復旧する
cleanup
sleep 2
# 起動前に無かった bag のうち最新を今回の bag とする。作られていなければ成功として返さない
# （launch の起動失敗時に、過去の走行を今回の測定として扱わないため）。
LATEST="$(comm -13 <(printf '%s\n' "$BAGS_BEFORE") <(find "$LOG_ROOT" -mindepth 3 -maxdepth 3 -type d -name 'rosbag2_*' 2>/dev/null | sort) | tail -1)"
if [ -z "$LATEST" ]; then
    echo "error: 今回の走行で rosbag が作られていません（launch の起動失敗の可能性。/tmp ログ参照）" >&2
    exit 1
fi
"$SCRIPT_DIR/recover_bag.sh" "$LATEST" || {
    echo "error: bag の復旧に失敗しました: $LATEST" >&2
    exit 1
}
echo "done scenario=${SCENARIO} duration=${DURATION} bag=${LATEST}"
