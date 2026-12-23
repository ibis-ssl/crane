#!/usr/bin/env bash
# 実機で加減速性能の同定（identify_brake.py）を 1 回実行し、bag を残して必ず止める。
# 加減速の上限は環境変数 ACCEL_LIMIT（既定 8.0）で launch に渡す。identify_brake.py の --accel-limit と揃えること。
# 使い方: run_identify.sh [identify_brake.py の引数...]
# 環境変数: WS（ワークスペース）、ACCEL_LIMIT、INJECT_SESSION（既定 ROBOT_TEST）、
# EXTRA_LAUNCH_ARGS（launch へ足す引数。例 "tracker_port:=11010"）、READY_SEC（起動待ち、既定 18）。
# coordinator が対象機へ指令を出さないよう ROBOT_TEST セッション（目標なし）に入れる。
set -u
# cd する前にスクリプトの場所を絶対パスで確定する（相対パスで起動されても identify_brake.py などを見つけるため）
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="${WS:-$HOME/workspace/ibis_ws}"
LOG_ROOT="${IBIS_LOG_DIR:-$HOME/ibis_logs}"
cd "$WS" || exit 1
set +u
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
# shellcheck disable=SC1091
source install/setup.bash
set -u

read -r -a EXTRA <<<"${EXTRA_LAUNCH_ARGS:-}"
# 今回の走行で作られた bag だけを選ぶため、起動前の bag を控えておく
BAGS_BEFORE="$(find "$LOG_ROOT" -mindepth 3 -maxdepth 3 -type d -name 'rosbag2_*' 2>/dev/null | sort)"

setsid ros2 launch crane_bringup crane.launch.xml \
    sim:=false record:=true planner:=visibility_graph \
    tracker_port:="${TRACKER_PORT:-11010}" referee_port_override:="${REFEREE_PORT:-11003}" \
    robot_acceleration.acceleration:="${ACCEL_LIMIT:-8.0}" \
    robot_acceleration.deceleration_high:="${ACCEL_LIMIT:-8.0}" \
    robot_acceleration.deceleration_low:="${ACCEL_LIMIT:-8.0}" \
    "${EXTRA[@]}" \
    >"/tmp/identify_launch.log" 2>&1 &
LPID=$!
cleanup() {
    [ -n "${PUBPID:-}" ] && kill "$PUBPID" 2>/dev/null
    kill -9 -- "-$LPID" 2>/dev/null
}
trap cleanup EXIT INT TERM

# 起動直後は HALT（退場）や INPLAY で対象機が動く。launch の initial_session は「状況名」では
# なく「イベント名」を取るので ROBOT_TEST を渡しても効かない（ERROR になり INPLAY になる）。
# /session_injection は play_switcher を通って保持されるので、起動直後から繰り返し送り、
# 対象機が動く時間を最小にする。受け手が起動する前に送った分は捨てられるだけで害はない。
ros2 topic pub -r 5 /session_injection std_msgs/msg/String "{data: ${INJECT_SESSION:-ROBOT_TEST}}" >/dev/null 2>&1 &
PUBPID=$!
sleep "${READY_SEC:-18}"
kill "$PUBPID" 2>/dev/null
sleep 2
python3 "$SCRIPT_DIR/identify_brake.py" "$@"
sleep 2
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
echo "done identify bag=${LATEST}"
