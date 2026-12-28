#!/usr/bin/env bash
# 実機で加減速性能の同定（identify_brake.py）を 1 回実行し、bag を残して必ず止める。
# 加減速の上限は環境変数 ACCEL_LIMIT（既定 8.0）で launch に渡す。identify_brake.py の --accel-limit と揃えること。
# 使い方: run_identify.sh [identify_brake.py の引数...]
# 環境変数: WS（ワークスペース）、ACCEL_LIMIT、INJECT_SESSION（既定 ROBOT_TEST）、
# EXTRA_LAUNCH_ARGS（launch へ足す引数。例 "tracker_port:=11010"）、READY_SEC（起動待ち、既定 18）。
# SIM=true でシミュレータ用に起動する（SIM_SETUP_ARGS は sim_bench_setup.py の引数）。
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

# SIM=true ならシミュレータで走らせる（scripts/sim_bench/run_isolated.sh から使う）。既定は実機
SIM="${SIM:-false}"
REFEREE_PID=""
if [ "$SIM" = true ]; then
    # shellcheck disable=SC2086 # 複数の引数に分ける
    python3 "$SCRIPT_DIR/sim_bench_setup.py" ${SIM_SETUP_ARGS:-} || exit 1
    python3 "$SCRIPT_DIR/sim_bench_setup.py" --referee >/dev/null 2>&1 &
    REFEREE_PID=$!
fi

read -r -a EXTRA <<<"${EXTRA_LAUNCH_ARGS:-}"
# 今回の走行で作られた bag だけを選ぶため、起動前の bag を控えておく
BAGS_BEFORE="$(find "$LOG_ROOT" -mindepth 3 -maxdepth 3 -type d -name 'rosbag2_*' 2>/dev/null | sort)"

# 起動直後から ROBOT_TEST にして、referee の状態で対象機が動き出さないようにする
setsid ros2 launch crane_bringup crane.launch.xml \
    initial_session:="${INJECT_SESSION:-ROBOT_TEST}" \
    sim:="$SIM" record:=true \
    tracker_port:="${TRACKER_PORT:-11010}" referee_port_override:="${REFEREE_PORT:-11003}" \
    robot_acceleration.acceleration:="${ACCEL_LIMIT:-8.0}" \
    robot_acceleration.deceleration_high:="${ACCEL_LIMIT:-8.0}" \
    robot_acceleration.deceleration_low:="${ACCEL_LIMIT:-8.0}" \
    "${EXTRA[@]}" \
    >"/tmp/identify_launch.log" 2>&1 &
LPID=$!
cleanup() {
    kill -9 -- "-$LPID" 2>/dev/null
    if [ -n "$REFEREE_PID" ]; then kill "$REFEREE_PID" 2>/dev/null; fi
}
trap cleanup EXIT INT TERM

sleep "${READY_SEC:-18}"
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
