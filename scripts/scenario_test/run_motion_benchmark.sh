#!/bin/bash
# 走行制御ベンチマークの実行スクリプト
# 使い方:
#   ./scripts/scenario_test/run_motion_benchmark.sh --out /tmp/baseline.json
#   RX_DELAY_MS=80 CM4_SIM_TAG=local ./scripts/scenario_test/run_motion_benchmark.sh --out /tmp/stage3_d80.json -- --config_version:=3

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"
WORKSPACE_ROOT="$(cd "${REPO_ROOT}/../.." && pwd)"
VENV_DIR="${REPO_ROOT}/scenario_test_env"
COMPOSE_FILE="${REPO_ROOT}/docker/scenario/docker-compose.local.yaml"

OUT_JSON="/tmp/motion_benchmark.json"
TRIALS=3
DURATION=5.0
LAUNCH_ARGS=()

while [[ $# -gt 0 ]]; do
    case "$1" in
    --out)
        OUT_JSON="$2"
        shift 2
        ;;
    --trials)
        TRIALS="$2"
        shift 2
        ;;
    --duration)
        DURATION="$2"
        shift 2
        ;;
    --)
        shift
        LAUNCH_ARGS=("$@")
        break
        ;;
    *)
        echo "不明な引数: $1" >&2
        exit 1
        ;;
    esac
done

# shellcheck source=/dev/null
source "${VENV_DIR}/bin/activate"
# shellcheck source=/dev/null
source /opt/ros/jazzy/setup.bash
# shellcheck source=/dev/null
source "${WORKSPACE_ROOT}/install/local_setup.bash"
export PYTHONPATH="${PYTHONPATH:-}:/usr/lib/python3/dist-packages"

CRANE_PID=""
cleanup() {
    if [[ -n ${CRANE_PID} ]]; then
        kill -TERM -"${CRANE_PID}" 2>/dev/null || true
        wait "${CRANE_PID}" 2>/dev/null || true
    fi
    cd "${REPO_ROOT}"
    docker compose -f "${COMPOSE_FILE}" down --remove-orphans >/dev/null 2>&1 || true
}
trap cleanup EXIT

cd "${REPO_ROOT}"
docker compose -f "${COMPOSE_FILE}" down --remove-orphans >/dev/null 2>&1 || true
"${REPO_ROOT}/scripts/ensure-sim-network-confined.sh" >/dev/null 2>&1 || true

RX_DELAY_MS="${RX_DELAY_MS:-0}" \
    RX_JITTER_MS="${RX_JITTER_MS:-0}" \
    RX_LOSS_RATE="${RX_LOSS_RATE:-0.0}" \
    CM4_SIM_TAG="${CM4_SIM_TAG:-}" \
    CM4_EXTRA_ARGS="${CM4_EXTRA_ARGS:-}" \
    docker compose -f "${COMPOSE_FILE}" up -d erforce-sim cm4-sim autoref-tigers

sleep 2
CM4_STATE="$(docker inspect -f '{{.State.Running}}' cm4-sim 2>/dev/null || echo missing)"
if [[ ${CM4_STATE} != "true" ]]; then
    echo "cm4-sim が起動していません (${CM4_STATE})" >&2
    exit 1
fi

setsid ros2 launch "${REPO_ROOT}/scenario_test/motion_benchmark.launch.xml" "${LAUNCH_ARGS[@]}" >/tmp/motion_benchmark_crane.log 2>&1 &
CRANE_PID=$!
sleep 4

cd "${REPO_ROOT}/scenario_test"
python3 measure_motion_control.py --trials "${TRIALS}" --duration "${DURATION}" --out "${OUT_JSON}"
