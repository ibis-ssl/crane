#!/bin/bash
# Docker開発環境の起動スクリプト
# Usage:
#   ./scripts/docker-dev.sh [sim|real] [--minimal | --manual-tracker] [--robot-manager|--no-debug] [docker-compose-args...]
#
# Examples:
#   ./scripts/docker-dev.sh                     # sim環境(ER-Force)
#   ./scripts/docker-dev.sh --minimal           # 最小構成(シミュレータ + GCのみ)
#   ./scripts/docker-dev.sh -d                  # sim環境(バックグラウンド)
#   ./scripts/docker-dev.sh --robot-manager     # robot-managerあり(sim環境)
#   ./scripts/docker-dev.sh sim --manual-tracker up -d # トラッカーはホストで別起動
#   ./scripts/docker-dev.sh down                # 停止

set -e

# スクリプトのあるディレクトリからリポジトリルートへ移動
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
cd "$REPO_ROOT"

COMPOSE_FILE="docker/dev/docker-compose.yaml"

# 引数解析
MODE="sim"
ENABLE_ROBOT_MANAGER=""
MINIMAL=false
MANUAL_TRACKER=false
DOCKER_ARGS=()

while [[ $# -gt 0 ]]; do
    case $1 in
    real)
        MODE="real"
        shift
        ;;
    sim)
        MODE="sim"
        shift
        ;;
    --minimal)
        MINIMAL=true
        shift
        ;;
    --manual-tracker)
        MANUAL_TRACKER=true
        shift
        ;;
    --no-debug)
        ENABLE_ROBOT_MANAGER=false
        shift
        ;;
    --robot-manager | --debug)
        ENABLE_ROBOT_MANAGER=true
        shift
        ;;
    *)
        DOCKER_ARGS+=("$1")
        shift
        ;;
    esac
done

# robot-managerのデフォルト: simモード時は不要なネットワーク負荷を避けるため無効、realモード時は有効
if [[ -z $ENABLE_ROBOT_MANAGER ]]; then
    if [[ $MODE == "sim" ]]; then
        ENABLE_ROBOT_MANAGER=false
    else
        ENABLE_ROBOT_MANAGER=true
    fi
fi

detect_compose_command() {
    # docker compose グローバルオプションをスキップしてサブコマンドを特定する
    local skip_next=false
    local arg

    for arg in "${DOCKER_ARGS[@]}"; do
        if [[ $skip_next == "true" ]]; then
            skip_next=false
            continue
        fi

        case "$arg" in
        --file | -f | --project-name | -p | --profile | --project-directory | --env-file | --parallel | --progress | --ansi)
            skip_next=true
            continue
            ;;
        --file=* | --project-name=* | --profile=* | --project-directory=* | --env-file=* | --parallel=* | --progress=* | --ansi=*)
            continue
            ;;
        --*)
            continue
            ;;
        -*)
            continue
            ;;
        *)
            echo "$arg"
            return 0
            ;;
        esac
    done

    # サブコマンド未指定の場合は docker compose up のデフォルト挙動
    echo "up"
}

COMPOSE_COMMAND="$(detect_compose_command)"

export CRANE_RECORDER_MODE="$MODE"
compose=(docker compose -f "$COMPOSE_FILE")
if [[ $MODE == "sim" ]]; then
    compose+=(--profile sim-erforce)
fi

if [[ $MANUAL_TRACKER == true ]]; then
    if [[ $MODE != sim || $MINIMAL == true ]]; then
        echo "--manual-tracker は sim 専用です。--minimal とは併用できません。" >&2
        exit 2
    fi

    # サービス名や別構成を渡せると、トラッカー除外を保証できない。
    if [[ ${DOCKER_ARGS[0]:-} == up ]]; then
        DOCKER_ARGS=("${DOCKER_ARGS[@]:1}")
    fi
    if ((${#DOCKER_ARGS[@]} > 1)) || [[ -n ${DOCKER_ARGS[0]+set} && ${DOCKER_ARGS[0]} != -d && ${DOCKER_ARGS[0]} != --detach ]]; then
        echo "使い方: ./scripts/docker-dev.sh sim --manual-tracker up [-d]" >&2
        exit 2
    fi
    DOCKER_ARGS=(up "${DOCKER_ARGS[@]}")

    export TRACKER_PORT=11010
    running_services=$("${compose[@]}" ps --all --status running --status restarting --status paused --services) || exit 1
    if grep -xEq 'duck-tracker|autoref-erforce' <<<"$running_services"; then
        echo "既存のトラッカーを停止してから再実行してください。./scripts/docker-dev.sh sim ps --all で確認し、対象だけを docker stop <コンテナ名> で停止します。" >&2
        exit 1
    fi

    services=$("${compose[@]}" config --services) || exit 1
    manual_services=()
    while IFS= read -r service; do
        case "$service" in
        "" | duck-tracker | autoref-erforce) ;;
        *) manual_services+=("$service") ;;
        esac
    done <<<"$services"
    if ((${#manual_services[@]} == 0)); then
        echo "手動トラッカーモードで起動できるサービスがありません。" >&2
        exit 1
    fi
    DOCKER_ARGS+=(--no-deps "${manual_services[@]}")
fi

# マルチキャスト設定のチェック＆ブロック実行 (simモードのup時のみ)
# 注: simモード専用のネットワーク隔離設定であり、realモードで適用すると実機の
#     Vision/Refereeを受信できなくなる。realモード起動時は逆に必ず解除する（下記参照）。
if [[ $COMPOSE_COMMAND == "up" ]] && [[ $MODE == "sim" ]]; then
    echo "======================================================================" >&2
    echo "🔒 シミュレータ用にマルチキャストをホスト内(lo)に隔離します。" >&2
    echo "    (ルーティング設定だけでは一部ツールがWi-Fi/LANに直接送出するため、" >&2
    echo "     iptablesによる遮断も併用して確実に漏洩を防ぎます)" >&2
    echo "    未設定の項目があれば sudo パスワードの入力が必要です..." >&2
    echo "======================================================================" >&2
    if "$REPO_ROOT/scripts/setup-multicast.sh" --check >&2 || sudo "$REPO_ROOT/scripts/setup-multicast.sh"; then
        echo "" >&2
    else
        echo "❌ マルチキャスト隔離設定に失敗したため、ネットワーク保護のため起動を中断します。" >&2
        exit 1
    fi
fi

# realモード起動時は、simモード用のネットワーク隔離設定が残っていないことを保証する
# (残っていると実機のVision/Refereeがサイレントに受信できなくなるため)
if [[ $COMPOSE_COMMAND == "up" ]] && [[ $MODE == "real" ]]; then
    if ! sudo "$REPO_ROOT/scripts/restore-real-network.sh"; then
        echo "❌ simモード用ネットワーク設定の解除が必要なため、安全のため起動を中断します（上記メッセージの対応後に再実行してください）。" >&2
        exit 1
    fi
fi

echo "=== Docker開発環境 ==="
echo "モード: $MODE"
if [[ $MODE == "sim" ]]; then
    echo "シミュレータ: ER-Force"
fi
echo "最小構成 (--minimal): $MINIMAL"
if [[ $MANUAL_TRACKER == true ]]; then
    echo "トラッカー: 手動起動"
fi
echo "robot-manager: $ENABLE_ROBOT_MANAGER"
echo "compose command: $COMPOSE_COMMAND"
echo "Compose file: $COMPOSE_FILE"
echo "引数: ${DOCKER_ARGS[*]}"
echo ""

# 明示的なサブコマンドが DOCKER_ARGS にない場合、先頭に COMPOSE_COMMAND を補完
HAS_SUBCOMMAND=false
for arg in "${DOCKER_ARGS[@]}"; do
    case "$arg" in
    up | down | build | ps | start | stop | restart | logs | config | exec | run | pull | create | kill | rm | top)
        HAS_SUBCOMMAND=true
        break
        ;;
    esac
done

if [[ $HAS_SUBCOMMAND == "false" ]]; then
    DOCKER_ARGS=("$COMPOSE_COMMAND" "${DOCKER_ARGS[@]}")
fi

# Robot Manager は web-debugger (8090) に内包済みなので、専用コンテナの有無ではなく
# API の有効/無効で切り替える。--scale robot-manager=0 だった頃は MINIMAL のとき
# 条件から漏れていたが、環境変数なら --minimal でも確実に効く。
if [[ $ENABLE_ROBOT_MANAGER == "true" ]]; then
    export ROBOT_MANAGER_ENABLED=1
else
    export ROBOT_MANAGER_ENABLED=0
fi

if [[ $MODE == "sim" ]]; then
    export DUCK_TRACKER_PROFILE=sim
else
    export VISION_PORT=10006 REFEREE_PORT=10003 DUCK_TRACKER_PROFILE=default
fi

# 最小構成モード: シミュレータ本体、GC (8081)、Vision Client (8082)、Web Debugger (8090)、AutoRef のみを起動。
# ER-Force では cm4-sim も「シミュレータ本体」に含める。標準構成では Crane の送信先は
# cm4-sim(12400+id) であり、これを外すと simulator-cli は 12346 で待つので指令が誰にも届かない。
if [[ $MINIMAL == "true" ]] && [[ $COMPOSE_COMMAND == "up" ]]; then
    if [[ $MODE == "sim" ]]; then
        DOCKER_ARGS+=("erforce-sim" "cm4-sim" "ssl-game-controller" "ssl-vision-client" "web-debugger")
    else
        DOCKER_ARGS+=("ssl-game-controller" "ssl-vision-client" "web-debugger")
    fi
    services=$("${compose[@]}" config --services)
    if grep -qx autoref-erforce <<<"$services" && [[ $MODE == sim ]]; then
        DOCKER_ARGS+=("autoref-erforce")
    fi
    if grep -qx duck-tracker <<<"$services"; then
        DOCKER_ARGS+=("duck-tracker")
    fi
fi

# 録画は <保存先>/<日本時間の日付>/{ssl,duck}/ に置く（rosbag は crane.launch.xml が rosbag/ に作る）。
LOG_ROOT="${IBIS_LOG_DIR:-$HOME/ibis_logs}"
LOG_DAY_DIR="$LOG_ROOT/$(TZ=Asia/Tokyo date +%F)"
export CRANE_SSL_LOG_DIR="$LOG_DAY_DIR/ssl" CRANE_DUCK_LOG_DIR="$LOG_DAY_DIR/duck"

# Duck の標準出力は、コンテナが消える操作の前にファイルへ残す。名前はコンテナの起動時刻（UTC）で、
# 公式ログ（.log.gz）と同じ書式。同じコンテナを何度保存しても同じファイルを上書きする。
save_duck_logs() {
    local started name dir
    started=$(docker inspect -f '{{.State.StartedAt}}' crane-duck-tracker 2>/dev/null) || return 0
    name=$(date -u -d "$started" +%Y-%m-%d_%H-%M-%S 2>/dev/null) || return 0
    dir="$LOG_ROOT/$(TZ=Asia/Tokyo date -d "$started" +%F)/duck"
    mkdir -p "$dir"
    docker logs --timestamps crane-duck-tracker >"$dir/$name.duck.log" 2>&1 || true
}

case "$COMPOSE_COMMAND" in
up | down | stop | restart | rm | kill | run | create) save_duck_logs ;;
esac
# bind mount 元が無いと Docker が root で作り、UID 1000 のコンテナが書けなくなる。
case "$COMPOSE_COMMAND" in
up | run | create) mkdir -p "$CRANE_SSL_LOG_DIR" "$CRANE_DUCK_LOG_DIR" ;;
esac

"${compose[@]}" "${DOCKER_ARGS[@]}"
