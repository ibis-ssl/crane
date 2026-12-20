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
    --tracker | --tracker=*)
        echo "配信元は docker/dev/docker-compose.yaml の services でコメントを切り替えてください。" >&2
        exit 2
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
        --file | -f | --project-name | -p | --profile | --project-directory | --workdir | --env-file | --parallel | --progress | --ansi)
            skip_next=true
            continue
            ;;
        --file=* | --project-name=* | --profile=* | --project-directory=* | --workdir=* | --env-file=* | --parallel=* | --progress=* | --ansi=*)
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
# これらの別入口は Compose 自身がサービスを開始／再開する。sim/real の起動準備を迂回させない。
case "$COMPOSE_COMMAND" in
watch | scale | unpause)
    echo "$COMPOSE_COMMAND はこのスクリプトではサポートしません。選択済みの構成を up で起動してください。" >&2
    exit 2
    ;;
esac

compose=(docker compose -f "$COMPOSE_FILE")
# 開発用Composeの公開トラッカーは sim・real とも同じ宛先。
export TRACKER_PORT="${TRACKER_PORT:-11010}"
if ! [[ $TRACKER_PORT =~ ^[1-9][0-9]{0,4}$ ]] || ((TRACKER_PORT > 65535 || TRACKER_PORT == 11019)); then
    echo "TRACKER_PORT は 1～65535 で指定してください（11019 は非公開の自動審判用）。" >&2
    exit 2
fi
if [[ $MODE == "sim" ]]; then
    compose+=(--profile sim-erforce)
    export DUCK_TRACKER_PROFILE=sim
else
    export DUCK_TRACKER_PROFILE=default VISION_PORT=10006 REFEREE_PORT=10003
fi

# 生Visionと追跡は同じマルチキャストグループを使うため、同じポートには配信できない。
if [[ $TRACKER_PORT == "${VISION_PORT:-10020}" ]]; then
    echo "TRACKER_PORT が生Visionのポート ($TRACKER_PORT) と同じです。別の番号を選んでください。" >&2
    exit 2
fi
# 既定以外は元のViewer設定に書き込まない。モードと公開ポートごとに設定を保存する。
client_template="docker/dev/ssl-vision-client-config.${MODE}.json"
export CRANE_VISION_CLIENT_CONFIG="./ssl-vision-client-config.${MODE}.json"
if [[ $TRACKER_PORT != 11010 ]]; then
    CRANE_VISION_CLIENT_CONFIG="./.tracker-client/${MODE}-${TRACKER_PORT}.json"
fi

# コメントで有効な配信元を Compose 自身に解決させる。起動の引数に選択状態を持たない。
source "$SCRIPT_DIR/dev-tracker-selection.sh"
read_tracker_selection

# 変更を伴わない照会や、他のサービスだけの起動を Duck のガードで止めない。
targets_duck() {
    local services arg targeted=false
    services=$("${compose[@]}" "${TRACKER_PROJECT_ARGS[@]}" config --services) || exit 1
    grep -qx duck-tracker <<<"$services" || return 1
    if [[ $MINIMAL == true && $COMPOSE_COMMAND == up ]]; then
        return 0
    fi
    # 他サービスだけと確定できる単純な指定だけを除外する。
    # -p のプロジェクト名や --attach の表示先は、起動対象ではない。
    set -- "${DOCKER_ARGS[@]}"
    while (($#)); do
        arg=$1
        shift
        case "$arg" in
        "$COMPOSE_COMMAND" | -d | --detach | --no-deps | --force-recreate) continue ;;
        -p | --project-name | --attach | --no-attach)
            (($#)) || return 0
            shift
            continue
            ;;
        --project-name=* | --attach=* | --no-attach=*) continue ;;
        duck-tracker | -*) return 0 ;;
        esac
        grep -Fxq -- "$arg" <<<"$services" || return 0
        targeted=true
    done
    # 起動対象の指定を省略すると、有効なサービスがすべて選ばれる。
    [[ $targeted == false ]]
}

ensure_tracker_transition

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

    running_services=$("${compose[@]}" ps --all --status running --status restarting --status paused --services) || exit 1
    if grep -xEq 'duck-tracker|autoref-erforce' <<<"$running_services"; then
        echo "既存のトラッカーを停止してから再実行してください。./scripts/docker-dev.sh sim ps --all で確認し、対象だけを docker stop <コンテナ名> で停止します。" >&2
        exit 1
    fi

    services=$("${compose[@]}" "${TRACKER_PROJECT_ARGS[@]}" config --services) || exit 1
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

case "$COMPOSE_COMMAND" in
up | run | start | restart | create | pull)
    if [[ $MANUAL_TRACKER == false ]] && targets_duck; then
        if [[ $COMPOSE_COMMAND != start && $COMPOSE_COMMAND != restart && ${DUCK_TRACKER_IMAGE:-} == local && -z ${DUCK_TRACKER_REVISION:-} ]]; then
            echo "Duck をローカル版で起動するには DUCK_TRACKER_REVISION が必要です。" >&2
            exit 1
        fi
    fi
    ;;
esac

# config/ps/down 等の読み取り・停止や、録画保護で拒否した操作ではファイルを作らない。
case "$COMPOSE_COMMAND" in
up | run | create | start | restart)
    if [[ $TRACKER_PORT != 11010 ]]; then
        prepare_tracker_client "$client_template" "docker/dev/$CRANE_VISION_CLIENT_CONFIG" "$TRACKER_PORT"
    fi
    ;;
esac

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
    if sudo "$REPO_ROOT/scripts/setup-multicast.sh"; then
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
echo "Composeで選択した追跡出力: $CRANE_PUBLISHERS"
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

# 公開済みの main だけ毎回確認し、ローカル版は取得しない。
if [[ ${DUCK_TRACKER_IMAGE:-local} == local && -n ${DUCK_TRACKER_REVISION:-} ]]; then
    export DUCK_TRACKER_IMAGE="duck-tracker:$DUCK_TRACKER_REVISION"
    export DUCK_TRACKER_PULL_POLICY=never
elif [[ ${DUCK_TRACKER_IMAGE:-} == local ]]; then
    export DUCK_TRACKER_PULL_POLICY=never
elif [[ -n ${DUCK_TRACKER_IMAGE:-} && $DUCK_TRACKER_IMAGE != ghcr.io/ibis-ssl/duck-tracker:main ]]; then
    export DUCK_TRACKER_PULL_POLICY=missing
else
    export DUCK_TRACKER_PULL_POLICY=always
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
    services=$("${compose[@]}" "${TRACKER_PROJECT_ARGS[@]}" config --services)
    if grep -qx autoref-erforce <<<"$services" && { [[ $MODE == sim ]] || grep -qx duck-tracker <<<"$services"; }; then
        DOCKER_ARGS+=("autoref-erforce")
    fi
    if grep -qx duck-tracker <<<"$services"; then
        DOCKER_ARGS+=("duck-tracker")
    fi
fi

"${compose[@]}" "${DOCKER_ARGS[@]}"
