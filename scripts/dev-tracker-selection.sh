# docker-dev.sh の sim / real 切替。配信元を選ぶ正本は Compose の services。
tracker_project_arguments() {
    TRACKER_PROJECT_ARGS=()
    local arg after_command=false
    set -- "${DOCKER_ARGS[@]}"
    while (($#)); do
        arg=$1
        shift
        if [[ $after_command == true && $COMPOSE_COMMAND == run ]]; then break; fi
        case "$arg" in
        "$COMPOSE_COMMAND") after_command=true ;;
        -p | --project-name | --project-directory | --workdir | --env-file | -f | --file)
            if [[ $after_command == true ]]; then
                echo "プロジェクト指定は Compose サブコマンドの前に置いてください。" >&2
                return 2
            fi
            (($#)) || return 2
            TRACKER_PROJECT_ARGS+=("$arg" "$1")
            shift
            ;;
        -p?* | --project-name=* | --project-directory=* | --workdir=* | --env-file=* | -f?* | --file=*)
            if [[ $after_command == true ]]; then
                echo "プロジェクト指定は Compose サブコマンドの前に置いてください。" >&2
                return 2
            fi
            TRACKER_PROJECT_ARGS+=("$arg")
            ;;
        esac
    done
}

read_tracker_selection() {
    tracker_project_arguments
    local services er=false duck=false
    services=$("${compose[@]}" "${TRACKER_PROJECT_ARGS[@]}" config --services) || return 1
    # デフォルトと選択時で同じAutoRefコンテナを使う。サービスがあることと追跡の公開は別。
    local autoref role
    autoref=$("${compose[@]}" "${TRACKER_PROJECT_ARGS[@]}" config autoref-erforce) || return 1
    # config が残す x-* テンプレートではなく、有効な services 以下のラベルだけを読む。
    role=$(awk '/^services:$/ { services=1; next } /^[^ ]/ { services=0 }
        services && $1 == "org.ibis-ssl.crane.erforce-output:" {print $2}' <<<"$autoref")
    case "$role" in
    public) er=true ;;
    internal) ;;
    *)
        echo "AutoRefの配信設定をComposeから特定できません。" >&2
        return 1
        ;;
    esac
    if grep -Fxq duck-tracker <<<"$services"; then duck=true; fi

    # 公開ポートが異なる旧構成の録画を、同じ選択として再作成しない。
    CRANE_TRACKER_LAYOUT="$MODE:$TRACKER_PORT"
    local -a selected_outputs=()
    if [[ $MANUAL_TRACKER == true ]]; then
        CRANE_TRACKER_LAYOUT+=:manual
    else
        if [[ $duck == true ]]; then
            CRANE_TRACKER_LAYOUT+=:duck
            selected_outputs+=(Duck)
        fi
        if [[ $er == true ]]; then
            CRANE_TRACKER_LAYOUT+=:erforce
            selected_outputs+=(ER-Force)
        fi
    fi
    CRANE_PUBLISHERS="${selected_outputs[*]:-なし}"
    export CRANE_TRACKER_LAYOUT
}

ensure_tracker_transition() {
    local -a active_states=(--status running --status restarting --status paused)
    case "$COMPOSE_COMMAND" in
    up | create | run) ;;
    start | restart) active_states=() ;;
    *) return 0 ;;
    esac
    local arg containers id state service layout
    for arg in "${DOCKER_ARGS[@]}"; do
        case "$arg" in
        --scale=duck-tracker=* | --scale=autoref-erforce=* | duck-tracker=* | autoref-erforce=*)
            echo "配信元は Compose の2行で選んでください。同じ配信先に複数個を起動しません。" >&2
            return 2
            ;;
        duck-tracker | autoref-erforce)
            if [[ $COMPOSE_COMMAND == run ]]; then
                echo "トラッカーを一時複製せず、コメントで選んだ構成を up してください。" >&2
                return 2
            fi
            ;;
        esac
    done
    containers=$("${compose[@]}" "${TRACKER_PROJECT_ARGS[@]}" --profile '*' ps --all --orphans "${active_states[@]}" -q) || return 1
    for id in $containers; do
        state=$(docker inspect --format '{{index .Config.Labels "com.docker.compose.service"}}|{{index .Config.Labels "org.ibis-ssl.crane.tracker-layout"}}' "$id") || return 1
        service=${state%%|*}
        layout=${state#*|}
        case "$service" in
        duck-tracker | autoref-erforce | ssl-game-controller | ssl-log-recorder) ;;
        *) continue ;;
        esac
        if [[ $layout == "$CRANE_TRACKER_LAYOUT" ]]; then continue; fi
        echo "稼働中または再開対象の $service ($id) は選択と異なります。録画を終了し、該当コンテナを明示的に停止してください。自動停止はしません。" >&2
        return 1
    done
}

# 初回だけ通常のViewer設定を複製し、trackedPortだけを変更する。以後の画面設定は保持する。
prepare_tracker_client() {
    local template=$1 target=$2 port=$3 tmp
    [[ ! -e $target ]] || return 0
    command -v jq >/dev/null || {
        echo "公開ポートを変更する場合は jq が必要です。" >&2
        return 1
    }
    mkdir -p -- "$(dirname "$target")" || return 1
    tmp=$(mktemp "${target}.XXXXXX") || return 1
    if jq -e --argjson port "$port" '.trackedPort = $port' "$template" >"$tmp" &&
        chmod --reference="$template" "$tmp" && { ln -- "$tmp" "$target" || [[ -f $target ]]; }; then
        rm -f -- "$tmp"
    else
        rm -f -- "$tmp"
        return 1
    fi
}
