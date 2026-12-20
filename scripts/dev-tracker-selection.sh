# scripts/docker-dev.sh のトラッカー構成選択と切り替え前確認。
read_tracker_profiles() {
    local -a profiles=()
    local profile env_duck=false env_erforce=false
    IFS=, read -r -a profiles <<<"${COMPOSE_PROFILES:-}"
    for profile in "${profiles[@]}"; do
        case "$profile" in
        tracker-duck) env_duck=true ;;
        tracker-erforce) env_erforce=true ;;
        esac
    done
    if [[ $SELECT_DUCK == false && $SELECT_ERFORCE == false ]]; then
        SELECT_DUCK=$env_duck
        SELECT_ERFORCE=$env_erforce
    elif [[ ($env_duck == true && $SELECT_DUCK == false) || ($env_erforce == true && $SELECT_ERFORCE == false) ]]; then
        echo "COMPOSE_PROFILES と --tracker の選択が異なります。" >&2
        return 2
    fi
}

configure_tracker_selection() {
    if [[ $MANUAL_TRACKER == true ]]; then
        echo "--manual-tracker と --tracker は併用できません。" >&2
        return 2
    fi
    # 外部の profile/compose ファイルで宣言した集合と実際の起動集合を食い違わせない。
    case ",${COMPOSE_PROFILES:-}," in
    *,\*,*)
        echo "トラッカーの選択は --tracker にまとめてください。" >&2
        return 2
        ;;
    esac
    local arg
    for arg in "${DOCKER_ARGS[@]}"; do
        case "$arg" in
        -f | -f?* | --file | --file=* | --profile | --profile=*)
            echo "--tracker と --file / --profile は併用できません。" >&2
            return 2
            ;;
        esac
    done
    compose+=(-f docker/dev/compose.tracker-selection.yaml)
    if [[ $MODE == sim ]]; then
        export DUCK_AUTOREF_PORT=11011
    else
        export DUCK_AUTOREF_PORT=10010
    fi
    CRANE_TRACKER_LAYOUT="$MODE"
    export CRANE_AUX_TRACKER_PORT=11010
    if [[ $SELECT_DUCK == true ]]; then
        compose+=(--profile tracker-duck)
        CRANE_TRACKER_LAYOUT+=:duck
    fi
    if [[ $SELECT_ERFORCE == true ]]; then
        compose+=(--profile tracker-erforce)
        CRANE_TRACKER_LAYOUT+=:erforce
        export CRANE_AUX_TRACKER_PORT="$DUCK_AUTOREF_PORT"
    fi
    export CRANE_TRACKER_LAYOUT
}

ensure_tracker_transition() {
    local named=false
    [[ $SELECT_DUCK == false && $SELECT_ERFORCE == false ]] || named=true
    case "$COMPOSE_COMMAND" in
    run | start | restart)
        if [[ $named == true ]]; then
            echo "選択した配信設定を反映するには --tracker と up を使用してください。" >&2
            return 2
        fi
        return 0
        ;;
    up) ;;
    *) return 0 ;;
    esac

    local -a project_args=()
    local arg containers id state service layout other_service=false changed_service=false
    set -- "${DOCKER_ARGS[@]}"
    while (($#)); do
        arg=$1
        shift
        case "$arg" in
        -p | --project-name | --project-directory | --env-file | -f | --file)
            (($#)) || return 2
            project_args+=("$arg" "$1")
            shift
            ;;
        -p?* | --project-name=* | --project-directory=* | --env-file=* | -f?* | --file=*) project_args+=("$arg") ;;
        up | -d | --detach | --no-deps | --no-build | --wait | --force-recreate) ;;
        --attach | --no-attach | --wait-timeout | --timeout | -t)
            (($#)) || return 2
            shift
            ;;
        --attach=* | --no-attach=* | --wait-timeout=* | --timeout=*) ;;
        duck-tracker | autoref-erforce | ssl-game-controller | ssl-log-recorder) changed_service=true ;;
        -*) [[ $named == false ]] || {
            echo "明示選択の起動は --tracker 名前 [...] up [-d] で行います。" >&2
            return 2
        } ;;
        *) other_service=true ;;
        esac
    done
    # 特定サービスを明示すると Compose はそのプロファイルを暗黙に有効化する。
    # 明示選択では集合を一括で起動し、異なる配信元を追加する経路を作らない。
    if [[ $named == true && ($other_service == true || $changed_service == true) ]]; then
        echo "--tracker で起動元を選んだ場合は up にサービス名を渡さないでください。" >&2
        return 2
    fi
    if [[ $named == false && $other_service == true && $changed_service == false ]]; then return 0; fi

    # プロジェクト内の稼働中・再起動中・一時停止中の配信元と購読者を確認する。
    # 別構成の残存配信による同一ポートへの混在や、動作中の録画の自動再作成を避ける。
    containers=$("${compose[@]}" "${project_args[@]}" --profile '*' ps --all --orphans \
        --status running --status restarting --status paused -q) || return 1
    for id in $containers; do
        state=$(docker inspect --format '{{index .Config.Labels "com.docker.compose.service"}}|{{index .Config.Labels "org.ibis-ssl.crane.tracker-layout"}}' "$id") || return 1
        service=${state%%|*}
        layout=${state#*|}
        case "$service" in
        duck-tracker | autoref-erforce | ssl-game-controller | ssl-log-recorder) ;;
        *) continue ;;
        esac
        if [[ $named == true && $layout == "$CRANE_TRACKER_LAYOUT" ]] || [[ $named == false && -z $layout ]]; then continue; fi
        echo "稼働中の $service ($id) は選択と異なります。対象を明示的に停止してから再実行してください。自動停止はしません。" >&2
        return 1
    done
}
