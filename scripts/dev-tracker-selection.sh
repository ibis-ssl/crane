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
    # 配信元 / 購読者を起動・再作成する可能性のある操作だけを監査する。
    # 表示・pull・利用者自身が選んだ停止操作には Docker の照会を追加しない。
    case "$COMPOSE_COMMAND" in
    up) ;;
    create | run | start | restart | unpause | watch | scale)
        if [[ $named == true ]]; then
            echo "選択した配信設定を反映するには --tracker と up を使用してください。" >&2
            return 2
        fi
        ;;
    *) return 0 ;;
    esac

    local -a project_args=() active_states=(--status running --status restarting --status paused)
    local arg containers id state service layout after_command=false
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
            project_args+=("$arg" "$1")
            shift
            ;;
        -p?* | --project-name=* | --project-directory=* | --workdir=* | --env-file=* | -f?* | --file=*)
            if [[ $after_command == true ]]; then
                echo "プロジェクト指定は Compose サブコマンドの前に置いてください。" >&2
                return 2
            fi
            project_args+=("$arg")
            ;;
        --scale | --scale=* | --remove-orphans)
            if [[ $named == true ]]; then
                echo "--tracker 起動では配信元の多重化や他サービスの削除は行いません。" >&2
                return 2
            fi
            ;;
        duck-tracker | autoref-erforce)
            # 非選択のプロファイルでもサービス名指定では暗黙に起動し得る。
            if [[ $named == true ]] && { [[ $arg == duck-tracker && $SELECT_DUCK == false ]] ||
                [[ $arg == autoref-erforce && $SELECT_ERFORCE == false ]]; }; then
                echo "$arg は --tracker で選択されていません。" >&2
                return 2
            fi
            ;;
        esac
    done
    # start/restart は停止済みコンテナの古い配信設定もそのまま再開する。
    if [[ $COMPOSE_COMMAND == start || $COMPOSE_COMMAND == restart ]]; then active_states=(); fi

    # プロジェクト内の稼働中・再起動中・一時停止中の配信元と購読者を確認する。
    # 別構成の残存配信による同一ポートへの混在や、動作中の録画の自動再作成を避ける。
    containers=$("${compose[@]}" "${project_args[@]}" --profile '*' ps --all --orphans \
        "${active_states[@]}" -q) || return 1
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
