#!/usr/bin/env bash
# 目的: dev Compose のコメントだけで Crane に追跡結果を送るサービスが切り替わることを調べる。
# 期待: Duck は既定で無効。Duck 単独でも自動審判は維持し、内部追跡は公開ポートから分ける。
# docker compose config のみを使い、コンテナも実機通信も起動しない。
set -euo pipefail
root=$(cd "$(dirname "$0")/.." && pwd)
work=$(mktemp -d)
trap 'rm -rf -- "$work"' EXIT
cd "$work"
mkdir -p docker/dev docker/config scripts
cp "$root/docker/config/ssl-recorder-feedback.example.json" docker/config/
cp "$root/docker/config/ssl-recorder-feedback.example.json" "$work/field feedback.json"
compose=docker/dev/docker-compose.yaml
cp "$root/$compose" "$compose"
cp "$root/scripts/docker-dev.sh" "$root/scripts/dev-tracker-selection.sh" scripts/
unset DOCKER_CONTEXT DUCK_TRACKER_IMAGE DUCK_TRACKER_REVISION COMPOSE_PROFILES
unset CRANE_TRACKER_LAYOUT CRANE_ERFORCE_PORT CRANE_DUCK_PORT CRANE_GC_TRACKER_PORT CRANE_SSL_TRACKER_PORT
unset TRACKER_PORT VISION_PORT REFEREE_PORT DUCK_REAL_EXCLUSIVE
unset SSL_LOG_RECORDER_IMAGE SSL_RECORDER_FEEDBACK_CONFIG SSL_LOG_RECORDER_PULL_POLICY
export DOCKER_HOST="unix://$work/no-daemon.sock"

# x- で始まる未選択の定義を除き、実際に起動するサービスの設定だけを検査する。
resolved() {
    bash scripts/docker-dev.sh "$1" config "$2" | sed -n '/^services:$/,/^[^ ]/p'
}
# Composeで展開した引数と読取専用マウントを対にして検証する。実機通信は不要。
check_recorder_inputs() {
    local file=$1 mode=${2:-} input arg source image custom
    local -a render=(docker compose --env-file /dev/null -f "$file")
    if [[ -n $mode ]]; then
        render=(bash scripts/docker-dev.sh "$mode")
    fi
    for input in "" "$work/field feedback.json"; do
        arg="-feedback-config=${input:+/recorder/feedback.json}"
        source=${input:-$(realpath "$(dirname "$file")/../config/ssl-recorder-feedback.example.json")}
        custom=${input:+ghcr.io/ibis-ssl/ssl-log-recorder:sha-0000000000000000000000000000000000000000}
        image=${custom:-ghcr.io/ibis-ssl/ssl-log-recorder:latest}
        if ! SSL_RECORDER_FEEDBACK_CONFIG="$input" SSL_LOG_RECORDER_IMAGE="$custom" \
            "${render[@]}" config --format json ssl-log-recorder |
            sed -n '/^{/,$p' |
            jq -es --arg arg "$arg" --arg source "$source" --arg image "$image" '
                length == 1 and (.[0].services["ssl-log-recorder"] |
                    .image == $image and .pull_policy == "always" and .network_mode == "host" and .working_dir == "/logs" and
                    (.command | index($arg) != null) and
                    any(.volumes[]; .target == "/recorder/feedback.json" and .source == $source and
                        .type == "bind" and .read_only and (.bind.create_host_path != true)))' >/dev/null; then
            echo "SSLレコーダーの構成が不正: ${mode:-TIGERs}, feedback=$([[ -n $input ]] && echo on || echo off)" >&2
            return 1
        fi
    done
    SSL_LOG_RECORDER_IMAGE=crane-test-recorder:local SSL_LOG_RECORDER_PULL_POLICY=never \
        "${render[@]}" config --format json ssl-log-recorder |
        sed -n '/^{/,$p' |
        jq -es 'length == 1 and (.[0].services["ssl-log-recorder"] |
            .image == "crane-test-recorder:local" and .pull_policy == "never")' >/dev/null
    image="ghcr.io/ibis-ssl/ssl-log-recorder@sha256:$(printf '%064d' 0)"
    SSL_LOG_RECORDER_IMAGE="$image" \
        "${render[@]}" config --format json ssl-log-recorder |
        sed -n '/^{/,$p' |
        jq -es --arg image "$image" 'length == 1 and (.[0].services["ssl-log-recorder"] |
            .image == $image and .pull_policy == "always")' >/dev/null
}
check_tracking() {
    local mode=$1 tracker=$2 gc=$3
    if [[ $tracker != none ]]; then
        resolved "$mode" autoref-erforce >ref
        grep -A1 -- '--tracker-port' ref | grep -Fq "\"$tracker\""
    else
        tracker=11010
    fi
    resolved "$mode" ssl-game-controller >controller
    resolved "$mode" ssl-log-recorder >recorder
    grep -A1 -- '-trackerAddress' controller | grep -Fq "224.5.23.2:$gc"
    grep -A1 -- '-vision-tracker-address' recorder | grep -Fq "224.5.23.2:$tracker"
}
for mode in sim real; do
    bash scripts/docker-dev.sh "$mode" config --services >services
    ! grep -qx duck-tracker services || exit 1
    check_recorder_inputs "$compose" "$mode"
done
check_tracking sim 11010 11010
check_tracking real 10010 11010

# local の版未指定で未選択の起動や停止まで拒否しない。実際に起動はしない。
# サービス名だけ本物の Compose で解決し、ネットワーク設定と操作コマンドは記録だけにする。
mkdir stub
export COMPOSE_CLI
COMPOSE_CLI=$(command -v docker)
printf '#!/bin/sh\nexit 0\n' >stub/sudo
cat >stub/docker <<'EOF'
#!/usr/bin/env bash
if [[ ${TEST_BLOCK_ALL_DOCKER:-false} == true ]]; then
    echo 'Docker must not be called' >&2
    exit 97
fi
if [[ $1 == inspect ]]; then
    printf '%s\n' "${TEST_ACTIVE_STATE:-}"
    exit 0
fi
if [[ " $* " == *" ps "* && " $* " == *" -q "* ]]; then
    printf '%s\n' "${TEST_ACTIVE_IDS:-}"
    exit 0
fi
if [[ " $* " == *" ps "* && " $* " == *" --services "* ]]; then
    printf '%s\n' "${TEST_RUNNING_SERVICES:-}"
    exit 0
fi
if [[ " $* " == *" config --services "* || " $* " == *" config autoref-erforce "* ]]; then
    exec "$COMPOSE_CLI" "$@"
fi
echo "stub: $*"
EOF
chmod +x stub/docker stub/sudo
bash "$root/scripts/test-tracker-comments.sh" "$root" "$work"
local_command() {
    PATH="$work/stub:$PATH" DUCK_TRACKER_IMAGE=local bash scripts/docker-dev.sh "$@" >out 2>&1
}
local_command sim up
grep -q '^stub: .* up$' out
local_command real config --services
# 目的: 従来の実機起動にも誤って専用 LAN の確認を要求しない。
local_command real --minimal up
grep -q '^stub: .* up ssl-game-controller ssl-vision-client web-debugger$' out
local_command real -p ssl-game-controller up
grep -q '^stub: .* -p ssl-game-controller up$' out
check_recording_modes() {
    local mode started
    local_command sim --manual-tracker up -d
    started=$(grep '^stub: .* up ' out)
    [[ " $started " == *' ssl-log-recorder '* ]]
    [[ " $started " != *' duck-tracker '* && " $started " != *' autoref-erforce '* ]]
    for mode in sim real; do
        PATH="$work/stub:$PATH" DUCK_REAL_EXCLUSIVE=1 bash scripts/docker-dev.sh "$mode" --minimal up >out 2>&1
        started=$(grep '^stub: .* up ' out)
        [[ " $started " != *' ssl-log-recorder '* ]]
    done
}
check_recording_modes
select_duck() {
    if [[ $1 == duck-only ]]; then
        sed -e 's/^    - \*erforce-tracking$/    # - *erforce-tracking/' \
            -e 's/^    # - \*duck-tracking$/    - *duck-tracking/' "$root/$compose" >"$compose"
    else
        sed 's/^    # - \*duck-tracking$/    - *duck-tracking/' "$root/$compose" >"$compose"
    fi
}
select_duck duck-tracking
check_tracking sim 11011 11011
check_tracking real 10010 10010
local_command sim down
grep -q '^stub: .* down$' out
local_command real stop
grep -q '^stub: .* stop$' out
local_command sim up autoref-erforce
grep -q '^stub: .* up autoref-erforce$' out
for mode in sim real; do
    if local_command "$mode" up; then
        echo "Duck のローカル版を版未指定で起動できてしまいました。" >&2
        exit 1
    fi
    grep -q 'DUCK_TRACKER_REVISION' out
done
for mode in sim real; do
    bash scripts/docker-dev.sh "$mode" config --services >services
    grep -qx autoref-erforce services
    [[ $(grep -cx duck-tracker services) == 1 ]]
    resolved "$mode" duck-tracker >"resolved_${mode}"
    grep -q 'Publish__Port: "11010"' "resolved_${mode}"
    grep -q 'image: ghcr.io/ibis-ssl/duck-tracker:main' "resolved_${mode}"
    grep -q 'pull_policy: always' "resolved_${mode}"
done
grep -q 'Tracker__ActiveProfileName: sim' resolved_sim
grep -q 'VisionReceiver__Port: "10020"' resolved_sim
grep -q 'Tracker__ActiveProfileName: default' resolved_real
grep -q 'VisionReceiver__Port: "10006"' resolved_real
grep -q 'Tracker__Profiles__default__Publish__MulticastAddress: 224.5.23.2' resolved_real
(
    export DUCK_TRACKER_REVISION=test
    resolved sim duck-tracker >local_resolved
)
grep -q 'image: duck-tracker:test' local_resolved
grep -q 'pull_policy: never' local_resolved
digest=ghcr.io/ibis-ssl/duck-tracker@sha256:$(printf '%064d' 1)
DUCK_TRACKER_IMAGE="$digest" resolved sim duck-tracker >fixed
grep -Fq "image: $digest" fixed
grep -q 'pull_policy: missing' fixed

# 目的: Duck 単独でも自動審判を維持し、GC・SSL ログは Duck を購読する。
# 期待: 併用時だけ ER-Force の追跡結果を公開し、実機は専用 LAN 確認前に止まる。
for selected in duck-tracking duck-only; do
    select_duck "$selected"
    check_recording_modes
    for mode in sim real; do
        check_recorder_inputs "$compose" "$mode"
        bash scripts/docker-dev.sh "$mode" config --services >services
        [[ $(grep -cx duck-tracker services) == 1 ]]
        if [[ $selected == duck-only ]]; then
            grep -qx autoref-erforce services
            resolved "$mode" autoref-erforce >private-ref
            grep -A1 -- '--tracker-port' private-ref | grep -Fq '"11019"'
            check_tracking "$mode" none 11010
        fi
        if [[ $mode == sim ]]; then
            local_command sim up -d --no-deps --force-recreate ssl-log-recorder
            grep -q '^stub: .* up -d --no-deps --force-recreate ssl-log-recorder$' out
        fi
        if [[ $mode == real ]]; then
            # 目的: プロジェクト名やログ表示先がサービス名でも、起動対象の指定とは限らない。
            # 期待: 全体起動は専用 LAN の確認が必要。参照・停止と他サービスの明示起動は妨げない。
            for operation in up start restart 'up -d --no-deps --force-recreate duck-tracker' 'up --attach ssl-game-controller' \
                'up --no-attach ssl-game-controller' '-p ssl-game-controller up' \
                '--project-name ssl-game-controller up' 'up --no-deps' \
                'up --attach=ssl-game-controller' 'up --unknown-option ssl-game-controller'; do
                read -r -a args <<<"$operation"
                if PATH="$work/stub:$PATH" bash scripts/docker-dev.sh real "${args[@]}" >out 2>&1; then
                    echo "実機の Duck 起動が専用 LAN の確認なしに通りました: $operation" >&2
                    exit 1
                fi
                grep -q 'DUCK_REAL_EXCLUSIVE' out
            done
            local_command real up -d --no-deps --force-recreate ssl-log-recorder
            grep -q '^stub: .* up -d --no-deps --force-recreate ssl-log-recorder$' out
            local_command real up -d ssl-game-controller
            local_command real up --no-deps ssl-game-controller
            local_command real -p ssl-game-controller up ssl-vision-client
            local_command real --project-name example up -d ssl-game-controller
            local_command real up --attach ssl-game-controller ssl-game-controller
            local_command real -p ssl-game-controller down
            local_command real logs duck-tracker
            PATH="$work/stub:$PATH" bash scripts/docker-dev.sh sim up --attach ssl-game-controller >out 2>&1
            grep -q '^stub: .* up --attach ssl-game-controller$' out
        fi
        PATH="$work/stub:$PATH" DUCK_REAL_EXCLUSIVE=1 bash scripts/docker-dev.sh "$mode" --minimal up >out 2>&1
        grep -q '^stub: .* duck-tracker' out
        grep -q '^stub: .* autoref-erforce' out
    done
done
check_recorder_inputs "$root/docker/match-vs-tigers/docker-compose.yaml"
for scenario in docker-compose.yaml docker-compose.local.yaml; do
    CRANE_TAG=config-test "$COMPOSE_CLI" compose --env-file /dev/null --profile "*" \
        -f "$root/docker/scenario/$scenario" config --services >services
    ! grep -qx ssl-log-recorder services || exit 1
done
echo 'SSLログ: 通常の録画14構成、手動トラッカー3構成、録画しない8構成を確認'
