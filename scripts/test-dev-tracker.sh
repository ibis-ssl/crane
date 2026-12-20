#!/usr/bin/env bash
# 目的: Compose のコメントで Duck だけを追加・除外できることを確認する。
# 期待: 既定では ER-Force と Duck が起動し、同じ宛先を使う。
# docker compose config のみを使い、コンテナも実機通信も起動しない。
set -euo pipefail
root=$(cd "$(dirname "$0")/.." && pwd)
work=$(mktemp -d)
trap 'rm -rf -- "$work"' EXIT
cd "$work"
mkdir -p docker/dev docker/config scripts
cp "$root/docker/config/ssl-recorder-feedback."{sim,real}.json docker/config/
cp "$root/docker/config/ssl-recorder-feedback.example.json" "$work/field feedback.json"
jq -e '.transport == "subscribe_sim" and .base_address == "127.0.0.1:12360"' \
    docker/config/ssl-recorder-feedback.sim.json >/dev/null
jq -e '.transport == "subscribe" and .base_address == "192.168.20.100:12360"' \
    docker/config/ssl-recorder-feedback.real.json >/dev/null
compose=docker/dev/docker-compose.yaml
sed 's/^    - \*duck-tracking/    # - *duck-tracking/' "$root/$compose" >"$compose"
cp "$root/scripts/docker-dev.sh" scripts/
unset DOCKER_CONTEXT DUCK_TRACKER_IMAGE DUCK_TRACKER_REVISION COMPOSE_PROFILES
unset TRACKER_PORT VISION_PORT REFEREE_PORT
unset CRANE_RECORDER_MODE SSL_LOG_RECORDER_FEEDBACK_ENABLED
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
        arg="-feedback-config=/recorder/feedback.json"
        source=${input:-$(realpath "$(dirname "$file")/../config/ssl-recorder-feedback.${mode:-sim}.json")}
        custom=${input:+ghcr.io/ibis-ssl/ssl-log-recorder:sha-0000000000000000000000000000000000000000}
        image=${custom:-ghcr.io/ibis-ssl/ssl-log-recorder:latest}
        if ! SSL_RECORDER_FEEDBACK_CONFIG="$input" SSL_LOG_RECORDER_IMAGE="$custom" \
            "${render[@]}" config --format json ssl-log-recorder |
            sed -n '/^{/,$p' |
            jq -es --arg arg "$arg" --arg source "$source" --arg image "$image" '
                length == 1 and (.[0].services["ssl-log-recorder"] |
                    .image == $image and .pull_policy == "always" and .network_mode == "host" and .working_dir == "/logs" and
                    .environment.SSL_LOG_RECORDER_FEEDBACK_ENABLED == "true" and
                    (.command | index($arg) != null) and
                    any(.volumes[]; .target == "/recorder/feedback.json" and .source == $source and
                        .type == "bind" and .read_only and (.bind.create_host_path != true)))' >/dev/null; then
            echo "SSLレコーダーの構成が不正: ${mode:-TIGERs}, config=${input:-default}" >&2
            return 1
        fi
    done
    SSL_LOG_RECORDER_FEEDBACK_ENABLED=false SSL_LOG_RECORDER_IMAGE=crane-test-recorder:local SSL_LOG_RECORDER_PULL_POLICY=never \
        "${render[@]}" config --format json ssl-log-recorder |
        sed -n '/^{/,$p' |
        jq -es 'length == 1 and (.[0].services["ssl-log-recorder"] |
            .environment.SSL_LOG_RECORDER_FEEDBACK_ENABLED == "false" and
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
check_tracking real 11010 11010

# Duck をコメントアウトした構成では、未指定の local 設定があっても従来どおり操作できる。
# local の版未指定で未選択の起動や停止まで拒否しない。実際に起動はしない。
# サービス名だけ本物の Compose で解決し、ネットワーク設定と操作コマンドは記録だけにする。
mkdir stub
export COMPOSE_CLI
COMPOSE_CLI=$(command -v docker)
printf '#!/bin/sh\nexit 0\n' >stub/sudo
cat >stub/docker <<'EOF'
#!/usr/bin/env bash
if [[ " $* " == *" config --services "* ]]; then
    exec "$COMPOSE_CLI" "$@"
fi
echo "stub: $*"
EOF
chmod +x stub/docker stub/sudo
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
        PATH="$work/stub:$PATH" bash scripts/docker-dev.sh "$mode" --minimal up >out 2>&1
        started=$(grep '^stub: .* up ' out)
        [[ " $started " != *' ssl-log-recorder '* ]]
    done
}
check_recording_modes
cp "$root/$compose" "$compose"
check_tracking sim 11010 11010
check_tracking real 11010 11010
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

for mode in sim real; do
    check_recorder_inputs "$compose" "$mode"
    TRACKER_PORT=12010 check_tracking "$mode" 12010 12010
    TRACKER_PORT=12010 resolved "$mode" duck-tracker | grep -q 'Publish__Port: "12010"'
    PATH="$work/stub:$PATH" bash scripts/docker-dev.sh "$mode" --minimal up >out 2>&1
    grep -q '^stub: .* duck-tracker' out
    if [[ $mode == sim ]]; then
        grep -q '^stub: .* autoref-erforce' out
    else
        ! grep -q '^stub: .* autoref-erforce' out || exit 1
    fi
done
check_recording_modes
check_recorder_inputs "$root/docker/match-vs-tigers/docker-compose.yaml"
for scenario in docker-compose.yaml docker-compose.local.yaml; do
    CRANE_TAG=config-test "$COMPOSE_CLI" compose --env-file /dev/null --profile "*" \
        -f "$root/docker/scenario/$scenario" config --services >services
    ! grep -qx ssl-log-recorder services || exit 1
done
echo 'SSLログとトラッカーのCompose構成を確認'
