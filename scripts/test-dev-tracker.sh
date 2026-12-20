#!/usr/bin/env bash
# 目的: dev Compose のコメントだけで Crane に追跡結果を送るサービスが切り替わることを調べる。
# 期待: Duck は既定で無効。Duck 単独なら自動審判なし、併用なら審判と SSL ログは ER-Force 側に分ける。
# docker compose config のみを使い、コンテナも実機通信も起動しない。
set -euo pipefail
root=$(cd "$(dirname "$0")/.." && pwd)
work=$(mktemp -d)
trap 'rm -rf -- "$work"' EXIT
cd "$work"
mkdir -p docker/dev scripts
compose=docker/dev/docker-compose.yaml
cp "$root/$compose" "$compose"
cp "$root/docker/dev/compose.tracker-selection.yaml" "$root/docker/dev/tracker-publishers.yaml" docker/dev/
cp "$root/scripts/docker-dev.sh" "$root/scripts/dev-tracker-selection.sh" scripts/
unset DOCKER_CONTEXT DUCK_TRACKER_IMAGE DUCK_TRACKER_REVISION COMPOSE_PROFILES
unset TRACKER_PORT VISION_PORT REFEREE_PORT DUCK_REAL_EXCLUSIVE
export DOCKER_HOST="unix://$work/no-daemon.sock"

# x- で始まる未選択の定義を除き、実際に起動するサービスの設定だけを検査する。
resolved() {
    bash scripts/docker-dev.sh "$1" config "$2" | sed -n '/^services:$/,/^[^ ]/p'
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
if [[ ${1:-} == inspect ]]; then
    echo "${TEST_ACTIVE_STATE:-}"; exit 0
fi
if [[ " $* " == *" ps "*" -q "* ]]; then
    echo "${TEST_ACTIVE_IDS:-}"; exit 0
fi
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
select_duck() {
    sed -e 's/^  <<: \*erforce-tracking$/  # <<: *erforce-tracking/' \
        -e "s/^  # <<: \\*$1$/  <<: *$1/" "$root/$compose" >"$compose"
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

# 目的: Duck 単独では自動審判を起動せず、GC・SSL ログも Duck を購読する。
# 期待: 併用時だけ ER-Force を追加し、実機はどちらも専用 LAN 確認前に止まる。
for selected in duck-tracking duck-only; do
    select_duck "$selected"
    for mode in sim real; do
        bash scripts/docker-dev.sh "$mode" config --services >services
        [[ $(grep -cx duck-tracker services) == 1 ]]
        if [[ $selected == duck-only ]]; then
            ! grep -qx autoref-erforce services || exit 1
            check_tracking "$mode" none 11010
        fi
        if [[ $mode == real ]]; then
            # 目的: プロジェクト名やログ表示先がサービス名でも、起動対象の指定とは限らない。
            # 期待: 全体起動は専用 LAN の確認が必要。参照・停止と他サービスの明示起動は妨げない。
            for operation in up start restart 'up --attach ssl-game-controller' \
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
        if [[ $selected == duck-only ]]; then
            ! grep -q '^stub: .* autoref-erforce' out || exit 1
        else
            grep -q '^stub: .* autoref-erforce' out
        fi
    done
done
# 追加の明示選択はネイティブ Compose プロファイル。古いアンカーの選択と独立する。
cp "$root/$compose" "$compose"
for mode in sim real; do
    if [[ $mode == sim ]]; then
        vision=10020
        erport=11011
    else
        vision=10006
        erport=10010
    fi
    for layout in duck erforce both reverse repeated; do
        case "$layout" in
        duck)
            args=(--tracker duck)
            aux=11010
            ;;
        erforce)
            args=(--tracker erforce)
            aux=$erport
            ;;
        both)
            args=(--tracker duck --tracker erforce)
            aux=$erport
            ;;
        reverse)
            args=(--tracker erforce --tracker duck)
            aux=$erport
            ;;
        repeated)
            args=(--tracker duck --tracker duck)
            aux=11010
            ;;
        esac
        named() { bash scripts/docker-dev.sh "$mode" "${args[@]}" "$@"; }
        selected_service() { named config "$1" | sed -n '/^services:$/,/^[^ ]/p'; }
        named config --services >services
        if [[ $layout == erforce ]]; then
            ! grep -qx duck-tracker services || exit 1
        else
            [[ $(grep -cx duck-tracker services) == 1 ]]
            selected_service duck-tracker >duck
            grep -q 'Publish__Port: "11010"' duck
            grep -q "VisionReceiver__Port: \"$vision\"" duck
            grep -q 'Tracker__SourceName: duck-crane' duck
        fi
        if [[ $layout == duck || $layout == repeated ]]; then
            ! grep -qx autoref-erforce services || exit 1
        else
            [[ $(grep -cx autoref-erforce services) == 1 ]]
            selected_service autoref-erforce >er
            grep -A1 -- '--tracker-port' er | grep -Fq "\"$erport\""
            grep -A1 -- '--vision-port' er | grep -Fq "\"$vision\""
            [[ $erport != 11010 ]]
        fi
        selected_service ssl-game-controller >controller
        selected_service ssl-log-recorder >recorder
        grep -A1 -- '-trackerAddress' controller | grep -Fq "224.5.23.2:$aux"
        grep -A1 -- '-vision-tracker-address' recorder | grep -Fq "224.5.23.2:$aux"
        grep -qx ssl-vision-client services
        printf 'profile %-8s %-7s: Vision %s, GC/SSL %s OK\n' "$mode" "$layout" "$vision" "$aux"
    done
done
for args in '--tracker typo' '--tracker' '--manual-tracker --tracker duck' '--tracker duck --profile tracker-erforce'; do
    read -r -a bad <<<"$args"
    if bash scripts/docker-dev.sh sim "${bad[@]}" config --services >out 2>&1; then exit 1; fi
done
COMPOSE_PROFILES=tracker-duck,tracker-erforce bash scripts/docker-dev.sh sim config --services >services
grep -qx duck-tracker services
grep -qx autoref-erforce services
if COMPOSE_PROFILES=tracker-duck bash scripts/docker-dev.sh sim --tracker erforce config --services >out 2>&1; then exit 1; fi

# 稼働中の別構成（録画中のレコーダーを含む）は勝手に停止・再作成しない。
for state in 'autoref-erforce|' 'duck-tracker|sim:duck' 'ssl-log-recorder|sim:duck'; do
    if TEST_ACTIVE_IDS=running TEST_ACTIVE_STATE="$state" PATH="$work/stub:$PATH" \
        bash scripts/docker-dev.sh sim --tracker duck --tracker erforce up -d >out 2>&1; then exit 1; fi
    grep -q '自動停止はしません' out
    ! grep -q '^stub: .* up' out || exit 1
done
if TEST_ACTIVE_IDS=running TEST_ACTIVE_STATE='duck-tracker|sim:duck' PATH="$work/stub:$PATH" \
    bash scripts/docker-dev.sh sim up -d >out 2>&1; then exit 1; fi
grep -q '自動停止はしません' out
TEST_ACTIVE_IDS=running TEST_ACTIVE_STATE='autoref-erforce|sim:duck:erforce' PATH="$work/stub:$PATH" \
    bash scripts/docker-dev.sh sim --tracker erforce --tracker duck up -d >out
grep -q '^stub: .* up -d$' out
if PATH="$work/stub:$PATH" bash scripts/docker-dev.sh sim --tracker duck up autoref-erforce >out 2>&1; then exit 1; fi
if PATH="$work/stub:$PATH" bash scripts/docker-dev.sh real --tracker duck up -d >out 2>&1; then exit 1; fi
grep -q 'DUCK_REAL_EXCLUSIVE' out
PATH="$work/stub:$PATH" bash scripts/docker-dev.sh real --tracker erforce --minimal up >out
grep -q '^stub: .* autoref-erforce' out
echo 'dev Compose のトラッカー選択: OK'
