#!/usr/bin/env bash
# test-dev-tracker.sh の隔離済み作業領域と Docker 記録スタブを使う。
set -euo pipefail
root=$1
work=$2
compose=docker/dev/docker-compose.yaml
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

# レコーダーだけが稼働中でも、別構成へ暗黙に切り替えたり、録画を再作成したりしない。
for operation in '--manual-tracker up -d' '--manual-tracker -d' '--minimal up -d ssl-vision-client' \
    '--workdir . up -d' '--workdir=. up -d' 'up -d --scale web-debugger=1' 'up -d --scale=web-debugger=1' 'run autoref-erforce' \
    'create' 'start autoref-erforce' 'restart' 'unpause' 'watch' 'scale web-debugger=1'; do
    read -r -a args <<<"$operation"
    for service in ssl-log-recorder ssl-game-controller; do
        if TEST_ACTIVE_IDS=running TEST_ACTIVE_STATE="$service|sim:erforce" PATH="$work/stub:$PATH" \
            bash scripts/docker-dev.sh sim "${args[@]}" >out 2>&1; then
            echo "異なる構成の $service が稼働中に $operation が通りました。" >&2
            exit 1
        fi
        grep -q '自動停止はしません' out
        ! grep -q '^stub: ' out || exit 1
    done
done
# 同じ構成で録画ツールのみ更新する手順。トラッカーは再起動しない。
TEST_ACTIVE_IDS=running TEST_ACTIVE_STATE='ssl-log-recorder|sim:duck:erforce' PATH="$work/stub:$PATH" \
    bash scripts/docker-dev.sh sim --tracker duck --tracker erforce up -d --no-deps --force-recreate ssl-log-recorder >out
grep -q '^stub: .* up -d --no-deps --force-recreate ssl-log-recorder$' out
for opt in '--scale duck-tracker=2' '--scale=duck-tracker=2' '--remove-orphans'; do
    read -r -a args <<<"$opt"
    if PATH="$work/stub:$PATH" bash scripts/docker-dev.sh sim --tracker duck up -d "${args[@]}" >out 2>&1; then exit 1; fi
done
echo '明示プロファイルと切替前の保護: OK'
