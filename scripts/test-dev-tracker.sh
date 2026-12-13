#!/usr/bin/env bash
# 目的: dev Compose のコメントだけで Crane に追跡結果を送るサービスが切り替わることを調べる。
# 期待: Duck は既定で無効。選択時の 11010 は Duck 専用で、審判と録画には ER-Force が送る。
# docker compose config のみを使い、コンテナも実機通信も起動しない。
set -euo pipefail
root=$(cd "$(dirname "$0")/.." && pwd)
work=$(mktemp -d)
trap 'rm -rf -- "$work"' EXIT
cd "$work"
mkdir -p docker/dev scripts
compose=docker/dev/docker-compose.yaml
cp "$root/$compose" "$compose"
cp "$root/scripts/docker-dev.sh" scripts/
unset DOCKER_CONTEXT DUCK_TRACKER_IMAGE DUCK_TRACKER_REVISION COMPOSE_PROFILES
unset TRACKER_PORT VISION_PORT REFEREE_PORT
export DOCKER_HOST="unix://$work/no-daemon.sock"

# x- で始まる未選択の定義を除き、実際に起動するサービスの設定だけを検査する。
resolved() {
    bash scripts/docker-dev.sh "$1" config "$2" | sed -n '/^services:$/,/^[^ ]/p'
}
check_tracking() {
    local mode=$1 tracker=$2 gc=$3
    resolved "$mode" autoref-erforce >ref
    resolved "$mode" ssl-game-controller >controller
    resolved "$mode" ssl-log-recorder >recorder
    grep -A1 -- '--tracker-port' ref | grep -Fq "\"$tracker\""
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
sed -i -e 's/^  <<: \*erforce-tracking$/  # <<: *erforce-tracking/' -e 's/^  # <<: \*duck-tracking$/  <<: *duck-tracking/' "$compose"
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
    resolved "$mode" duck-tracker >"$mode"
    grep -q 'Publish__Port: "11010"' "$mode"
    grep -q 'image: ghcr.io/ibis-ssl/duck-tracker:main' "$mode"
    grep -q 'pull_policy: always' "$mode"
done
grep -q 'Tracker__ActiveProfileName: sim' sim
grep -q 'VisionReceiver__Port: "10020"' sim
grep -q 'Tracker__ActiveProfileName: default' real
grep -q 'VisionReceiver__Port: "10006"' real
grep -q 'Tracker__Profiles__default__Publish__MulticastAddress: 127.0.0.1' real
DUCK_TRACKER_REVISION=test resolved sim duck-tracker >local
grep -q 'image: duck-tracker:test' local
grep -q 'pull_policy: never' local
digest=ghcr.io/ibis-ssl/duck-tracker@sha256:$(printf '%064d' 1)
DUCK_TRACKER_IMAGE="$digest" resolved sim duck-tracker >fixed
grep -Fq "image: $digest" fixed
grep -q 'pull_policy: missing' fixed

echo 'dev Compose のトラッカー選択: OK'
