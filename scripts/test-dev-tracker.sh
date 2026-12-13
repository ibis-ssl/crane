#!/usr/bin/env bash
# 目的: dev Compose の 1 行だけで Crane の購読先が切り替わることを調べる。
# 期待: 既定は external。Duck を選んでも AutoRef を残し、実機と sim の出力を分ける。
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
sed "s|@DEV_COMPOSE@|$compose|" "$root/crane_bringup/dev-tracker.sh.in" >select.sh
unset DOCKER_CONTEXT DUCK_TRACKER_IMAGE DUCK_TRACKER_REVISION COMPOSE_PROFILES
export DOCKER_HOST="unix://$work/no-daemon.sock"

# 既定構成は Docker がなくても使える。他の作業コピーの選択を拾わない。
mkdir -p other/docker/dev
cp select.sh other/
cp "$compose" "other/$compose"
mkdir bin
printf '#!/bin/sh\nexit 97\n' >bin/docker
chmod +x bin/docker
[[ $(PATH="$work/bin:$PATH" bash select.sh 10020) == external ]]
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
sed -i 's/^  # duck-tracker:/  duck-tracker:/' "$compose"
[[ $(bash select.sh 10020) == duck_compose ]]
[[ $(bash select.sh 10006) == duck_compose ]]
[[ $(bash other/select.sh 10020) == external ]]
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
    bash scripts/docker-dev.sh "$mode" config duck-tracker >"$mode"
    grep -q 'pull_policy: always' "$mode"
done
grep -q 'Tracker__ActiveProfileName: sim' sim
grep -q 'VisionReceiver__Port: "10020"' sim
grep -q 'Tracker__ActiveProfileName: default' real
grep -q 'VisionReceiver__Port: "10006"' real
grep -q 'Tracker__Profiles__default__Publish__MulticastAddress: 127.0.0.1' real
DUCK_TRACKER_REVISION=test bash scripts/docker-dev.sh sim config duck-tracker >local
grep -q 'image: duck-tracker:test' local
grep -q 'pull_policy: never' local
digest=ghcr.io/ibis-ssl/duck-tracker@sha256:$(printf '%064d' 1)
DUCK_TRACKER_IMAGE="$digest" bash scripts/docker-dev.sh sim config duck-tracker >fixed
grep -Fq "image: $digest" fixed
grep -q 'pull_policy: missing' fixed

# 無効なプロファイルやソースのない環境では、以前の選択を持ち越さない。
sed -i '/^x-duck-tracker:/a\  profiles: [inactive]' "$compose"
[[ $(bash select.sh 10020) == external ]]
mv "$compose" "$compose.disabled"
[[ $(bash select.sh 10020) == external ]]
echo 'dev Compose のトラッカー選択: OK'
