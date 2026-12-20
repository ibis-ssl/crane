#!/usr/bin/env bash
# GitHub の隔離ランナーで本物の Compose に録画サービスの代役を作り、
# 旧構成への遷移で既存コンテナが止まらず、同じ構成の明示更新だけが届くことを確認する。
set -euo pipefail
root=$(cd "$(dirname "$0")/.." && pwd)
work=$(mktemp -d)
cd "$work"
project=tracker-transition-$(basename "$work" | tr '[:upper:].' '[:lower:]-')
image="local/$project:test"
export COMPOSE_PROJECT_NAME="$project" TEST_RECORDER_IMAGE="$image"
base=(docker compose -p "$project" -f docker/dev/docker-compose.yaml)
cleanup() {
    "${base[@]}" down --remove-orphans >/dev/null 2>&1 || true
    docker image rm "$image" >/dev/null 2>&1 || true
    rm -rf -- "$work"
}
trap cleanup EXIT
mkdir -p docker/dev scripts build
cp "$root/scripts/docker-dev.sh" "$root/scripts/dev-tracker-selection.sh" scripts/
# 実フィールド、特権コンテナ、通信設定、外部イメージは用いない。
printf '#!/bin/sh\nexit 0\n' >scripts/setup-multicast.sh
chmod +x scripts/setup-multicast.sh
printf '#include <unistd.h>\nint main(void) { for (;;) pause(); }\n' | cc -static -s -x c - -o build/hold
printf 'FROM scratch\nCOPY hold /hold\nENTRYPOINT ["/hold"]\n' >build/Dockerfile
docker build --network=none -t "$image" build >/dev/null
cat >docker/dev/docker-compose.yaml <<'YAML'
x-inert: &inert
  image: ${TEST_RECORDER_IMAGE}
  network_mode: none
  read_only: true
  labels:
    org.ibis-ssl.crane.tracker-layout: ${CRANE_TRACKER_LAYOUT:-compose}
services:
  autoref-erforce:
    <<: *inert
    labels:
      org.ibis-ssl.crane.erforce-output: public
  # duck-tracker: *inert
  ssl-log-recorder: *inert
YAML
CRANE_TRACKER_LAYOUT=sim:11010:duck:erforce "${base[@]}" up -d ssl-log-recorder
before=$("${base[@]}" ps -q ssl-log-recorder)
[[ -n $before ]]
for mode in 'sim up -d' 'sim --manual-tracker up -d' 'sim --minimal up -d' 'sim up -d --scale ssl-log-recorder=1' 'sim create'; do
    read -r -a args <<<"$mode"
    if bash scripts/docker-dev.sh "${args[@]}" >out 2>&1; then
        echo "録画中に $mode を許可しました。"
        exit 1
    fi
    grep -q '自動停止はしません' out
    [[ $("${base[@]}" ps -q ssl-log-recorder) == "$before" ]]
    [[ $(docker inspect -f '{{.State.Running}}' "$before") == true ]]
done
sed -i 's/^  # duck-tracker:/  duck-tracker:/' docker/dev/docker-compose.yaml
# 同じ配信元でも、公開ポートを書き換えて既存録画を再作成してはいけない。
if TRACKER_PORT=10010 bash scripts/docker-dev.sh sim up -d >out 2>&1; then exit 1; fi
grep -q '自動停止はしません' out
[[ $("${base[@]}" ps -q ssl-log-recorder) == "$before" ]]
[[ $(docker inspect -f '{{.State.Running}}' "$before") == true ]]
[[ ! -e docker/dev/.tracker-client ]] # 拒否後にViewerの設定も書き換えない。
bash scripts/docker-dev.sh sim up -d --no-deps --force-recreate ssl-log-recorder
after=$("${base[@]}" ps -q ssl-log-recorder)
[[ -n $after && $after != "$before" ]]
[[ $("${base[@]}" ps --services --status running) == ssl-log-recorder ]]
echo 'Docker Engine: 6 通りの別構成・別ポートへの切替で稼働中コンテナを維持・同一選択の明示更新だけを実行'
