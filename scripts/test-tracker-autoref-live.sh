#!/usr/bin/env bash
# 隔離したDockerネットワーク内で、実際のAutoRef・GC・Duckを標準sim設定で起動する。
# テスト用のVisionだけを送り、審判のTCP登録と、2ポートで受けた実パケットを別々に確認する。
set -euo pipefail
root=$(cd "$(dirname "$0")/.." && pwd)
work=$(mktemp -d)
project=autoref-split-${GITHUB_RUN_ID:-$$}-${GITHUB_RUN_ATTEMPT:-1}
lab=(docker compose -p "$project" -f "$work/lab.json")
cleanup() {
    result=$?
    if [[ -f $work/lab.json ]]; then
        if ((result != 0)); then "${lab[@]}" logs --no-color --tail 100 >&2 || true; fi
        "${lab[@]}" down --remove-orphans --timeout 5 >/dev/null 2>&1 || true
    fi
    rm -rf -- "$work"
}
trap cleanup EXIT
cd "$work"
mkdir -p docker/dev scripts gen
cp "$root/scripts/docker-dev.sh" "$root/scripts/dev-tracker-selection.sh" scripts/
# 仕様どおり2行のコメントだけを編集してDuck単独の通常構成を作る。
sed -e 's/^    - \*erforce-tracking$/    # - *erforce-tracking/' \
    -e 's/^    # - \*duck-tracking$/    - *duck-tracking/' \
    "$root/docker/dev/docker-compose.yaml" >docker/dev/docker-compose.yaml
bash scripts/docker-dev.sh sim config --format json | sed -n '/^{/,$p' >selected.json
# 実サービスのimage・起動引数・Duck環境変数は温存。外部LAN・ポート公開・実機は使わない。
jq --arg project "$project" '
    def clean: del(.container_name, .network_mode, .volumes, .networks);
    .services as $s | {name:$project,networks:{lab:{internal:true}},services:{
      "ssl-game-controller":($s["ssl-game-controller"] | clean + {networks:["lab"]}),
      "autoref-erforce":($s["autoref-erforce"] | clean + {network_mode:"service:ssl-game-controller"}),
      "duck-tracker":($s["duck-tracker"] | clean + {network_mode:"service:ssl-game-controller"})
    }}' selected.json >lab.json
proto="$root/consai_ros2/robocup_ssl_msgs/proto"
for unit in ssl_vision_wrapper ssl_vision_geometry ssl_vision_detection ssl_vision_wrapper_tracked \
    ssl_vision_detection_tracked ssl_gc_common ssl_gc_geometry; do
    protoc -I "$proto" --cpp_out=gen "$proto/$unit.proto"
done
g++ -std=c++17 -O1 -I gen "$root/scripts/tests/tracker_vision_probe.cpp" gen/*.pb.cc \
    -lprotobuf -pthread -o vision-probe
"${lab[@]}" up -d ssl-game-controller
gc=$("${lab[@]}" ps -q ssl-game-controller)
pid=$(docker inspect -f '{{.State.Pid}}' "$gc")
[[ $pid -gt 1 ]]
# internalネットワークにはデフォルト経路がなくてもよい。受信・送信ともにこのコンテナ内のeth0だけを使う。
inside=(sudo nsenter --target "$pid" --net --)
"${inside[@]}" ip route replace 224.0.0.0/4 dev eth0
"${lab[@]}" up -d --no-recreate autoref-erforce duck-tracker
"${inside[@]}" "$work/vision-probe"
for _ in {1..30}; do
    "${lab[@]}" logs --no-color ssl-game-controller >gc.log
    if grep -q 'AutoRef Client ER-Force connected' gc.log; then break; fi
    sleep 1
done
grep -F 'AutoRef Client ER-Force connected' gc.log
"${inside[@]}" ss -Htn state established '( sport = :10007 )' >gc-tcp
test -s gc-tcp
echo 'AutoRef: 実GCが ER-Force を登録、検査終了時も TCP 10007 接続あり'
