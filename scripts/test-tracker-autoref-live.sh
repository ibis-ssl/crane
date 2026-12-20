#!/usr/bin/env bash
# 隔離したネットワークで実 AutoRef / GC / Duck / SSL レコーダーを起動する。
# 同じ生Visionの青7番がどこへ配信され、SIGINTで完成した1つの公式ログに何が残るかを照合する。
set -euo pipefail
root=$(cd "$(dirname "$0")/.." && pwd)
work=$(mktemp -d)
project=tracker-log-${GITHUB_RUN_ID:-$$}-${GITHUB_RUN_ATTEMPT:-1}
lab=(docker compose -p "$project" -f "$work/lab.json")
cleanup() {
    result=$?
    if [[ -f $work/lab.json ]]; then
        if ((result != 0)); then "${lab[@]}" logs --no-color --tail 80 >&2 || true; fi
        "${lab[@]}" down --remove-orphans --timeout 5 >/dev/null 2>&1 || true
    fi
    rm -rf -- "$work"
}
trap cleanup EXIT
cd "$work"
mkdir -p docker/dev docker/config scripts gen
cp "$root/scripts/docker-dev.sh" "$root/scripts/dev-tracker-selection.sh" scripts/
cp "$root/docker/config/ssl-recorder-feedback.example.json" docker/config/
cp "$root"/docker/dev/ssl-vision-client-config.{sim,real}.json docker/dev/
proto="$root/consai_ros2/robocup_ssl_msgs/proto"
for unit in ssl_vision_wrapper ssl_vision_geometry ssl_vision_detection ssl_vision_wrapper_tracked \
    ssl_vision_detection_tracked ssl_gc_common ssl_gc_geometry; do
    protoc -I "$proto" --cpp_out=gen "$proto/$unit.proto"
done
g++ -std=c++17 -O1 -I gen -c gen/*.pb.cc
for probe in tracker_vision_probe tracker_log_probe; do
    g++ -std=c++17 -O1 -I gen "$root/scripts/tests/$probe.cpp" ./*.pb.o \
        -lprotobuf -pthread -o "$probe"
done

run_layout() {
    local network=$1 mode=$2 er=$3 duck=$4 gc pid probe_pid client_status=0 port=${TRACKER_PORT:-11010}
    local -a inside logs partial
    local dir="$work/$network-$mode-$port"
    mkdir "$dir"
    echo "=== $network / $mode : 公開 $port ==="
    awk -v er="$er" -v duck="$duck" '
        /^    - \*erforce-tracking$/ {print "    " (er ? "" : "# ") "- *erforce-tracking"; next}
        /^    # - \*duck-tracking$/ {print "    " (duck ? "" : "# ") "- *duck-tracking"; next}
        {print}
    ' "$root/docker/dev/docker-compose.yaml" >docker/dev/docker-compose.yaml
    if [[ $port != 11010 ]]; then
        # config 自体には書き込みをさせず、通常起動が実際に使う設定準備を行う。
        source scripts/dev-tracker-selection.sh
        prepare_tracker_client "docker/dev/ssl-vision-client-config.$network.json" \
            "docker/dev/.tracker-client/$network-$port.json" "$port"
    fi
    bash scripts/docker-dev.sh "$network" config --format json | sed -n '/^{/,$p' >selected.json
    # 実際のimage、引数と環境を保ち、外部LAN/実機を使わず録画だけテスト専用ディレクトリに置く。
    # real の審判UDPは会場から10003に届く。隔離試験だけGCにその入力を供給させる。
    # 本番の公開トラッカーポート・各受信先・Vision Clientの設定ファイルは変更しない。
    jq --arg project "$project" --arg dir "$dir" --arg network "$network" --arg user "$(id -u):$(id -g)" '
        def clean: del(.container_name, .network_mode, .networks, .volumes, .ports, .depends_on);
        def join_gc: clean + {network_mode:"service:ssl-game-controller"};
        .services as $s | {name:$project,networks:{lab:{internal:true}},services:({
          "ssl-game-controller":($s["ssl-game-controller"] | clean + {networks:["lab"]} |
            if $network == "real" then .command |= map(if . == "224.5.23.1:11003" then "224.5.23.1:10003" else . end) else . end),
          "ssl-vision-client":($s["ssl-vision-client"] | join_gc + {volumes:$s["ssl-vision-client"].volumes}),
          "autoref-erforce":($s["autoref-erforce"] | join_gc),
          "ssl-log-recorder":($s["ssl-log-recorder"] | join_gc +
              {user:$user,volumes:[{type:"bind",source:$dir,target:"/logs"}]})
        } + (if $s|has("duck-tracker") then {"duck-tracker":($s["duck-tracker"] | join_gc)} else {} end))}' \
        selected.json >lab.json
    "${lab[@]}" up -d ssl-game-controller
    gc=$("${lab[@]}" ps -q ssl-game-controller)
    pid=$(docker inspect -f '{{.State.Pid}}' "$gc")
    [[ $pid -gt 1 ]]
    inside=(sudo nsenter --target "$pid" --net --)
    "${inside[@]}" ip route replace 224.0.0.0/4 dev eth0
    "${lab[@]}" up -d --no-recreate
    for _ in {1..30}; do
        if "${inside[@]}" curl --silent --fail http://127.0.0.1:8082/api/config >client.json; then break; fi
        sleep 1
    done
    jq -e --argjson p "$port" '.trackedPort == $p' client.json >/dev/null
    "${inside[@]}" "$work/tracker_vision_probe" "$mode" "$network" "$port" &
    probe_pid=$!
    # UIと同じ読み取り専用WebSocketで、実クライアントが受信した名前・UUIDを確認する。
    "${inside[@]}" timeout 45 node --experimental-websocket -e '
        const expected = {duck:["duck-crane"], erforce:["ER-FORCE"], both:["ER-FORCE","duck-crane"]}[process.argv[1]];
        const port = Number(process.argv[2]), other = port === 10010 ? 11010 : 10010;
        let received = false, monitored = false;
        const done = () => { if (received && monitored) process.exit(0); };
        const ports = new WebSocket("ws://127.0.0.1:8082/api/port-status");
        ports.onmessage = ({data}) => {
            const tracker = JSON.parse(data).tracker;
            if (tracker.find(s => s.port === other)?.active) process.exit(1);
            if (tracker.some(s => s.port === port && s.active) &&
                tracker.some(s => s.port === other && !s.active)) {
                if (!monitored) console.log("Vision Client standard ports:", port, "active;", other, "inactive");
                monitored = true; done();
            }
        };
        ports.onerror = () => process.exit(1);
        const ws = new WebSocket("ws://127.0.0.1:8082/api/tracker/sources");
        ws.onmessage = ({data}) => {
            const sources = JSON.parse(data).tracker_sources;
            const names = Object.values(sources).sort();
            if (Object.keys(sources).includes("") || names.some(n => !expected.includes(n))) process.exit(1);
            if (names.join() === expected.join()) { console.log("Vision Client:", sources); received = true; done(); }
        };
        ws.onerror = () => process.exit(1);
    ' "$mode" "$port" || client_status=$?
    wait "$probe_pid"
    ((client_status == 0))
    for _ in {1..30}; do
        "${lab[@]}" logs --no-color ssl-game-controller >gc.log
        if grep -q 'AutoRef Client ER-Force connected' gc.log; then break; fi
        sleep 1
    done
    grep -F 'AutoRef Client ER-Force connected' gc.log
    "${inside[@]}" ss -Htn state established '( sport = :10007 )' >gc-tcp
    test -s gc-tcp
    "${lab[@]}" stop -t 30 ssl-log-recorder
    shopt -s nullglob
    logs=("$dir"/*.log.gz)
    partial=("$dir"/*.partial)
    [[ ${#logs[@]} == 1 && ${#partial[@]} == 0 ]]
    if [[ $mode == both && $network == sim && $port == 11010 ]]; then
        gzip -dc -- "${logs[0]}" | "$work/tracker_log_probe" both "$work"
    else
        gzip -dc -- "${logs[0]}" | "$work/tracker_log_probe" "$mode"
    fi
    "${lab[@]}" down --remove-orphans --timeout 5
    echo "$network/$mode: 配信 $port・Vision Clientの追跡元・隔離GCへの審判登録・完成した単一の公式ログを確認"
}
# 実ログから取り出した両方の配信元のパケットで、上流GC自体の先着・途絶時の挙動を分けて確認する。
check_gc_order() {
    local first=$1 second=$2 gc pid first_uuid
    local -a inside switched
    "${lab[@]}" up -d ssl-game-controller
    gc=$("${lab[@]}" ps -q ssl-game-controller)
    pid=$(docker inspect -f '{{.State.Pid}}' "$gc")
    [[ $pid -gt 1 ]]
    inside=(sudo nsenter --target "$pid" --net --)
    "${inside[@]}" ip route replace 224.0.0.0/4 dev eth0
    # 先着だけ、両方、先着を止めて残りだけの順でsimの同じ11010へ再生する。
    "${inside[@]}" bash -c '
        send() { cat "$1.packet" >/dev/udp/224.5.23.2/11010; }
        for _ in {1..45}; do send "$1"; sleep .05; done
        for _ in {1..25}; do send "$1"; send "$2"; sleep .05; done
        for _ in {1..55}; do send "$2"; sleep .05; done
    ' bash "$work/$first" "$work/$second"
    "${lab[@]}" logs --no-color ssl-game-controller >order.log
    grep -E 'Switched tracker source|Tracker source .* timed out' order.log
    mapfile -t switched < <(sed -nE 's/.*Switched tracker source to [^ ]+ \(([^()]*)\).*/\1/p' order.log)
    [[ ${#switched[@]} == 2 && ${switched[0]} == "$first" && ${switched[1]} == "$second" ]]
    first_uuid=$(awk -v n="($first)" '$NF == n && /Switched tracker source/{print $(NF-1); exit}' order.log)
    grep -Fq "Tracker source $first_uuid timed out" order.log
    "${lab[@]}" down --remove-orphans --timeout 5
    echo "上流GC（実パケット）: 先着 $first を採用、途絶後のみ $second へ切替"
}
run_layout sim both 1 1
check_gc_order duck-crane ER-FORCE
check_gc_order ER-FORCE duck-crane
run_layout sim duck 0 1
run_layout sim erforce 1 0
run_layout real both 1 1
run_layout real duck 0 1
run_layout real erforce 1 0
# 同じ開発用Composeのポート設定を変更し、実イメージ・完成ログを再確認する。
TRACKER_PORT=10010 run_layout sim both 1 1
TRACKER_PORT=10010 run_layout real both 1 1
