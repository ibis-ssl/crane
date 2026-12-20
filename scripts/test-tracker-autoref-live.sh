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
    local mode=$1 er=$2 duck=$3 gc pid
    local -a inside logs partial
    mkdir "$work/$mode"
    awk -v er="$er" -v duck="$duck" '
        /^    - \*erforce-tracking$/ {print "    " (er ? "" : "# ") "- *erforce-tracking"; next}
        /^    # - \*duck-tracking$/ {print "    " (duck ? "" : "# ") "- *duck-tracking"; next}
        {print}
    ' "$root/docker/dev/docker-compose.yaml" >docker/dev/docker-compose.yaml
    bash scripts/docker-dev.sh sim config --format json | sed -n '/^{/,$p' >selected.json
    # 実際のimage、引数と環境を保ち、外部LAN/実機を使わず録画だけテスト専用ディレクトリに置く。
    jq --arg project "$project" --arg dir "$work/$mode" --arg user "$(id -u):$(id -g)" '
        def clean: del(.container_name, .network_mode, .networks, .volumes, .ports, .depends_on);
        def join_gc: clean + {network_mode:"service:ssl-game-controller"};
        .services as $s | {name:$project,networks:{lab:{internal:true}},services:({
          "ssl-game-controller":($s["ssl-game-controller"] | clean + {networks:["lab"]}),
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
    "${inside[@]}" "$work/tracker_vision_probe" "$mode"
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
    logs=("$work/$mode"/*.log.gz)
    partial=("$work/$mode"/*.partial)
    [[ ${#logs[@]} == 1 && ${#partial[@]} == 0 ]]
    if [[ $mode == both ]]; then
        gzip -dc -- "${logs[0]}" | "$work/tracker_log_probe" both "$work"
    else
        gzip -dc -- "${logs[0]}" | "$work/tracker_log_probe" "$mode"
    fi
    "${lab[@]}" down --remove-orphans --timeout 5
    echo "$mode: 実GC登録・TCP10007接続・完成した単一の公式ログを確認"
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
    # 先着だけ、両方、先着を止めて残りだけの順で同じ11010へ再生する。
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
run_layout both 1 1
check_gc_order duck-crane ER-FORCE
check_gc_order ER-FORCE duck-crane
run_layout duck 0 1
run_layout erforce 1 0
