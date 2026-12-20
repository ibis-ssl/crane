#!/usr/bin/env bash
# 通常の YAML コメントだけで有効な配信元が決まり、併用時の公開出力と録画先が一致することを確認する。
set -euo pipefail
root=$1 work=$2
compose=docker/dev/docker-compose.yaml
trap 'cp "$root/$compose" "$compose"' EXIT
set_comments() {
    awk -v er="$1" -v duck="$2" '
        /^    - \*erforce-tracking$/ {print "    " (er ? "" : "# ") "- *erforce-tracking"; next}
        /^    # - \*duck-tracking$/ {print "    " (duck ? "" : "# ") "- *duck-tracking"; next}
        {print}
    ' "$root/$compose" >"$compose"
}
for er in 0 1; do for duck in 0 1; do
    set_comments "$er" "$duck"
    for mode in sim real; do
        public=11010 vision=10020 referee=11003
        if [[ $mode == real ]]; then vision=10006 referee=10003; fi
        erport=11019
        if ((er)); then erport=$public; fi
        bash scripts/docker-dev.sh "$mode" config --format json | sed -n '/^{/,$p' >selected.json
        jq -e --argjson er "$er" --argjson duck "$duck" --arg ep "$erport" --arg v "$vision" \
            --arg port "$public" --arg addr "224.5.23.2:$public" '
            def opt($key): . as $cmd | $cmd[index($key)+1];
            .services | has("ssl-vision-client") and
            has("autoref-erforce") and (.["autoref-erforce"].labels["org.ibis-ssl.crane.erforce-output"] == (if $er == 1 then "public" else "internal" end)) and (has("duck-tracker") == ($duck == 1)) and
            (.["autoref-erforce"].command | opt("--tracker-port") == $ep and opt("--vision-port") == $v) and
            ($duck == 0 or (.["duck-tracker"].environment | .Tracker__SourceName == "duck-crane" and
                .Tracker__Profiles__sim__Publish__Port == $port and .Tracker__Profiles__default__Publish__Port == $port and .VisionReceiver__Port == $v)) and
            (.["ssl-game-controller"].command | opt("-trackerAddress") == $addr) and
            (.["ssl-log-recorder"].command | opt("-vision-tracker-address") == $addr)' selected.json >/dev/null
        client=$(jq -er '.services["ssl-vision-client"].volumes[] | select(.target=="/config.json" and .type=="bind") | .source' selected.json)
        jq -e --argjson p "$public" --argjson v "$vision" --argjson r "$referee" \
            '.trackedPort==$p and .visionPort==$v and .refereePort==$r' "$client" >/dev/null
    done
    # docker compose 単体でも、プロファイルではなく services のコメントが選択を決める。
    COMPOSE_PROFILES=tracker-duck "$COMPOSE_CLI" compose -f "$compose" config --format json >native.json
    jq -e --argjson er "$er" --argjson duck "$duck" '
        .services | has("autoref-erforce") and (.["autoref-erforce"].labels["org.ibis-ssl.crane.erforce-output"] == (if $er == 1 then "public" else "internal" end)) and (has("duck-tracker") == ($duck == 1)) and
        ($duck == 0 or
          (((.["autoref-erforce"].command as $c | $c[($c|index("--tracker-port"))+1]) == .["duck-tracker"].environment.Tracker__Profiles__sim__Publish__Port) == ($er == 1)))' native.json >/dev/null
done; done
set_comments 1 0
wrapped() { PATH="$work/stub:$PATH" bash scripts/docker-dev.sh "$@" >out 2>&1; }
if wrapped sim --tracker duck up -d; then exit 1; fi
grep -q 'コメント' out
# 起動／再開を伴う未対応コマンドは、稼働サービスがなくても Docker・ネットワーク準備の前で拒否する。
for mode in sim real; do
    for op in watch scale unpause; do
        if TEST_BLOCK_ALL_DOCKER=true wrapped "$mode" "$op"; then exit 1; fi
        grep -Fq "$op はこのスクリプトではサポートしません" out
    done
done
export TEST_ACTIVE_IDS=active-recorder TEST_ACTIVE_STATE='ssl-log-recorder|sim:duck:erforce'
# 同じ2つのコメントでも、旧分離ポートで録画中なら再構成しない。
set_comments 1 1
if wrapped sim up -d; then exit 1; fi
grep -q '自動停止はしません' out
set_comments 1 0
for op in 'up -d' '--manual-tracker up -d' '--minimal up -d ssl-vision-client' 'up -d --scale web-debugger=1' \
    '-p another up' '--workdir . up' 'create' 'start' 'restart'; do
    read -ra args <<<"$op"
    if wrapped sim "${args[@]}"; then
        echo "録画中に許可した操作: $op" >&2
        exit 1
    fi
    grep -q '自動停止はしません' out
done
if wrapped sim run autoref-erforce; then exit 1; fi
grep -q '一時複製せず' out
if wrapped sim up --scale autoref-erforce=2; then exit 1; fi
grep -q '複数個' out
# 選択の組合せが同じ旧ラベルの録画も、公開先が変わるので止めない。
for state in 'sim sim:erforce' 'sim sim:manual' 'real real:erforce' 'sim sim:11011:erforce' 'sim sim:11011:manual'; do
    read -r network old <<<"$state"
    export TEST_ACTIVE_STATE="ssl-log-recorder|$old"
    args=("$network")
    if [[ $old == *:manual ]]; then args+=(--manual-tracker); fi
    if wrapped "${args[@]}" up -d; then exit 1; fi
    grep -q '自動停止はしません' out
done
export TEST_ACTIVE_STATE='ssl-log-recorder|sim:11010:erforce'
wrapped sim up --watch
grep -Fq ' up --watch' out
wrapped sim up -d --no-deps --force-recreate ssl-log-recorder
grep -q ' up -d --no-deps --force-recreate ssl-log-recorder$' out
echo 'コメント選択: 通常起動8構成・生Compose4構成、録画中の切替拒否と同一構成の明示更新を確認'
