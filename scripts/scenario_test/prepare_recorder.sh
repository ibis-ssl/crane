#!/usr/bin/env bash
set -euo pipefail

output=${1:?使用法: bash scripts/scenario_test/prepare_recorder.sh 出力先 [--local-image]}
[[ $output == /* ]] || output="$PWD/$output"
pull=always
if [[ ${2:-} == --local-image && $# == 2 ]]; then
    pull=never
elif (( $# != 1 )); then
    echo "不明な引数: ${*:2}" >&2
    exit 2
fi
if [[ -e $output || -L $output ]]; then
    echo "レコーダーの出力先が既にあります: $output" >&2
    exit 2
fi

image=${SSL_LOG_RECORDER_IMAGE:-ghcr.io/ibis-ssl/ssl-log-recorder:latest}
# /app は静的リンク済み。コンテナを起動せずに取り出し、RCST が直接実行する。
container=$(docker create --pull="$pull" --network none -- "$image")
trap 'docker rm "$container" >/dev/null' EXIT
docker cp "$container:/app" "$output"
chmod u+x -- "$output"
if ! "$output" --help >/dev/null 2>&1; then
    echo "取得したレコーダーを実行できません: $image" >&2
    exit 1
fi
