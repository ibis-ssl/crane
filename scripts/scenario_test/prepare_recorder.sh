#!/usr/bin/env bash
set -euo pipefail

output=${1:?使用法: bash scripts/scenario_test/prepare_recorder.sh 出力先}
[[ $output == /* ]] || output="$PWD/$output"
if (($# != 1)); then
    echo "不明な引数: ${*:2}" >&2
    exit 2
fi
if [[ -e $output || -L $output ]]; then
    echo "レコーダーの出力先が既にあります: $output" >&2
    exit 2
fi

image=ghcr.io/ibis-ssl/ssl-log-recorder:latest
# /app は静的リンク済み。コンテナを起動せずに取り出し、RCST が直接実行する。
container=$(docker create --pull=always --network none -- "$image")
trap 'docker rm "$container" >/dev/null' EXIT
docker cp "$container:/app" "$output"
chmod u+x -- "$output"
if ! "$output" --help >/dev/null 2>&1; then
    echo "取得したレコーダーを実行できません: $image" >&2
    exit 1
fi
