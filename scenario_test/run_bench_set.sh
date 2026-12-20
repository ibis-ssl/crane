#!/usr/bin/env bash
# 走行制御ベンチを 4 シナリオ続けて実行し、bag のパスを <ラベル>.bags に追記する。
# 使い方: run_bench_set.sh <ラベル> [launch の追加引数...]
#   例: run_bench_set.sh base position_control_config_version:=3
# 各走行は run_motion_bench.sh が record 付きで実行し、終了時に自分の launch を止める。
set -u
LABEL="${1:?ラベル}"
shift
DIR="$(dirname "$0")"
OUT="${BENCH_OUT:-/tmp}/${LABEL}.bags"
for sc in bench_straight_y bench_straight_x bench_corner bench_figure8; do
    dur=45
    [ "$sc" = bench_figure8 ] && dur=50
    "$DIR/run_motion_bench.sh" "$sc" "$dur" "$@" | tail -1 | tee -a "$OUT"
    sleep 3
done
