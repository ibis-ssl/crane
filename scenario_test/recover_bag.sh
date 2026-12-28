#!/usr/bin/env bash
# kill -9 で止めて metadata.yaml が無い rosbag を復旧する（reindex + message 圧縮の設定を補う）。
# 使い方: recover_bag.sh <bag ディレクトリ>...
set -u
set +u
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
set -u
for d in "$@"; do
    [ -f "$d/metadata.yaml" ] && continue
    ros2 bag reindex -s mcap "$d" >/dev/null 2>&1 || {
        echo "reindex 失敗: $d" >&2
        continue
    }
    sed -i 's/^\(\s*compression_format:\).*/\1 zstd/; s/^\(\s*compression_mode:\).*/\1 MESSAGE/' "$d/metadata.yaml"
    echo "復旧: $d"
done
