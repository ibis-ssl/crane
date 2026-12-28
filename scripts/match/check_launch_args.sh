#!/bin/bash
# crane のイメージの crane.launch.xml に、指定した起動引数があるかを調べる。
# ros2 launch は知らない引数を黙って無視するので、書き間違いや古い版を試合の前に止める。
#
# 使用方法: check_launch_args.sh <craneのイメージタグ> <名前 または 名前:=値>...
set -euo pipefail

tag=$1
shift
known=$(docker run --rm "ghcr.io/ibis-ssl/crane:${tag}" bash -c \
    'source /root/ibis_ws/install/setup.bash && ros2 launch crane_bringup crane.launch.xml --show-args' |
    sed -n "s/^    '\(.*\)':\$/\1/p")
for arg in "$@"; do
    if ! grep -qxF -- "${arg%%:=*}" <<<"$known"; then
        echo "${GITHUB_ACTIONS:+::error::}${tag} の crane.launch.xml に、引数 ${arg%%:=*} がありません" >&2
        exit 1
    fi
done
