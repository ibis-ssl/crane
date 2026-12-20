#!/usr/bin/env bash
# ROS 2 Jazzy の本物の launch で起動引数を解決する。ノードや送信プロセスは含めない。
set -euo pipefail
root=$(cd "$(dirname "$0")/.." && pwd)
work=$(mktemp -d)
trap 'rm -rf -- "$work"' EXIT
file="$work/tracker-arguments.launch.xml"
awk '{print} /<arg name="tracker_port"/ {found=1; exit} END {if (!found) exit 1}' \
    "$root/crane_bringup/launch/crane.launch.xml" >"$file"
# 本番 XML にプロセス等が後から足された場合は、テストに混入する前に止める。
while IFS= read -r tag; do
    case "$tag" in '<launch' | '<arg' | '<choice' | '<let' | '<group') ;;
    *)
        echo "予期しない launch 要素: $tag" >&2
        exit 1
        ;;
    esac
done < <(grep -oE '<[[:alpha:]][[:alnum:]_-]*' "$file")
cat >>"$file" <<'XML'
  <log message="CRANE_TRACKER_TEST=$(var tracker_port)/$(var tracker_source_name)"/>
</launch>
XML
check() {
    local expected=$1
    shift
    if ! ros2 launch "$file" "$@" >"$work/output" 2>&1; then
        cat "$work/output"
        return 1
    fi
    grep -Fq "CRANE_TRACKER_TEST=$expected" "$work/output" || {
        cat "$work/output"
        return 1
    }
}
for sim in true false; do
    public=11010
    if [[ $sim == true ]]; then public=11011; fi
    check "$public/*" sim:="$sim"
    check "$public/duck-crane" sim:="$sim" tracker_source:=duck
    check "$public/ER-FORCE" sim:="$sim" tracker_source:=erforce
    check '23500/*' sim:="$sim" tracker_source:=port tracker_port:=23500
    check '23500/duck-crane' sim:="$sim" tracker_source:=duck tracker_port:=23500
    check '23500/ER-FORCE' sim:="$sim" tracker_source:=erforce tracker_port:=23500
    if ros2 launch "$file" sim:="$sim" tracker_source:=typo >"$work/output" 2>&1; then exit 1; fi
    grep -q 'typo' "$work/output"
    echo "ROS launch: sim=$simの7条件成功"
done
