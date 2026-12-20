#!/usr/bin/env bash
# ROS 2 Jazzy の本物の launch で起動引数を解決する。ノードや送信プロセスは含めない。
set -euo pipefail
root=$(cd "$(dirname "$0")/.." && pwd)
work=$(mktemp -d)
trap 'rm -rf -- "$work"' EXIT
pkg="$work/share/crane_bringup/launch"
mkdir -p "$pkg" "$work/share/ament_index/resource_index/packages"
: >"$work/share/ament_index/resource_index/packages/crane_bringup"
export AMENT_PREFIX_PATH="$work:${AMENT_PREFIX_PATH:-}"
file="$pkg/crane.launch.xml"
cp "$root/crane_bringup/launch/crane_dev.launch.xml" "$pkg/"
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
grep -m1 '<arg name="record"' "$root/crane_bringup/launch/crane.launch.xml" >>"$file"
cat >>"$file" <<'XML'
  <log message="CRANE_TRACKER_TEST=$(var tracker_port)/$(var tracker_source_name)"/>
  <log message="CRANE_FORWARD_TEST=$(var planner)/$(var record)/$(var team_color)"/>
</launch>
XML
check() {
    local expected=$1
    shift
    if ! ros2 launch crane_bringup "$entry" "$@" >"$work/output" 2>&1; then
        cat "$work/output"
        return 1
    fi
    grep -Fq "CRANE_TRACKER_TEST=$expected" "$work/output" || {
        cat "$work/output"
        return 1
    }
}
entry=crane_dev.launch.xml
for sim in true false; do
    public=11010
    if [[ $sim == true ]]; then public=11011; fi
    check "$public/*" sim:="$sim"
    check "$public/duck-crane" sim:="$sim" tracker_source:=duck
    check "$public/ER-FORCE" sim:="$sim" tracker_source:=erforce
    check '23500/*' sim:="$sim" tracker_source:=port tracker_port:=23500
    check '23500/duck-crane' sim:="$sim" tracker_source:=duck tracker_port:=23500
    check '23500/ER-FORCE' sim:="$sim" tracker_source:=erforce tracker_port:=23500
    if ros2 launch crane_bringup "$entry" sim:="$sim" tracker_source:=typo >"$work/output" 2>&1; then exit 1; fi
    grep -q 'typo' "$work/output"
    echo "ROS launch: sim=$simの7条件成功"
done

check '11011/duck-crane' sim:=true tracker_source:=duck planner:=visibility_graph record:=false team_color:=BLUE
grep -Fq 'CRANE_FORWARD_TEST=visibility_graph/false/BLUE' "$work/output"
echo '開発起動から共通起動への planner/record/team_color 引き渡しを確認'

# シナリオ、TIGERs、Duck AppHostは開発専用ではない共通の起動ファイルを使い続ける。
entry=crane.launch.xml
for sim in true false; do
    check '11010/*' sim:="$sim"
    check '23500/*' sim:="$sim" tracker_port:=23500
done
echo '共通起動の従来ポートと明示上書き: 4条件成功'
