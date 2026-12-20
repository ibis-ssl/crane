#!/usr/bin/env bash
set -euo pipefail
root=$(cd "$(dirname "$0")/.." && pwd)
work=$(mktemp -d)
pid=
cleanup() {
    if [[ -n $pid ]]; then
        kill -TERM "$pid" 2>/dev/null || true
        wait "$pid" 2>/dev/null || true
    fi
    rm -rf -- "$work"
}
trap cleanup EXIT

cd "$work"
bash "$root/scripts/scenario_test/prepare_recorder.sh" "$work/ssl-log-recorder" "$@"
# シナリオの保存・改名対象は公式ログのみ。実機への購読も行わない。
export SSL_LOG_RECORDER_FEEDBACK_ENABLED=false
port=$((20000 + RANDOM % 30000))
"$work/ssl-log-recorder" -vision-address="127.0.0.1:$port" \
    -vision-legacy-enabled=false -vision-tracker-enabled=false -referee-enabled=false >recorder.out 2>&1 &
pid=$!

for ((attempt = 0; attempt < 100; attempt++)); do
    if grep -q 'Recording ' recorder.out; then
        break
    fi
    if ! kill -0 "$pid" 2>/dev/null; then
        break
    fi
    sleep 0.05
done
if ! grep -q 'Recording ' recorder.out; then
    cat recorder.out >&2
    exit 1
fi

# UDPで送った内容まで公式ログに含まれることを検査する。
for ((attempt = 0; attempt < 10; attempt++)); do
    printf 'Crane_SSL_recorder_fixture' >"/dev/udp/127.0.0.1/$port"
    sleep 0.05
done
kill -INT "$pid"
for ((attempt = 0; attempt < 100; attempt++)); do
    kill -0 "$pid" 2>/dev/null || break
    sleep 0.05
done
if kill -0 "$pid" 2>/dev/null; then
    echo "SIGINT後にレコーダーが終了しませんでした。" >&2
    exit 1
fi
wait "$pid"
pid=

shopt -s nullglob
official=(./*.log.gz)
other=(./*.partial ./*.feedback)
[[ ${#official[@]} == 1 && ${#other[@]} == 0 ]]
gzip -dc -- "${official[0]}" >unpacked
cmp <(printf 'SSL_LOG_FILE\000\000\000\001') <(head -c 16 unpacked)
grep -aqF 'Crane_SSL_recorder_fixture' unpacked
echo 'SSLログ: イメージの実行ファイルで受信し、SIGINT後に完成した公式ログを1件確認'
