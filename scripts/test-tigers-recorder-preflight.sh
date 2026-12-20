#!/usr/bin/env bash
set -euo pipefail
root=$(cd "$(dirname "$0")/.." && pwd)
work=$(mktemp -d)
trap 'rm -rf -- "$work"' EXIT

mkdir -p "$work"/{bin,scripts/match-vs-tigers,docker/match-vs-tigers/results,docker/match-vs-tigers/ssl-logs}
cp "$root/scripts/match-vs-tigers/run_local.sh" "$work/scripts/match-vs-tigers/"
printf '#!/bin/sh\nexit 0\n' >"$work/scripts/ensure-sim-network-confined.sh"
cat >"$work/bin/docker" <<'EOF'
#!/usr/bin/env bash
printf '%s\n' "$*" >>"$calls"
case "$*" in
    'compose pull ssl-log-recorder') [[ $scenario != pull-fails ]] ;;
    'compose config --images ssl-log-recorder') printf '%s\n' "$expected_image" ;;
    "image inspect $expected_image") [[ $scenario != missing-local ]] ;;
    'compose down -v') exit 0 ;;
    'compose up -d') [[ ${SSL_LOG_RECORDER_PULL_POLICY:-} == never ]] && exit 43; exit 44 ;;
    *) exit 45 ;;
esac
EOF
chmod +x "$work/bin/docker" "$work/scripts/ensure-sim-network-confined.sh"
export PATH="$work/bin:$PATH" calls="$work/calls" scenario expected_image
for scenario in missing-local pull-fails local-present registry-present; do
    unset SSL_LOG_RECORDER_PULL_POLICY
    expected_image=ghcr.io/ibis-ssl/ssl-log-recorder:latest
    if [[ $scenario == *local* ]]; then
        expected_image=crane-test-recorder:local
        export SSL_LOG_RECORDER_PULL_POLICY=never
    fi
    printf 'existing result\n' >"$work/docker/match-vs-tigers/results/keep"
    printf 'existing log\n' >"$work/docker/match-vs-tigers/ssl-logs/keep"
    : >"$calls"
    rc=0
    bash "$work/scripts/match-vs-tigers/run_local.sh" >"$work/output" 2>&1 || rc=$?
    case "$scenario" in
        pull-fails | missing-local)
            [[ $rc == 1 ]]
            ! grep -Eq '^compose (down|up)' "$calls" || exit 1
            grep -qx 'existing result' "$work/docker/match-vs-tigers/results/keep"
            if [[ $scenario == missing-local ]]; then
                grep -Fxq "image inspect $expected_image" "$calls"
                grep -Fq "$expected_image" "$work/output"
            fi
            ;;
        local-present | registry-present)
            [[ $rc == 43 ]]
            printf '%s\n' 'compose pull ssl-log-recorder' 'compose config --images ssl-log-recorder' \
                "image inspect $expected_image" 'compose down -v' 'compose up -d' | diff - "$calls"
            ;;
    esac
    grep -qx 'existing log' "$work/docker/match-vs-tigers/ssl-logs/keep"
done
echo 'SSLログ: TIGERsの停止前確認4ケース成功'
