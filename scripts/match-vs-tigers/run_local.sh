#!/bin/bash

# TIGERs対戦ローカル実行スクリプト
#
# 使用方法:
#   ./scripts/match-vs-tigers/run_local.sh
#
# 注意:
#   - 各サービスはnetwork_mode: hostで動作し、SSL Vision/Refereeマルチキャストを
#     ホストのネットワークスタックにそのまま使用する（Dockerブリッジ隔離ではない）
#   - そのためWi-Fi/LANへのマルチキャスト漏洩を防ぐホスト隔離設定を起動前に適用する
#   - craneもDocker内で実行されます

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"
COMPOSE_DIR="${PROJECT_ROOT}/docker/match-vs-tigers"

echo "========================================="
echo "  TIGERs対戦ローカル実行"
echo "========================================="
echo ""

# craneイメージのタグを確認
CRANE_TAG="${CRANE_TAG:-latest}"
echo "使用するcraneイメージ: ghcr.io/ibis-ssl/crane:${CRANE_TAG}"
echo ""

cd "${COMPOSE_DIR}"
export CRANE_TAG
docker compose pull ssl-log-recorder
recorder_image=$(docker compose config --images ssl-log-recorder)
if ! docker image inspect "$recorder_image" >/dev/null; then
    echo "SSLレコーダーのイメージがローカルにありません: $recorder_image" >&2
    exit 1
fi

# 既存のコンテナをクリーンアップ
echo "既存のコンテナをクリーンアップ中..."
docker compose down -v 2>/dev/null || true
echo "✓ クリーンアップ完了"
echo ""

# 結果ディレクトリをクリア
rm -rf "${COMPOSE_DIR}/results"
mkdir -p "${COMPOSE_DIR}/results"
# Docker が記録先を root 所有で新規作成してしまう前に用意する。以前の録画は消去しない。
mkdir -p "${COMPOSE_DIR}/ssl-logs"
echo "✓ 結果ディレクトリを作成"
echo ""

# erforce-sim/ssl-game-controller等はnetwork_mode:hostでマルチキャストを使うため、
# Wi-Fi/LANへの漏洩を防ぐホスト隔離設定を適用してから起動する
"${PROJECT_ROOT}/scripts/ensure-sim-network-confined.sh"

# Docker Composeサービスを起動
echo "Docker Composeサービスを起動中..."
# レコーダーは試合の片付け前に取得済み。ここでは他のサービスの取得設定を変えない。
SSL_LOG_RECORDER_PULL_POLICY=never docker compose up -d

echo "✓ サービスを起動しました"
echo ""

# match-controllerの完了を待機
echo "試合の完了を待機中..."
echo "（Ctrl+Cで中断できます）"
echo ""

while docker ps | grep -q match_controller; do
    sleep 5
done

echo "✓ 試合が完了しました"
echo ""

# 結果を表示
RESULT_FILE="${COMPOSE_DIR}/results/match_result.txt"
if [ -f "${RESULT_FILE}" ]; then
    echo "========================================="
    echo "  試合結果"
    echo "========================================="
    cat "${RESULT_FILE}"
    echo ""
else
    echo "✗ 結果ファイルが見つかりません: ${RESULT_FILE}"
    echo ""
fi

# ログを表示（オプション）
read -p "詳細ログを表示しますか？ (y/N): " -n 1 -r
echo ""
if [[ $REPLY =~ ^[Yy]$ ]]; then
    echo ""
    echo "========================================="
    echo "  Docker Composeログ"
    echo "========================================="
    docker compose logs
    echo ""
fi

# クリーンアップ
read -p "コンテナをクリーンアップしますか？ (Y/n): " -n 1 -r
echo ""
if [[ ! $REPLY =~ ^[Nn]$ ]]; then
    echo "コンテナをクリーンアップ中..."
    docker compose down -v
    echo "✓ クリーンアップ完了"
else
    echo "コンテナを維持します"
    echo "手動でクリーンアップする場合: cd ${COMPOSE_DIR} && docker compose down -v"
fi

echo ""
echo "========================================="
echo "  完了"
echo "========================================="
