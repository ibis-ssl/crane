#!/bin/bash

# 対戦ローカル実行スクリプト
#
# 使用方法:
#   [OPPONENT=tigers] ./scripts/match/run_local.sh
#   OPPONENT は docker/match/opponents/ のディレクトリ名
#   OPPONENT=crane のとき、相手のイメージのタグは OPPONENT_CRANE_TAG（省略時は scenario-develop）
#
# 注意:
#   - 各サービスはnetwork_mode: hostで動作し、SSL Vision/Refereeマルチキャストを
#     ホストのネットワークスタックにそのまま使用する（Dockerブリッジ隔離ではない）
#   - そのためWi-Fi/LANへのマルチキャスト漏洩を防ぐホスト隔離設定を起動前に適用する
#   - craneもDocker内で実行されます

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"
COMPOSE_DIR="${PROJECT_ROOT}/docker/match"

echo "========================================="
echo "  対戦ローカル実行"
echo "========================================="
echo ""

OPPONENT="${OPPONENT:-tigers}"
if [[ $OPPONENT == */* || ! -f "${COMPOSE_DIR}/opponents/${OPPONENT}/compose.yaml" ]]; then
    echo "✗ 対戦相手がありません: ${OPPONENT}" >&2
    echo "  選べる相手: $(cd "${COMPOSE_DIR}/opponents" && echo *)" >&2
    exit 1
fi
export COMPOSE_FILE="${COMPOSE_DIR}/docker-compose.yaml:${COMPOSE_DIR}/opponents/${OPPONENT}/compose.yaml"
echo "対戦相手: ${OPPONENT}"

# craneイメージのタグを確認
CRANE_TAG="${CRANE_TAG:-latest}"
echo "使用するcraneイメージ: ghcr.io/ibis-ssl/crane:${CRANE_TAG}"
echo ""

if [[ $OPPONENT == crane ]]; then
    # 青の crane のポートをずらせない版だと、黄の指令と帰還に混ざる
    "${SCRIPT_DIR}/check_launch_args.sh" "${OPPONENT_CRANE_TAG:-scenario-develop}" sim_port_offset
fi

cd "${COMPOSE_DIR}"
export CRANE_TAG

# 既存のコンテナをクリーンアップ（前回が別の相手でも残さない）
echo "既存のコンテナをクリーンアップ中..."
docker compose down -v --remove-orphans 2>/dev/null || true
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
docker compose up -d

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
    echo "手動でクリーンアップする場合: COMPOSE_FILE=${COMPOSE_FILE} docker compose down -v"
fi

echo ""
echo "========================================="
echo "  完了"
echo "========================================="
