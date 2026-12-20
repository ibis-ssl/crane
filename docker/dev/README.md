# Docker開発環境

シミュレーションと実機で共用する。リポジトリルートから起動スクリプトを使う。

```bash
./scripts/docker-dev.sh                         # ER-Force と Duck
./scripts/docker-dev.sh --minimal -d            # シミュレータ開発用の構成
./scripts/docker-dev.sh real                    # 実機
./scripts/docker-dev.sh down
```

## SSLログレコーダーの更新と機体帰還の録画

通常は、使うモード（`sim` または `real`）で起動するだけです。スクリプトは `up` 時にレコーダーのイメージを取得するので、別の更新操作は不要です。

### 稼働中にレコーダーだけを更新する

他のサービスはそのままでレコーダーを更新したいときだけ、録画の区切りで再作成します。次は **現在 `sim` で動いている場合**の例です。

```bash
./scripts/docker-dev.sh sim up -d --no-deps --force-recreate ssl-log-recorder
```

現在 `real` で動いているなら、このコマンドも `real` で実行します。更新のためにモードは切り替えません。`pull` はイメージを取得するだけで録画を止めません。上のコマンドはレコーダーを再作成するため、現在の録画が終わり、新しい録画が始まります。

### 機体帰還を録画する

既定では公式ログ（`.log.gz`）だけを記録します。機体帰還も残す場合は、[設定例](../config/ssl-recorder-feedback.example.json)をリポジトリの外にコピーし、0番機の `base_address` を使用環境に合わせます。機体番号の列挙は不要です。

```bash
cp docker/config/ssl-recorder-feedback.example.json "$HOME/ssl-recorder-feedback.json"
# base_address が使用環境と異なる場合はコピーを編集する
export SSL_RECORDER_FEEDBACK_CONFIG="$HOME/ssl-recorder-feedback.json"
```

設定ファイルはコンテナの UID 1000 が読み取れ、保存先は同 UID が新規ファイルを作成できる権限にしてください。設定後は通常起動で反映されます。稼働中のレコーダーに反映するときだけ、録画の区切りで[レコーダーを再作成](#稼働中にレコーダーだけを更新する)します。無効化する場合は `unset SSL_RECORDER_FEEDBACK_CONFIG` を実行し、`.env` にも指定していれば削除します。保存先は従来どおりリポジトリ直下です。`.feedback` は機体帰還、`.partial` は未完了のため、**外部に配布するのは完成した公式ログだけ**です。[ログ形式と対応付け](https://github.com/ibis-ssl/specs/blob/main/pc/match_feedback_log.md)を参照してください。

配布先と版の固定方法は[録画経路の一覧](../README.md#sslログレコーダーを起動する経路)を参照してください。

## 運用上の注意

- simではマルチキャストをループバックへ限定し、物理インターフェースへの送出をiptablesで遮断する。ルート設定だけでは直接送出するツールを防げず、過去にアクセスポイントが過負荷で停止した。起動スクリプトの隔離確認を省略しない。realでは隔離を解除してから起動する。設定手順は[Docker運用](../../docs/docker.md)を参照する。
- Robot Manager は `web-debugger` (8090) に内包している（`/robot_manager/`、API は `/api/robot-manager/*`）。以前は Orion_CM4 側が管理する別サービス (8092) だったが、共通テーマをコピーして持っていてドリフトの温床だったため取り込んだ。Orion_CM4 には Pi 側 API の契約文書だけが残る。
- 実機への HTTP ポーリングは、環境変数 `ROBOT_MANAGER_ENABLED`（既定 `0`）で止める。`0` のときサーバは `/robots` 系をネットワークに一切触れずに 503 で返し、クライアントもポーリングを開始しない。したがって sim では 192.168.20.0/24 へパケットが 1 つも出ない。実機で使うには `./scripts/docker-dev.sh --robot-manager` を指定する（`--minimal` と併用しても効く）。
- Ctrl+Cだけでは `ssl-log-recorder` が動き続ける。`down` まで実行する。
- ER-Force構成には実機CM4に相当する `cm4-sim` が含まれ、位置制御ループを閉じる。ホスト側のCraneは `planner:=visibility_graph` で起動する（ポート・アドレスやフィードバック受信方式は自動設定される）。詳細は[ネットワーク](../../docs/network.md#ロボット側の位置制御)と [specs のシミュレーション](https://github.com/ibis-ssl/specs/blob/main/pc/simulation.md)を参照する。

Webデバッガーの入口は <http://localhost:8090/>。Viewer・Annotation・Robot Manager はすべてこの同一オリジンで配信される（ロボット単位のテレメトリとテストは Viewer のサイドバータブ `?robot=<id>&tab=telemetry|test` に統合済み）。サービス・ポート・profile・設定値は[Compose](https://github.com/ibis-ssl/crane/blob/develop/docker/dev/docker-compose.yaml)、引数と起動処理は[docker-dev.sh](https://github.com/ibis-ssl/crane/blob/develop/scripts/docker-dev.sh)を参照する。
