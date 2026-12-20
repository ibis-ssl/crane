# Docker開発環境

シミュレーションと実機で共用する。リポジトリルートから起動スクリプトを使う。

```bash
./scripts/docker-dev.sh                         # ER-Force と Duck
./scripts/docker-dev.sh --minimal -d            # シミュレータ開発用の構成
./scripts/docker-dev.sh real                    # 実機
./scripts/docker-dev.sh down
```

## SSLログレコーダーと機体帰還の録画

通常起動で公式ログ（`.log.gz`）と機体の生フィードバック（`.feedback`）をリポジトリ直下に自動で録画します。`--minimal` ではレコーダーを起動しません。

- `./scripts/docker-dev.sh sim up -d` は[シミュレーション用設定](../config/ssl-recorder-feedback.sim.json)で同じPCのcm4-simを購読します。Composeを直接使う場合も既定はsimです。
- `./scripts/docker-dev.sh real up -d` は[実機用設定](../config/ssl-recorder-feedback.real.json)で各機体を購読します。
- 公式ログだけを残す場合は起動時に `SSL_LOG_RECORDER_FEEDBACK_ENABLED=false` を指定します。

購読先を変更するときは該当の設定をコピーし、0番機の `base_address` を編集して `SSL_RECORDER_FEEDBACK_CONFIG` に絶対パスを指定します。指定中はsim・realの両方でそのファイルが優先されます。旧マルチキャスト設定が残っている場合も、環境変数と `.env` から指定を外すと既定の購読に戻ります。

設定はコンテナの UID 1000 が読み取れ、保存先は同 UID が書き込めるようにします。`.partial` は未完了ファイルです。**外部に配布するのは完成した公式ログだけ**です。[ログ形式と対応付け](https://github.com/ibis-ssl/specs/blob/main/pc/match_feedback_log.md)を参照してください。

配布先と版の固定方法は[録画経路の一覧](../README.md#sslログレコーダーを起動する経路)を参照してください。

## 運用上の注意

- simではマルチキャストをループバックへ限定し、物理インターフェースへの送出をiptablesで遮断する。ルート設定だけでは直接送出するツールを防げず、過去にアクセスポイントが過負荷で停止した。起動スクリプトの隔離確認を省略しない。realでは隔離を解除してから起動する。設定手順は[Docker運用](../../docs/docker.md)を参照する。
- Robot Manager は `web-debugger` (8090) に内包している（`/robot_manager/`、API は `/api/robot-manager/*`）。以前は Orion_CM4 側が管理する別サービス (8092) だったが、共通テーマをコピーして持っていてドリフトの温床だったため取り込んだ。Orion_CM4 には Pi 側 API の契約文書だけが残る。
- 実機への HTTP ポーリングは、環境変数 `ROBOT_MANAGER_ENABLED`（既定 `0`）で止める。`0` のときサーバは `/robots` 系をネットワークに一切触れずに 503 で返し、クライアントもポーリングを開始しない。したがって sim では 192.168.20.0/24 へパケットが 1 つも出ない。実機で使うには `./scripts/docker-dev.sh --robot-manager` を指定する（`--minimal` と併用しても効く）。
- Ctrl+Cだけでは `ssl-log-recorder` が動き続ける。`down` まで実行する。
- ER-Force構成には実機CM4に相当する `cm4-sim` が含まれ、位置制御ループを閉じる。ホスト側のCraneは `planner:=visibility_graph` で起動する（ポート・アドレスやフィードバック受信方式は自動設定される）。詳細は[ネットワーク](../../docs/network.md#ロボット側の位置制御)と [specs のシミュレーション](https://github.com/ibis-ssl/specs/blob/main/pc/simulation.md)を参照する。

Webデバッガーの入口は <http://localhost:8090/>。Viewer・Annotation・Robot Manager はすべてこの同一オリジンで配信される（ロボット単位のテレメトリとテストは Viewer のサイドバータブ `?robot=<id>&tab=telemetry|test` に統合済み）。サービス・ポート・profile・設定値は[Compose](https://github.com/ibis-ssl/crane/blob/develop/docker/dev/docker-compose.yaml)、引数と起動処理は[docker-dev.sh](https://github.com/ibis-ssl/crane/blob/develop/scripts/docker-dev.sh)を参照する。
