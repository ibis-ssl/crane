# Docker開発環境

シミュレーションと実機で共用する。リポジトリルートから起動スクリプトを使う。

```bash
./scripts/docker-dev.sh                         # ER-Force
./scripts/docker-dev.sh --minimal -d            # シミュレータ開発用の構成
./scripts/docker-dev.sh real                    # 実機
./scripts/docker-dev.sh down
```

## 起動するトラッカー（複数選択）

[Compose](docker-compose.yaml) の `services:` 先頭で、使う行のコメントだけを外します。**両方を起動するとき**は次の状態です。

```yaml
services:
  <<:
    - *erforce-tracking
    - *duck-tracking
    - *standard-consumers  # AutoRef・GC・SSL ログ。外さない。
```

片方だけ使う場合は、不要な追跡元の行に `#` を付けます。**コメントによる選択はシミュレーションと実機で共通**です。設定を保存したら、起動先に合う行だけを実行します。実機で Duck を使うときは、先に[専用 LAN の送信元を確認](../../docs/network.md#実機のネットワーク)してください。

| 起動先 | 実行するコマンド（1つだけ） |
|---|---|
| シミュレーション | `./scripts/docker-dev.sh sim up -d` |
| 実機 | `./scripts/docker-dev.sh real up -d` |

Duck だけをトラッカーとして選んだ場合も、ER-Force は自動審判のために起動します。公開ポートの既定は **sim・real ともに 11010** です。[別の番号に変える場合](../../docs/network.md#併用中に-crane-の追跡元だけを選ぶ)は `TRACKER_PORT` を指定します。AutoRef が伴って出す非公開の追跡だけは、公開ポートとは別の 11019 に送ります。

### Crane が使う追跡元（1つだけ）

併用時は Duck と ER-Force が同じ Vision から計算し、同じ公開ポート（既定 11010）に、それぞれの名前・UUID を付けて配信します。`ros2 launch crane_bringup crane.launch.xml sim:=true tracker_source:=duck` なら Crane は Duck だけを使い、`tracker_source:=erforce` なら ER-Force だけを使います（実機は `sim:=false`）。SSL 公式ログには選択によらず両方が残ります。[配信先と実機の手順](../../docs/network.md#トラッカーの選択と録画)

## SSLログレコーダーの更新と機体帰還の録画

通常起動では `sim`／`real` とも `up` 時にイメージを取得します。レコーダーだけを更新するには、録画の区切りで次を実行します。実機では `sim` を `real` に変更してください。
`pull` だけなら稼働中の録画は止まりません。下のコマンドは取得後にコンテナを再作成し、新しい録画を開始します。

```bash
./scripts/docker-dev.sh sim up -d --no-deps --force-recreate ssl-log-recorder
```

既定は公式ログ（`.log.gz`）だけです。機体帰還も残す場合は、[設定例](../config/ssl-recorder-feedback.example.json)をコピーし、0番機の `base_address` だけを合わせます。機体番号の列挙は不要です。リポジトリの外に保存し、絶対パスを指定してから上の手順で再作成します。

```bash
cp docker/config/ssl-recorder-feedback.example.json "$HOME/ssl-recorder-feedback.json"
# base_address が使用環境と異なる場合はコピーを編集する
export SSL_RECORDER_FEEDBACK_CONFIG="$HOME/ssl-recorder-feedback.json"
```

設定ファイルはコンテナの UID 1000 が読み取れ、保存先は同 UID が新規ファイルを作成できる権限にしてください。無効化は `unset SSL_RECORDER_FEEDBACK_CONFIG`（`.env` で指定した場合はその設定も削除）して再作成します。保存先は従来どおりリポジトリ直下です。`.feedback` は機体帰還、`.partial` は未完了のため、**外部に配布するのは完成した公式ログだけ**です。[ログ形式と対応付け](https://github.com/ibis-ssl/specs/blob/main/pc/match_feedback_log.md)を参照してください。

配布先と版の固定方法は[録画経路の一覧](../README.md#sslログレコーダーを起動する経路)を参照してください。

## 運用上の注意

- simではマルチキャストをループバックへ限定し、物理インターフェースへの送出をiptablesで遮断する。ルート設定だけでは直接送出するツールを防げず、過去にアクセスポイントが過負荷で停止した。起動スクリプトの隔離確認を省略しない。realでは隔離を解除してから起動する。設定手順は[Docker運用](../../docs/docker.md)を参照する。
- Robot Manager は `web-debugger` (8090) に内包している（`/robot_manager/`、API は `/api/robot-manager/*`）。以前は Orion_CM4 側が管理する別サービス (8092) だったが、共通テーマをコピーして持っていてドリフトの温床だったため取り込んだ。Orion_CM4 には Pi 側 API の契約文書だけが残る。
- 実機への HTTP ポーリングは、環境変数 `ROBOT_MANAGER_ENABLED`（既定 `0`）で止める。`0` のときサーバは `/robots` 系をネットワークに一切触れずに 503 で返し、クライアントもポーリングを開始しない。したがって sim では 192.168.20.0/24 へパケットが 1 つも出ない。実機で使うには `./scripts/docker-dev.sh --robot-manager` を指定する（`--minimal` と併用しても効く）。
- `up -d` で起動した場合は、ホストの Crane を Ctrl+C で止めても録画は続きます。起動時と同じモードで `./scripts/docker-dev.sh sim down` または `./scripts/docker-dev.sh real down` を実行して録画を終了します。
- ER-Force構成には実機CM4に相当する `cm4-sim` が含まれ、位置制御ループを閉じる。ホスト側のCraneは `planner:=visibility_graph` で起動する（ポート・アドレスやフィードバック受信方式は自動設定される）。詳細は[ネットワーク](../../docs/network.md#ロボット側の位置制御)と [specs のシミュレーション](https://github.com/ibis-ssl/specs/blob/main/pc/simulation.md)を参照する。

Webデバッガーの入口は <http://localhost:8090/>。Viewer・Annotation・Robot Manager はすべてこの同一オリジンで配信される（ロボット単位のテレメトリとテストは Viewer のサイドバータブ `?robot=<id>&tab=telemetry|test` に統合済み）。サービス・ポート・profile・設定値は[Compose](https://github.com/ibis-ssl/crane/blob/develop/docker/dev/docker-compose.yaml)、引数と起動処理は[docker-dev.sh](https://github.com/ibis-ssl/crane/blob/develop/scripts/docker-dev.sh)を参照する。
