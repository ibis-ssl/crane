# Docker環境

- [開発・シミュレーション・実機](dev/README.md)
- [シナリオテスト用コンテナ](scenario/README.md)
- [TIGERs対戦テスト](match-vs-tigers/README.md)

起動前に[ネットワーク隔離と実機への切替](../docs/network.md)を確認してください。

ビルドの構成は [Dockerfile](Dockerfile)、共有設定は [config/](config/)、起動の引数は [docker-dev.sh](../scripts/docker-dev.sh) が正本です。

## SSLログレコーダーを起動する経路

既定は `ghcr.io/ibis-ssl/ssl-log-recorder:latest` です。配布元は [ibis-ssl/ssl-go-tools](https://github.com/ibis-ssl/ssl-go-tools) です。
通常起動ではレコーダーの参照先を毎回取得します。取得に失敗した場合は、キャッシュにある旧版を使わず起動を中止します。Compose の `start`／`restart` は既存コンテナを使うので、イメージを更新するには `up` を使います。
ローカルでビルドしたイメージを開発・対戦Composeで使う場合は、`SSL_LOG_RECORDER_IMAGE` にそのタグを指定し、`SSL_LOG_RECORDER_PULL_POLICY=never` を明示します。シナリオの録画検証では `--local-image` を使います。
版を固定する場合は `SSL_LOG_RECORDER_IMAGE` に `sha-<40桁のコミット>` タグ付き参照かダイジェスト付き参照を設定します。GitHub Actions では同名のリポジトリ変数を使います。初回配布後、運用ホストとCraneのGitHub Actionsの両方で取得でき、ダイジェストが一致することを確認してから切り替えます。外部フォークのPRはGHCRにログインしないため、そのCIにも使うイメージは匿名で取得できる必要があります。

| 起動経路 | SSL録画 | 機体帰還の別ファイル |
| --- | --- | --- |
| `docker-dev.sh sim` / `real` の通常起動（ER-Force と Duck、または ER-Force のみ）、同じComposeの直接起動、`ssl-log-recorder` の個別起動 | 開発用Composeのサービス | `SSL_RECORDER_FEEDBACK_CONFIG` を指定したときだけ |
| `docker-dev.sh sim --manual-tracker` | 同じサービス。トラッカーだけ別起動 | 同上 |
| TIGERs ローカルの `run_local.sh`、対戦用Compose、TIGERs対戦CI | 対戦用Composeのサービス | ローカルのComposeで設定したときだけ |
| `make scenario-test` / `run_test.sh` のローカル・イメージモード、シナリオCI | 同じイメージから取り出した実行ファイル。テスト中だけ起動し、失敗したテストのログを保存 | なし |
| サービスを指定しない `docker-dev.sh --minimal`、`make scenario-test-docker-up`、シナリオComposeの直接起動、`run_motion_benchmark.sh` | 起動しない | なし |
| `ros2 launch crane_bringup crane.launch.xml`（`auto_restart.bash` を含む） | 起動しない。`record` は別の ROS bag (MCAP) の設定 | なし |

ログ解析と動画生成のコマンドは既存ログを読むだけで、録画を始めません。

### 起動設定の検証

コンテナと実機を起動しない構成検査です。リポジトリルートで実行します。

```bash
bash scripts/test-dev-tracker.sh
```

シナリオの録画確認では、同じイメージから実行ファイルを取り出し、ループバックで録画して SIGINT で終了します。

```bash
bash scripts/test-scenario-recorder.sh
```
