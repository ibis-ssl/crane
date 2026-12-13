# Crane のトラッカーを Duck に切り替える

開発環境では、[Compose ファイル](../docker/dev/docker-compose.yaml#L160-L163)の **コメントを 1 行外すだけ** です。同じ作業コピーでビルドした Crane を使います。ROS の起動引数は追加しません。

**審判の AutoRef は残ります。** Duck はボールとロボットの追跡結果を Crane に渡します。Game Controller と録画側の受信設定は変わりません。

![灰色は既定の外部トラッカー。青色は Compose、橙色は Crane が Duck の起動と停止を担当する経路。いずれも Duck の出力は UDP 11011](./crane-duck-tracker.dio.svg)

## 開発用 Compose で切り替える

公式イメージはまだ未公開です。先に [Duck #251 のビルド手順](https://github.com/ibis-ssl/Duck/blob/97987fba857c848c87297a037ca51819e88b8c9d/Tracker/Tracker.RuntimeHost/README.md#最新の-main-からビルドする)でローカル版を用意します。ホストに .NET は不要です。

手順の `main` に変更が入るまでは、Duck のクローン先で次を実行し、手順の `git submodule update` から続けます。リンク先の `tracker:=duck` は単独起動用なので、ここでは使いません。

```bash
git fetch origin refs/pull/251/head
git switch --detach 97987fba857c848c87297a037ca51819e88b8c9d
```

1. Crane が起動中なら終了し、現在のモードで `./scripts/docker-dev.sh sim down`（実機は `real down`）を実行します。
2. `docker/dev/docker-compose.yaml` で AutoRef の下の `# duck-tracker: *duck-tracker` を `duck-tracker: *duck-tracker` にします。行頭のインデントは残します。
3. [シミュレーション用に通信を隔離](./network.md#シミュレーションの隔離)し、Crane の作業コピーで次を実行します。

```bash
unset CRANE_TRACKER DUCK_TRACKER_IMAGE
export DUCK_TRACKER_REVISION=97987fba857c848c87297a037ca51819e88b8c9d
./scripts/docker-dev.sh sim up -d
ros2 launch crane_bringup crane.launch.xml sim:=true planner:=visibility_graph
```

### 何が切り替わるか

[標準起動ファイル](../crane_bringup/launch/crane.launch.xml)は、ビルドした作業コピーの [有効なサービス一覧](../crane_bringup/dev-tracker.sh.in)を起動時に調べます。Duck が有効なら受信先だけを変え、もう一つの Duck は起動しません。

| モード | Duck の設定 | Vision 入力 | Crane が受け取る追跡結果 |
| --- | --- | --- | --- |
| シミュレーション | `sim` | `224.5.23.2:10020` | `224.5.23.2:11011` |
| 実機 | `default` | `224.5.23.2:10006` | `127.0.0.1:11011` |

実機では[通信設定を実機用に戻し](./network.md#実機へ切り替える)、Compose を `real`、Crane を `sim:=false` で起動します。Docker と Crane が同じ Linux ホストのネットワークを共有し、追跡結果はホスト内だけで渡します。実機での受信は未検証です。

### 受信を確かめる

- **設定**：起動ログの `source=duck_compose` と `Tracker=11011` を確認します。これは選んだ受信先であり、Duck が動いている証拠ではありません。
- **受信**：`/world_model` の `delay_checkpoints` に `tracker_udp_received` と `tracker_parsed` が続けて出ることを確認します。座標だけでは Vision で補った場合と区別できません。

### 停止と切り戻し

Crane を終了しても Compose が管理する Duck は止まりません。**先に同じモードで `down`** してから、Duck の行をコメントに戻し、両方を再起動します。

既定のまま、またはビルド元の Compose ファイルがない場合は `source=external` になります。Crane は Docker を呼ばず、`224.5.23.2:11010` を購読します。

## Compose で Duck を起動しない場合だけ

[通常の起動手順](./network.md#起動)の ROS コマンドにだけ `tracker:=duck` を追加します。これが単独起動です。**Compose で Duck を有効にしたまま併用すると、同じコンテナ名が競合し、Crane の起動が中断します。**

| 見分け方 | Duck を起動する側 | Crane を終了したとき |
| --- | --- | --- |
| `source=duck_compose` | Compose | Duck は動き続ける |
| `source=duck` | Crane | 一緒に起動した Duck を終了・削除する |

単独起動で Duck が途中終了すると Crane も停止します。既存の同名コンテナを削除したり、自動で別のトラッカーを選んだりしません。

## 使うイメージを選ぶ

環境変数は **Duck を起動する側** に渡します。公式の最新版は `:latest` ではなく `ghcr.io/ibis-ssl/duck-tracker:main` です。

| 目的 | 指定 | 取得方法 |
| --- | --- | --- |
| 手元の版を使う | `DUCK_TRACKER_REVISION=<コミットID>` のみ | 外部から取得しない |
| 公開後に最新版を追う | `DUCK_TRACKER_IMAGE` と `DUCK_TRACKER_REVISION` を解除 | 毎回更新を確認 |
| 試験した版に固定する | `DUCK_TRACKER_IMAGE=ghcr.io/ibis-ssl/duck-tracker@sha256:<ダイジェスト>` | 手元になければ取得 |

`DUCK_TRACKER_IMAGE` は版指定より優先されます。`local` を指定した場合は起動時に版指定も必要です。単独起動では、環境変数より `duck_image` 引数が優先されます。

## 確認した範囲

### 現行版の構成と起動条件

[Crane 7e4da03](https://github.com/ibis-ssl/crane/commit/7e4da03b09024ade005f68692a371b0ea40c3fd2) の [設定テスト](../scripts/test-dev-tracker.sh)で、既定、Duck 有効、無効なプロファイル、別の作業コピー、ソースがない場合を確認しました。シミュレーションと実機の設定は Docker Compose で解決しました。

起動スクリプトの分岐は、実際の起動・停止とネットワーク設定を代役に置き換えて確認しました。ローカル版の指定が必要なのは、その版の Duck を起動するときです。Duck を使わない起動や停止、設定の照会には不要です。

### 隔離した WSL でのシミュレーション

**Duck だけを止めると、Vision と ER-Force の出力が続いても、Crane の追跡結果の受信は 0 件になりました。** Duck を再開すると受信も再開しました。

Crane `7e4da03` と、試験開始時の [Duck main（ec51165）](https://github.com/ibis-ssl/Duck/commit/ec511652772717c2e4830243718c56a8498f9a60) を使いました。Duck は SDK コンテナで発行し、同じ版の [Dockerfile](https://github.com/ibis-ssl/Duck/blob/ec511652772717c2e4830243718c56a8498f9a60/Tracker/Tracker.RuntimeHost/Dockerfile) でイメージにしました。下記の #251 のビルドとは別です。

Compose で Duck と ER-Force AutoRef を起動し、シミュレーター、CM4 シミュレーター、Crane は別に起動しました。`rvo2` を使い、トラッカーの追加指定なしに `source=duck_compose` と UDP 11011 を確認しました。

| 計測区間 | Vision | ER-Force | Duck 送信 | Crane 受信・復号 | 球座標一致 |
| --- | ---: | ---: | ---: | ---: | ---: |
| 稼働中（約 7 秒） | 874 | 1,402 | 211 | 210 | 210 |
| Duck だけ停止（約 4 秒） | 500 | 800 | 0 | 0 | 0 |
| 再開（約 6 秒） | 752 | 1,200 | 187 | 188 | 187 |

各区間の先頭 2 秒を除き、同じ区間内で球座標を照合しました。稼働中の最後の 1 件と同じ座標は区間終了の 3.2 ms 後に Crane で、再開後の最初の 1 件と同じ座標は計測開始の 3.9 ms 前に Duck で観測しました。時刻ごとの一対一照合ではありません。

Crane の終了後も Duck と AutoRef は残り、Compose の停止・削除後には試験コンテナが残りませんでした。Crane の終了コードは 0 ですが、子ノード 5 件が停止時に異常終了しました。既定の外部トラッカーでも停止時エラーがあり、原因は未確定です。

試験中の [Duck #250 取り込み後（57cc537）](https://github.com/ibis-ssl/Duck/compare/ec511652772717c2e4830243718c56a8498f9a60...57cc537774cacc23e83bba6dd96942977fccde33) も、RuntimeHost が使う依存関係と既定の設定に変更はありません。更新後の版は試走していません。

### Duck のビルドと未検証事項

[Duck #251 の 97987fba](https://github.com/ibis-ssl/Duck/commit/97987fba857c848c87297a037ca51819e88b8c9d) で、目的の異なる 2 回のビルドを行いました。

**前回の試走版（Duck `afa571a`）との比較**　オフラインの旧ビルダー向けに依存キャッシュと対象ファイル一覧を追加し、最終段は変更せずにビルドしました。ライセンス類を除くアプリ 51 ファイルの SHA-256 が前回の試走版と一致しました。Fizzy 本体の MIT 原文、MCAP の許諾文、第三者表示も確認しました。

**正規のビルド**　BuildKit v0.34.0 で `Dockerfile.source` を変更せずにビルドできました。イメージ内にライセンス 8 件と .NET の表示 2 件を確認しました。この成果物と前回の試走版のバイナリは直接比較していません。

OCI マニフェストのダイジェスト：`sha256:33dae2f9bf9e318fe7af022530252d540fc69cf4da08ac468685afa41144b4cd`

[GHCR への発行](https://github.com/ibis-ssl/Duck/blob/97987fba857c848c87297a037ca51819e88b8c9d/Tracker/Tracker.RuntimeHost/README.md#ghcr-から取得する)は無効です。公開前に配布条件と対応ソースの提供方法を確認し、公開後に匿名でタグとダイジェストを取得して照合する必要があります。

実機試験、GHCR 公開・匿名取得、全サービスを使った試合完走、制御品質は今回の確認範囲外です。
