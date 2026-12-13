# Crane のトラッカーを Duck に切り替える

Crane は起動時に、ボールとロボットの追跡結果をどこから受け取るかを選びます。

- **これまでの構成を使う**：何も指定しなければ `external` です。Crane は外部トラッカーの結果を受信し、Duck 用に Docker を呼びません。
- **Duck を使う**：`tracker:=duck` を指定すると、Crane が Docker で Duck を起動し、受信先を UDP 11010 から 11011 に切り替えます。ホストへの .NET のインストールは不要です。

切り替わるのは Crane の受信先です。Game Controller、AutoRef、録画側の受信設定は変わりません。

![Vision からトラッカーを経て Crane に届く経路。既定は外部トラッカーの UDP 11010、Duck はシミュレーション・実機とも UDP 11011](./crane-duck-tracker.dio.svg)

同じ Duck イメージで、[Crane の起動設定](../crane_bringup/launch/crane.launch.xml)の `sim` 引数に合わせて入出力を切り替えます。

| 用途 | 起動引数 | Duck の設定 | Vision の受信先 | Crane が受け取る追跡結果 |
| --- | --- | --- | --- | --- |
| シミュレーション | `sim:=true` | `sim` | `224.5.23.2:10020` | `224.5.23.2:11011` |
| 実機 | `sim:=false` | `default` | `224.5.23.2:10006` | `127.0.0.1:11011` |

Duck は `--network=host` で起動します。Crane と Docker エンジンが同じ Linux ホストのネットワークを共有するため、実機用の追跡結果をループバックで渡せます。
別ホストの Docker や、ネットワークを共有しないコンテナ内の Crane は対象外です。

## 公開前にローカル版で試す

[Crane #1607](https://github.com/ibis-ssl/crane/pull/1607) と [Duck #251](https://github.com/ibis-ssl/Duck/pull/251) の組み合わせを対象にしています。公式イメージはまだ公開していません。

1. [シミュレーションの通信を隔離](./network.md#シミュレーションの隔離)し、[通常の起動手順](./network.md#起動)でシミュレーターを準備します。
2. [Duck のビルド手順](https://github.com/ibis-ssl/Duck/blob/97987fba857c848c87297a037ca51819e88b8c9d/Tracker/Tracker.RuntimeHost/README.md)で `duck-tracker:<コミットID>` を用意します。手順が main に入るまでは、ビルド前に Duck #251 の版に切り替えます。
3. Crane を起動するシェルで `<コミットID>` をビルドに使った 40 桁の ID に置き換えます。通常の Crane 起動コマンドの代わりに、次を実行します。

```bash
export DUCK_TRACKER_REVISION='<コミットID>'
ros2 launch crane_bringup crane.launch.xml sim:=true planner:=visibility_graph \
  tracker:=duck duck_image:=local
```

実機用は[実機へ切り替える手順](./network.md#実機へ切り替える)に従い、`sim:=false` を指定します。
[自動再起動スクリプト](../scripts/auto_restart.bash)からは環境変数 `CRANE_TRACKER=duck` でも選べます。
起動引数の `tracker:=external` があればそちらが優先されます。実機での受信は未検証です。

### 受信と停止を確認する

起動ログが `source=duck`、`Tracker=11011` であることを確認します。
次に、`/world_model` の `delay_checkpoints` で `tracker_udp_received`（受信）と `tracker_parsed`（復号）が更新され続けるかを確認します。
座標だけでは、Vision の情報で補った場合と区別できません。

Crane を終了すると、一緒に起動した Duck コンテナが自動で削除されます。
Docker が使えない、イメージを取得できない、同名コンテナがある、といった場合は起動を中断します。
Duck が途中で終了した場合も Crane は停止し、別のトラッカーには切り替わりません。

## 公開後に利用する版を選ぶ

「最新版」はテスト後に発行した `ghcr.io/ibis-ssl/duck-tracker:main` です。`:latest` ではありません。
試験を再現するときはイメージの内容を特定するダイジェストで固定します。

| 目的 | `tracker:=duck` に追加する指定 | Docker の動作 |
| --- | --- | --- |
| 発行済みの最新版を追う | 版指定なし、または `duck_image:=ghcr.io/ibis-ssl/duck-tracker:main` | 毎回更新を確認 |
| 試験した内容に固定する | `duck_image:=ghcr.io/ibis-ssl/duck-tracker@sha256:<64桁の値>` | 手元になければ取得 |
| 他のタグを使う | `duck_image:=ghcr.io/ibis-ssl/duck-tracker:sha-<コミットID>` など | 手元になければ取得 |
| 手元の版だけを使う | `duck_image:=local` と環境変数 `DUCK_TRACKER_REVISION` | 外部から取得しない |

起動引数 `duck_image` は環境変数 `DUCK_TRACKER_IMAGE` より優先されます。
どちらも指定せず `DUCK_TRACKER_REVISION` だけを設定すると、ローカル版を使います。
公式の最新版に戻すには、次のように版指定を外します。

```bash
unset DUCK_TRACKER_IMAGE DUCK_TRACKER_REVISION
ros2 launch crane_bringup crane.launch.xml sim:=true planner:=visibility_graph tracker:=duck
```

## シミュレーションで確認したこと

外部ネットワークから隔離した WSL で [Crane `2bf736b`](https://github.com/ibis-ssl/crane/commit/2bf736b0b7a61f9d9bad696b0883aba773fd553f) と [Duck `afa571a`](https://github.com/ibis-ssl/Duck/commit/afa571a0dd8e9e9a1ef75be64fd0ce5caffe572b) を使いました。
通常の起動経路でローカルイメージを選び、Docker の `--network=host` は変更していません。
試走時のプランナーは上の起動例と異なり `planner:=rvo2` です。

### ボール座標の採用

起動直後の 2 秒を除いた約 7 秒間で、**Crane が受信・復号を記録した 213 件すべてで、採用したボール座標が Duck の送信値と一致**しました。

| 観測点 | 件数 |
| --- | ---: |
| Vision の入力 | 876（カメラ 2 台で各 438） |
| Duck の送信 | 214（各 22 台） |
| Crane の受信・復号 | 213 |
| 受信・復号記録と座標の一致 | 213 / 213 |

このうち 1 件は計測開始直前の送信です。送信と受信の両方を同じ計測区間に限ると、214 件の送信のうち 212 件が対応しました。
残り 2 件は個別の反映を特定できていません。全送信が届いたことを示す結果ではありません。

### 終了時の動作

| 操作・条件 | 結果 |
| --- | --- |
| Crane に停止要求 | 一緒に起動した Duck が終了し、コンテナも自動削除された |
| `crane-duck-tracker` が既に稼働中 | Docker は終了値 125。起動は中断し、先行コンテナは稼働を継続した |
| Duck を強制終了 | Docker は終了値 137。Crane も停止した |

**障害の判定には子プロセスのログを使います。** 上の 3 ケースで `ros2 launch` の終了値はすべて 0 でした。
Crane の 5 ノードの停止時エラーは、Duck を起動しない既定の `external` でも再現しました。原因は未確定です。

### 試走版と再構築版の差

試走後に [Duck `97987fba`](https://github.com/ibis-ssl/Duck/commit/97987fba857c848c87297a037ca51819e88b8c9d) を再構築しました。
ライセンス類を除くアプリ 51 ファイルの SHA-256 は試走版とすべて一致しました。
別途、Fizzy 本体の MIT 原文、MCAP の許諾文、第三者表示の同梱を確認しました。

オフラインの旧ビルダー用に依存キャッシュと対象ファイル一覧を追加しました。
最終段は正規の Dockerfile と同一ですが、BuildKit で無変更のまま再構築した結果ではありません。

## 配布条件と未検証の範囲

GitHub Container Registry（GHCR）への発行は無効です。[Duck 側の発行手順](https://github.com/ibis-ssl/Duck/blob/97987fba857c848c87297a037ca51819e88b8c9d/Tracker/Tracker.RuntimeHost/README.md#ghcr-から取得する)では、次の順に確認します。

1. 管理者が名前の競合、生成コードを含む配布条件、対応ソースの提供方法を確認します。
2. 有効化後は main への push でテストに合格し、発行直前も先頭の版だけに `main` と `sha-<コミットID>` を付けて発行します。初回は管理者がパッケージの紐付けと公開範囲を確認します。
3. 公開後、未ログインで 2 タグとダイジェストを取得し、発行元、コミット、内容を照合します。

実機での試験、GHCR 発行、匿名取得は未実施です。
シミュレーターでは位置のずれによる指令破棄も 4 件ありました。制御品質と試合完走は今回の判定に含めていません。
