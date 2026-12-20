# ネットワークと実機通信

パケット形式、宛先とポート、停止判定、cm4-sim の構成は [ibis-ssl/specs](https://github.com/ibis-ssl/specs)（リポジトリ直下の `specs/` サブモジュール）が正本です。このページには Crane 側の設定・手順・制約だけを置きます。

- [宛先とポート](https://github.com/ibis-ssl/specs/blob/main/common/system_overview.md#機体番号とネットワーク) / [制御パケット](https://github.com/ibis-ssl/specs/blob/main/common/control_packet.md) / [位置制御設定パケット](https://github.com/ibis-ssl/specs/blob/main/common/config_packet.md) / [フィードバックパケット](https://github.com/ibis-ssl/specs/blob/main/common/feedback_packet.md)
- [停止判定](https://github.com/ibis-ssl/specs/blob/main/common/safety_stop.md) / [シミュレーション（cm4-sim）](https://github.com/ibis-ssl/specs/blob/main/pc/simulation.md) / [crane との連携](https://github.com/ibis-ssl/specs/blob/main/pc/crane_integration.md)
- [走行制御の分担](https://github.com/ibis-ssl/specs/blob/main/common/motion_control.md) / [走行制御の拡張パケット](https://github.com/ibis-ssl/specs/blob/main/common/motion_control_packets.md) / [拡張制御モード](https://github.com/ibis-ssl/specs/blob/main/common/control_modes.md) / [共通状態パケット](https://github.com/ibis-ssl/specs/blob/main/common/cm4_status_packet.md) / [Atlas の責務・互換設計](https://github.com/ibis-ssl/specs/blob/main/common/atlas_can.md) / [Atlas 駆動状態](https://github.com/ibis-ssl/specs/blob/main/common/drive_status.md)

## シミュレーションの隔離

host network のシミュレータは、起動前にマルチキャストをホスト内へ隔離します。物理Wi-Fi/LANへの漏洩でアクセスポイントが過負荷になった事例があります。

リポジトリルートで手動適用する場合:

```bash
sudo ./scripts/setup-multicast.sh
```

[setup-multicast.sh](https://github.com/ibis-ssl/crane/blob/develop/scripts/setup-multicast.sh) は、ループバックのマルチキャスト有効化・経路設定と、物理インターフェースへのSSLマルチキャスト送出の遮断を行います。送信元をインターフェースに束縛するツールがあるため、経路設定だけでは不十分です。

Docker開発・シナリオ・対戦テストの起動スクリプトは隔離を適用し、失敗時は起動を中断します。Composeを直接起動するときも、この前提を満たしてください。

再起動やファイアウォール設定変更後は再確認します。Game Controllerの起動直後だけの `operation not permitted` は遮断による場合がありますが、`Sending UDP datagram failed` や `messageGen unresponsive` が連続する場合は経路・隔離状態を確認して再適用します。シミュレーション中に遮断ルールだけを外さないでください。

## 実機へ切り替える

1. シミュレータとローカルのGame Controllerを停止する。
2. `./scripts/docker-dev.sh real` を使う。Crane用の遮断ルールを解除し、ループバック向けマルチキャスト経路が残っていれば起動を中断する。
3. 経路の警告が出た場合は、他用途のDDS通信への影響を確認し、スクリプトが表示する解除手順を実行してから再起動する。大会ネットワーク側のインターフェースへ経路を合わせる。
4. `sim:=false` で起動し、[試合チェック](match.md)で実際の受信と指令を確認する。

解除の正本は [restore-real-network.sh](https://github.com/ibis-ssl/crane/blob/develop/scripts/restore-real-network.sh)。単に `sim:=false` を指定してもホストの隔離設定は解除されません。

## 接続先を確認する

| 通信 | 設定・実装 |
|---|---|
| Vision / Referee / Tracker、送信先の起動設定 | [起動設定](../crane_bringup/launch/crane.launch.xml) |
| ロボットへの送信形式・宛先 | [ibis_sender_node.cpp](https://github.com/ibis-ssl/crane/blob/develop/crane_sender/src/ibis_sender_node.cpp) |
| ロボットのフィードバック受信 | [crane_robot_receiver](https://github.com/ibis-ssl/crane/tree/develop/crane_robot_receiver) |
| Docker側のサービス接続 | [開発環境のCompose](https://github.com/ibis-ssl/crane/blob/develop/docker/dev/docker-compose.yaml) |

送受信側のアドレス・ポート・チーム設定を合わせ、起動ログと使用中の設定で確認します。

指令の宛先は `ibis_sender_node` のパラメータ `unicast_to_robot_ip` で切り替わり、`sim:=false` では各機体の CM4、`sim:=true` では機体 N を `127.0.0.1:(12400 + N)` の `cm4-sim` へ送ります。フィードバックは実機・シミュレーションとも常に multicast で受けます。

受信ノードは共通仕様の同期値でOrionと4WSを識別し、初回と機種変更時に機体番号と機種をログに出します。4WSで姿勢または位置が未取得の場合は受信統計だけを更新し、制御用の集計・配信から除外します。

## トラッカーの選択と録画

**Compose で起動する配信元は複数選択、Crane が使う配信元は一つ**です。ホストに .NET は不要です。

### Compose で配信元を選ぶ

[`docker/dev/docker-compose.yaml`](../docker/dev/docker-compose.yaml) の `services:` の先頭で、起動したいトラッカーの行だけコメントを外します。初期状態は ER-Force のみです。下は両方を起動する例です。

```yaml
services:
  <<:
    - *erforce-tracking
    - *duck-tracking
    - *standard-consumers  # GC と SSL ログのため、この行は残す
```

| コメントを外す行 | Duck 出力 | ER-Force 公開出力 | SSL ログの追跡元 |
|---|---|---|---|
| `erforce-tracking` | なし | 11010 | ER-Force |
| `duck-tracking` | 11010 | なし | Duck |
| 両方 | 11010 | 11010 | Duck と ER-Force（1つの公式ログ） |
| なし | なし | なし | 11010 で待受（ローカル配信元なし） |

**シミュレーションでも実機でも、追跡元は同じ Compose のコメントで選択します。** 保存したら、起動先に合う行だけを実行します。実機で Duck を起動する場合は、先に[専用 LAN の送信元を確認](#実機のネットワーク)してください。

| 起動先 | 実行するコマンド（1つだけ） |
|---|---|
| シミュレーション | `./scripts/docker-dev.sh sim up -d` |
| 実機 | `./scripts/docker-dev.sh real up -d` |

併用時は、Duck と ER-Force が同じ生 Vision を受け、両方とも `224.5.23.2` の同じポート（**既定は sim・real ともに 11010**）に追跡結果を配信します。Crane、Game Controller、SSL レコーダー、Vision Client はこの公開ポートを受信します。パケット内の `uuid` と `source_name` で配信元を判別できます。SSL レコーダーはパケットを選別せず、**両方の結果を1つの公式ログにそのまま記録**します。

**Duck だけをトラッカーとして選んだ場合も、ER-Force は自動審判のために起動します。**反則判定は Game Controller に送ります。ER-Force の行が無効な場合（Duck だけ、またはどちらも選ばない場合）は、sim・real ともに AutoRef の非公開追跡だけを `11019` に送ります。AutoRef 自体の計算は止めず、選んでいない出力を公開ポートに混ぜないためです。表は開発用の `docker-dev.sh` に限った値で、外部から配信されるトラッカーや単体ノードの既定ポートは変更しません。実機とシミュレーションでネットワークの設定も切り替えるため、生の `docker compose up` で代用しません。

運転中の構成を変える場合は、録画の区切りで、**今のコメントのまま** 起動時と同じモードで `./scripts/docker-dev.sh sim down` または `./scripts/docker-dev.sh real down` を実行して停止してから編集します。異なる選択の配信元・GC・SSL ログが動いていれば、新しい構成の起動は自動停止せずに中断します。別プロジェクト・別ホストの送信元は検出しません。Crane の受信元だけを変えるときは Compose の停止・編集は不要です。

`--manual-tracker` はホストで別に動かす開発モードです。通常の Duck 単独構成とは異なり、Compose 側のトラッカーと AutoRef の起動を省きます。

#### 設定だけを確認する（任意）

起動前に選択内容を見たいときは `./scripts/docker-dev.sh sim config --services` を実行し、先頭の「Composeで選択した追跡出力」を確認します。このコマンドは設定を表示するだけで、追跡元の選択も起動もしません。

### 併用中に Crane の追跡元だけを選ぶ

開発用 Compose は sim・real ともに既存の `crane.launch.xml` の受信先（11010）に配信します。Crane は配信元の名前から、世界モデルに使う追跡元を一つ選びます。次の **どちらか一方**を実行してください（実機は `sim:=false`）。切り替えるときは Crane だけを再起動します。

```bash
ros2 launch crane_bringup crane.launch.xml sim:=true tracker_source:=duck
# または
ros2 launch crane_bringup crane.launch.xml sim:=true tracker_source:=erforce
```

| `tracker_source` | 既定の受信ポート（sim・real共通） | 受け付ける `source_name` |
|---|---:|---|
| `duck` | 11010 | `duck-crane` |
| `erforce` | 11010 | `ER-FORCE` |
| `port`（省略時） | 11010 | 最初の有効な配信元に固定。名前なしでも UUID があれば使用 |

- **名前を指定した場合**：その名前の最初の UUID に固定します。同じ UUID であれば、後のフレームで名前が省略されても処理します。UUID が空のフレームは使いません。
- **指定しない場合**：最初に届いた有効な1系統に固定します。どちらが先に届くかは保証しません。
- どちらの設定でも、選択元が途絶えても自動で乗り換えません。選択元の再起動で UUID が変わったら Crane も再起動してください。
- 同じ名前・同じ UUID の送信元同士は区別できません。同じ設定の Duck を同じ宛先に重ねて起動しないでください。

通常の構成では `tracker_port` の指定は不要です。**公開ポートを変える場合だけ**、録画を終了して同じモードで `down` してから、次のように番号を1か所で設定します（実機は `real` と `sim:=false`）。

```bash
export TRACKER_PORT=10010
./scripts/docker-dev.sh sim up -d
ros2 launch crane_bringup crane.launch.xml sim:=true tracker_source:=duck tracker_port:="$TRACKER_PORT"
```

Duck、ER-Force の公開出力、Game Controller、SSL レコーダーは同じ値を使います。Crane を別のシェルから起動する場合も同じ値を渡します。Vision Client は初回起動時にモード・ポート別の設定を作り、他の設定はそのまま引き継ぎます（既定以外の初回のみ `jq` が必要）。`11019`（非公開の自動審判用）と、生 Vision の受信ポート（既定は sim `10020`、real `10006`）は選べません。既定に戻すには `down` 後に `unset TRACKER_PORT` して通常どおり起動します。

現行の Vision Client の画面で選択・自動監視できるのは `11010` と `10010` です。選択中のポートに受信があれば両方が流れていても切り替えません。選択中の受信が途絶え、もう一方だけが流れると、そちらを選んで保存します。元の配信が戻っても現在の配信が続く間は戻りません。戻す場合は設定の Tracker で元の番号を選び、**Save** します。それ以外のポートは設定ファイルから受信できても画面の監視・選択の対象外です。Viewer の選択は Crane や SSL ログを変えません。

この指定で変わるのは Crane の `/world_model` だけです。Game Controller は未指定なら先着した1系統を使い、約1秒受信が途絶えれば残った配信元へ切り替えます。GC の使用元と Vision Client の表示元はそれぞれ別に選べます。Crane の選択によらず SSL ログには公開した全配信元が残り、自動審判と ROS の録画設定も変わりません。

シミュレーションの Vision は `224.5.23.2:10020` です。受信は `/world_model` の `delay_checkpoints` で
`tracker_udp_received` と `tracker_parsed` の更新を確認します。座標だけでは Vision による代替表示と区別できません。

### MCAP 録画

どの構成でも、Crane の起動時に `record:=true`（既定）または `record:=false` で切り替えます。

```bash
ros2 launch crane_bringup crane.launch.xml sim:=true planner:=visibility_graph record:=false
```

録画すると、起動したディレクトリの `rosbag2_…/` に `/world_model` などを含む `*.mcap.zstd` ができます。
Compose の `ssl-log-recorder` は別の SSL ログです。`--minimal` では SSL ログを起動せず、MCAP の設定は変わりません。

### 実機のネットワーク

[実機へ切り替える](#実機へ切り替える)手順で `sim` を `real`、`sim:=true` を `sim:=false` に変更します。
実機の既定では Vision を 10006、追跡結果を `224.5.23.2:11010` で受けます。Duck、ER-Force、または両方のどれを選んでも、この既定の公開先は変わりません。Vision Client の設定は `docker/dev/ssl-vision-client-config.sim.json` と `ssl-vision-client-config.real.json` に分けて保存します。既存の共有設定をカスタマイズしていた場合は、必要な値だけを使うモードのファイルへ移してください。

**専用 LAN で、使用する公開ポート（既定 11010）に起動対象以外のトラッカーが配信していないことを確認してから**、
`./scripts/docker-dev.sh real up -d` で起動します。起動スクリプトは LAN 上の他の配信元を検出・停止しません。AutoRef は sim では 11003、real では 10003 の審判パケットの送信元へ TCP 10007 で接続します。非公開追跡の 11019 は別ポートであり、実機 LAN への送出自体を止めるものではありません。

### Duck イメージの選び方

環境変数は `docker-dev.sh` を実行する端末で設定します。

| 使いたい版 | 環境変数 | 取得方法 |
|---|---|---|
| ローカル版 | `DUCK_TRACKER_REVISION=<コミットID>` | 手元だけで探す（`never`） |
| 最新版 | 両変数を解除 | `ghcr.io/ibis-ssl/duck-tracker:main` を毎回確認（`always`） |
| 試験した版を固定 | `DUCK_TRACKER_IMAGE=ghcr.io/ibis-ssl/duck-tracker@sha256:…` | 手元になければ取得（`missing`） |

`DUCK_TRACKER_IMAGE` は `DUCK_TRACKER_REVISION` より優先し、`local` を指定したときだけ版指定が必要です。
公式の `:main` 以外の明示タグは `missing` です。

## ロボット側の位置制御

位置制御ループはシステム全体で 1 つだけで、ロボットの CM4（シミュレーションでは `cm4-sim`）が閉じます。Crane 側に位置制御ループを作らないでください。Crane は位置指令を送るだけなので、無線区間は制御ループの外側に出ます。制御則と既定値は [CM4 の位置制御](https://github.com/ibis-ssl/Orion_CM4/blob/main/doc/position_control.md) を参照してください。

| プランナー | ROS 制御モード | ワイヤ制御モード | CM4 / `cm4-sim` の動作 |
|---|---|---|---|
| `visibility_graph` | `POSITION_TARGET_MODE` (1) | mode 4 | 位置制御ループを回す |
| `rvo2` | `POLAR_VELOCITY_TARGET_MODE` (3) | mode 3 | 位置制御せずそのまま転送 |

### 起動

```bash
# シミュレーション（sim-erforce プロファイルで erforce-sim と cm4-sim が起動する）
./scripts/docker-dev.sh
ros2 launch crane_bringup crane.launch.xml sim:=true planner:=visibility_graph

# 実機
./scripts/docker-dev.sh real
ros2 launch crane_bringup crane.launch.xml sim:=false planner:=visibility_graph
```

`cm4-sim` が使う unicast のフィードバックポートは、観測のためでも別プロセスで bind しないでください。配送が片方に偏り、位置制御が効かなくなります。観測は再配信先の multicast で行います（理由は [シミュレーションの注意点](https://github.com/ibis-ssl/specs/blob/main/pc/simulation.md#ポート)）。

### ゲインの設定

[ibis_sender_node](https://github.com/ibis-ssl/crane/blob/develop/crane_sender/src/ibis_sender_node.cpp) は 1 秒ごとにパラメータを読み直し、[位置制御設定パケット](https://github.com/ibis-ssl/specs/blob/main/common/config_packet.md)を送ります。受理範囲を外れた値はデータグラムごと捨てられるので、範囲は specs で確認してください。

- `position_control.kp` / `ki` / `kd`: PID ゲイン（`ki` / `kd` の既定は `0.0` で P 制御）。移動中は速度上限に張り付いて積分が止まるので、`ki` は到達後の定常偏差を消すためのもの。追従を速くしたいときは `kp` を上げる
- `position_control.deceleration`: 最大減速度 [m/s²]
- `position_control.tolerance`: 目標到達の許容誤差 [m]
- `position_control.config_port`: 宛先ポート

稼働中に `ros2 param set` で変えれば再起動なしで反映されます。CM4 は値が変わったときだけ `位置制御の設定を更新: kp ... / ki ... / kd ...` をログに出すので、反映はこのログで確認します。

```bash
ros2 param set /ibis_sender position_control.kp 2.5
ros2 param get /ibis_sender position_control.kp
```

設定パケットの形式は crane と CM4 で完全一致を要求されます。形式を変えたときは、Orion_CM4 側でイメージを発行したあと、`docker/dev/docker-compose.yaml`、`docker/scenario/docker-compose.yaml`（`.local.yaml` を含む）、`docker/match-vs-tigers/docker-compose.yaml` の `CM4_SIM_TAG` 既定値を更新します。更新しないと `cm4-sim` がゲイン設定を全数拒否します（[Docker イメージ](https://github.com/ibis-ssl/specs/blob/main/pc/simulation.md#dockerイメージ)）。

### 送った値の記録

CM4 は ACK を返さないので、bag から送信内容を追えるよう、送信ノードは次のトピックを publish します。どちらも `record:=true` の記録対象です。

- `/position_control_config`（[`crane_msgs/msg/PositionControlConfig`](https://github.com/ibis-ssl/crane/blob/develop/crane_msgs/msg/PositionControlConfig.msg)）: 設定パケットと同じ内容。送信と同じ経路なので、`/robot_commands` が流れている間だけ最大 1 Hz で出ます。vision が落ちて world model が更新されない区間は送信も publish も止まり、トピックが途切れます。現在値はパラメータを引いてください。
- `/sent_robot_commands`（`crane_msgs/msg/RobotCommands`）: 送信直後の指令。`/robot_commands` に含まれない値を `planning_factors`（`SenderVisionAvailable` / `SenderWireMode` / `SenderLinearVelocityLimit` / `SenderAccelerationLimit` / `SenderElapsedVisionMs`）に、UDP 送信の成否を `SenderSent`（1/0）に載せます。world model を一度も受信していない起動直後を除き `/robot_commands` の 1 フレームにつき 1 件出るので、`/sent_robot_commands` に無いフレームは送信ノードが処理していない、`SenderSent=0` のフレームは送信に失敗した、と切り分けられます。

送信に失敗した場合も値は `sent: false` として残ります。`sent: true` や `SenderSent=1` はソケットへ渡せたことだけを示し、ロボットが受け取った証拠ではありません。

```bash
# bag に記録されたゲインを時刻つきで読む（echo を先に起動してから再生する）
ros2 topic echo /position_control_config &
ros2 bag play --rate 10 <bag>
```

### 指令に載せる値

- `VISION_GLOBAL_*` には Tracker の推定値を外挿せずに入れます。`LATENCY_TIME_MS` は送った観測の遅延を表し、Main の遅延補償と二重にならないようにします（[制御パケット](https://github.com/ibis-ssl/specs/blob/main/common/control_packet.md#各フィールドの使われ方)）。
- 指令の byte 61..62 に機体ごとの送信連番を載せ、FLAGS の `SEQUENCE_VALID` を立てる機能は、既定で無効です。送信先の SBC が拡張に対応するまでは bit 6・7 を 0 にする必要があり、現行の Atlas Main はいずれかが 1 のフレームを拒否します。拡張に対応した構成でだけ `tx_sequence.enabled` を `true` にしてください。連番はデータグラムを送れた機体だけ進みます（[FLAGS](https://github.com/ibis-ssl/specs/blob/main/common/control_packet.md#flags)、[送信連番](https://github.com/ibis-ssl/specs/blob/main/common/motion_control_packets.md#送信連番)。実装待ちの仕様）。

### 位置制御設定の版

設定パケットは既定で version 2（28 バイト）を送ります。`position_control.config_version` を 3 にすると、`lateral_acceleration`・`path_deceleration`・`lookahead_distance` を足した 40 バイトを送ります。**全機の CM4 と `cm4-sim` が version 3 に対応してから切り替えてください。** 非対応の CM4 は version 3 を丸ごと拒否し、kp などの更新も反映されなくなります。`cm4-sim` は `CM4_SIM_TAG`（`docker/dev`・`docker/scenario`・`docker/match-vs-tigers` の compose）を version 3 対応のイメージへ更新してから切り替えます。追加項目が範囲外のときは送信せず、ログにエラーを出し、組み立てた設定を `sent=false` で記録します。`path_deceleration` は crane の計画減速度（launch の `planning_deceleration`）と同じ値を送り、`deceleration` とは別に管理します（[加減速の値の管理](https://github.com/ibis-ssl/specs/blob/main/common/motion_control.md#加減速の値の管理実装待ち)、[version 3](https://github.com/ibis-ssl/specs/blob/main/common/motion_control_packets.md#位置制御設定version-3)。実装待ちの仕様）。

`/position_control_config` は version 3 の追加項目（`lateral_acceleration`・`path_deceleration`・`lookahead_distance`）を足したため、型の形が変わっています。この変更より前に記録した bag のこのトピックは、新しいビルドでは読み出せません。旧 bag のゲイン履歴は、記録時のブランチのビルドで読んでください。

## 動かないとき

[診断](diagnostics.md)を確認し、Craneの指令生成、UDP送信、CM4の受信・UART中継、G474の解釈、フィードバックの順に切り分けます。届いているのに動作が違う場合は、モード・座標・単位・パケット互換性を確認します。

位置制御が効かないときは次も確認します。

1. シミュレーションでは `docker ps` で `cm4-sim` が `Up` か。
2. `planner:=visibility_graph` を指定しているか（`rvo2` は mode 3 を出す）。
3. `docker compose -f docker/dev/docker-compose.yaml logs cm4-sim` にパケット破棄や設定の拒否（`位置制御の設定パケットを拒否しました: WrongSize` など）が出ていないか。

## 通信仕様を変更するとき

`RobotCommandSerializedV2` のレイアウトの正本は specs の [制御パケット](https://github.com/ibis-ssl/specs/blob/main/common/control_packet.md) です。Crane の実装は [robot_packet.h](https://github.com/ibis-ssl/crane/blob/develop/crane_sender/include/crane_sender/robot_packet.h) で、各リポジトリの実装との対応は [定義と実装の参照先](https://github.com/ibis-ssl/specs/blob/main/common/control_packet.md#定義と実装の参照先) を参照してください。

1. 各リポジトリのヘッダーを同期し、構造体サイズ・配置・エンディアン、制御モード、[座標・単位](coordinates.md)の解釈を確認する。
2. Crane 側では [crane_packet_forge](https://github.com/ibis-ssl/crane/tree/develop/crane_packet_forge) の `layout.py` と基準ベクタを再生成する。
3. 各プログラムをビルドし、実際の受信・制御・フィードバック、タイミングと欠損時の挙動を統合テストする。
4. specs の該当文書を更新する。

ヘッダーにモードが定義されていても、実機側で制御が実装されているとは限りません。[局所経路計画の実機制約](rvo2_local_planner.md)も確認してください。
