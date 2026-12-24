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
| Vision / Referee / Tracker、送信先の起動設定 | [crane.launch.xml](https://github.com/ibis-ssl/crane/blob/develop/crane_bringup/launch/crane.launch.xml) |
| ロボットへの送信形式・宛先 | [ibis_sender_node.cpp](https://github.com/ibis-ssl/crane/blob/develop/crane_sender/src/ibis_sender_node.cpp) |
| ロボットのフィードバック受信 | [crane_robot_receiver](https://github.com/ibis-ssl/crane/tree/develop/crane_robot_receiver) |
| Docker側のサービス接続 | [開発環境のCompose](https://github.com/ibis-ssl/crane/blob/develop/docker/dev/docker-compose.yaml) |

送受信側のアドレス・ポート・チーム設定を合わせ、起動ログと使用中の設定で確認します。

指令の宛先は `ibis_sender_node` のパラメータ `unicast_to_robot_ip` で切り替わり、`sim:=false` では各機体の CM4、`sim:=true` では機体 N を `127.0.0.1:(12400 + N)` の `cm4-sim` へ送ります。フィードバックは実機・シミュレーションとも常に multicast で受けます。

受信ノードは共通仕様の同期値でOrionと4WSを識別し、初回と機種変更時に機体番号と機種をログに出します。4WSで姿勢または位置が未取得の場合は受信統計だけを更新し、制御用の集計・配信から除外します。

## トラッカーの選択と録画

通常起動では ER-Force が自動審判と追跡を行い、Duck も起動します。ER-Force だけを起動する場合は、[開発用 Compose](../docker/dev/docker-compose.yaml) の Duck 行をコメントアウトします。

```yaml
<<:
  - *erforce-tracking
  - *duck-tracking
```

停止中に設定を変更し、いつもの `./scripts/docker-dev.sh sim up -d` または `./scripts/docker-dev.sh real up -d` で起動します。2つの追跡結果は同じ宛先 `224.5.23.2:11010` に流れ、通常構成の SSL ログには両方が記録されます。

Crane の既定は実績のある ER-Force です。Duck を使う場合だけ `tracker_source:=duck` を指定します。選んだ送信元が2秒（`tracker_source_stale_timeout_sec`）途絶えると警告を出し、条件に合う送信元を選び直します。Duck を再起動して UUID が変わっても追従します。

| 使う追跡元 | Crane の起動引数 |
|---|---|
| ER-Force（既定） | 指定不要、または `tracker_source:=erforce` |
| Duck | `tracker_source:=duck` |

ポートを変える場合は Compose の `TRACKER_PORT` と Crane の `tracker_port` に同じ値を指定します。Crane の受信は `/world_model` の `tracker_udp_received` と `tracker_parsed` の更新、配信元は Crane の起動ログで確認できます。

### 録画の置き場所

rosbag・SSL ログ・Duck ログは、`~/ibis_logs/` に日付と種類で分けて置きます。保存先は環境変数 `IBIS_LOG_DIR` で変えられます。日付はすべて日本時間です。

| 場所 | 内容 | ファイル名の時刻 |
|---|---|---|
| `<日付>/rosbag/` | crane の rosbag（`record:=true`） | 日本時間 |
| `<日付>/ssl/` | 公式ログ `.log.gz` と `.feedback` | UTC |
| `<日付>/duck/` | Duck の録画と標準出力 | UTC |
| `unsorted/` | `docker compose` を直接使ったときの出力 | UTC |

SSL ログと Duck ログの日付は、`docker-dev.sh` でコンテナを作った日です。日をまたいで動かし続けた分も、同じフォルダに入ります。

以前の場所に残っているファイルは、`scripts/organize_logs.py` で移せます。引数のディレクトリ直下にある録画が対象です。既定は移動先の表示だけで、`--apply` で移動します。削除と上書きはしません。

```sh
python3 scripts/organize_logs.py ~/workspace/ibis_ws ~/workspace/ibis_ws/src/crane ~/workspace/ibis_ws/src/crane/duck-logs
```

### Duck のログ

Duck を起動すると、`~/ibis_logs/<日本時間の日付>/duck/` に次が残ります。

| ファイル | 内容 |
|---|---|
| `match-<UTC>-<id>.mcap` | Duck の試合録画。受信した Vision 原文と追跡結果。起動ごとに1つ（`RuntimeHost__MatchRecording__DirectoryPath`） |
| `YYYY-MM-DD_HH-MM-SS.duck.log` | コンテナの標準出力。名前はコンテナの起動時刻（UTC）で、公式ログと同じ書式。`docker-dev.sh` の `up`/`down`/`stop` などの前に保存する |

Duck の追跡結果は、`source_name=duck-crane` として公式ログ `.log.gz` にも入ります（ER-Force と同じ 11010）。MCAP は容量が大きくなるので、不要になったら削除してください。`docker compose` を直接使う場合は、先に `mkdir -p ~/ibis_logs/unsorted/{ssl,duck}` を実行します。

### MCAP 録画

どの構成でも、Crane の起動時に `record:=true`（既定）または `record:=false` で切り替えます。

```bash
ros2 launch crane_bringup crane.launch.xml sim:=true planner:=visibility_graph record:=false
```

録画すると、起動したディレクトリの `rosbag2_…/` に `/world_model` などを含む `*.mcap.zstd` ができます。
Compose の `ssl-log-recorder` は別の SSL ログです。`--minimal` では SSL ログを起動せず、MCAP の設定は変わりません。

### 実機のネットワーク

[実機へ切り替える](#実機へ切り替える)手順で `sim` を `real`、`sim:=true` を `sim:=false` に変更します。
Vision は 10006、Crane の受信先はシミュレーションと同じ `224.5.23.2:11010` です。

実機LANで Duck を追加する前に、配信してよいネットワークであることを確認してください。通常・最小・手動の起動モードは従来どおりです。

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

- `position_control.kp` / `ki` / `kd`: PID ゲイン（`ki` / `kd` の既定は `0.0` で P 制御）。移動中は速度上限に張り付いて積分が止まるので、`ki` は到達後の定常偏差を消すためのもの。追従を速くしたいときは `kp` を上げる。launch の既定は `kp` 12・`deceleration` 6.5 m/s²（launch 引数 `position_control_kp`・`position_control_deceleration`）。8番機の実機で、CM4 の遅延補償（`--latency-comp-ms 100`）と組み合わせて確認した値（[結果](logs/2026-12-20_orion8-latency-compensation-result.md)）で、遅延補償のない CM4 では行き過ぎるので下げる（Atlas は `atlas_position_control.*` を使う）。`deceleration` は Main の減速上限（`robot_acceleration.deceleration_high`）とは別の launch 引数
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

設定パケットは、launch の既定（`position_control_config_version:=3`）で version 3（40 バイト）を送ります。version 2（28 バイト）に `lateral_acceleration`・`path_deceleration`・`lookahead_distance` を足したものです。version 2 では CM4 の `path_deceleration` が 1.2 のままになり、crane の計画減速度と食い違います。**全機の CM4 と `cm4-sim` を version 3 対応版にしてから走らせてください。** 非対応の CM4 は version 3 を丸ごと拒否し、kp などの更新も反映されなくなります。`cm4-sim` は `CM4_SIM_TAG`（`docker/dev`・`docker/scenario`・`docker/match-vs-tigers` の compose）を version 3 対応のイメージへ更新します。追加項目が範囲外のときは送信せず、ログにエラーを出し、組み立てた設定を `sent=false` で記録します。`path_deceleration` は crane の計画減速度（launch の `planning_deceleration`）と同じ値を送り、`deceleration` とは別に管理します（[加減速の値の管理](https://github.com/ibis-ssl/specs/blob/main/common/motion_control.md#加減速の値の管理実装待ち)、[version 3](https://github.com/ibis-ssl/specs/blob/main/common/motion_control_packets.md#位置制御設定version-3)。実装待ちの仕様）。

`/position_control_config` は version 3 の追加項目（`lateral_acceleration`・`path_deceleration`・`lookahead_distance`）を足したため、型の形が変わっています。この変更より前に記録した bag のこのトピックは、新しいビルドでは読み出せません。旧 bag のゲイン履歴は、記録時のブランチのビルドで読んでください。

## Atlas（4WS）の手動操作経路（実験的）

Atlas は通常の AI 走行（mode 4、AI 駆動許可）に未対応で、Main が AI 駆動許可（0x80）を出しません（[駆動状態通知](https://github.com/ibis-ssl/specs/blob/main/common/drive_status.md)、[拡張制御モード](https://github.com/ibis-ssl/specs/blob/main/common/control_modes.md)）。代わりに、手動操作用の `PAD_POLAR` 付きの極座標指令を crane から送る経路があります。既定は Mode 5 の極座標 A1（[Atlas 極座標 A1](https://github.com/ibis-ssl/specs/blob/main/common/control_modes.md)）で、パラメータで Mode 3 に切り替えられます。**仕様上の PAD_POLAR は手動操作用で、通常の AI 指令では 0 にします**（[極座標手動操作](https://github.com/ibis-ssl/specs/blob/main/common/control_packet.md#atlasの極座標手動操作)、[停止判定](https://github.com/ibis-ssl/specs/blob/main/common/safety_stop.md#atlasの極座標手動操作)）。この経路は手動操作の流用で、ベンチ試験用です。競技では使わず、AI 用の駆動許可が実装されたら置き換えます。実装は [atlas_pad_polar.hpp](https://github.com/ibis-ssl/crane/blob/develop/crane_sender/include/crane_sender/atlas_pad_polar.hpp) と [ibis_sender_node.cpp](https://github.com/ibis-ssl/crane/blob/develop/crane_sender/src/ibis_sender_node.cpp) です。

### 有効にする条件

- `ibis_sender_node` のパラメータ `atlas_pad_polar.robot_ids`（機体番号の配列、既定は空）に、対象の機体を指定します。起動時にだけ読むので、稼働中の変更はできません。`crane.launch.xml` の引数 `atlas_pad_polar_robot_ids:="[0]"` で渡せます（既定 `[-1]` は対象なし）。位置指令の経路頂点を追従に使うかは、引数 `atlas_use_path`（既定 true）で切り替えます。
- 対象でも、`/robot_feedback` で 4WS と判別できるまでは通常の送信経路のままです。Orion や機種不明の機体は、対象に指定しても通常経路です。
- 送るモードは `atlas_pad_polar.mode`（5 が既定、3 も選べる）で決めます。Mode 5 A1 の次の値もパラメータで変えられます。既定は Orion_CM4 の参照 GUI と同じです。範囲外の値は仕様の範囲に丸めます。

  | パラメータ | 既定 | 意味 |
  |---|---|---|
  | `atlas_pad_polar.agility` | 1.0 | 機動性（0〜1） |
  | `atlas_pad_polar.yaw_priority` | 0.6 | 方位優先度（0〜1） |
  | `atlas_pad_polar.reversal_speed_mm_s` | 150 | 駆動反転を許す速度の上限（0〜500 mm/s） |
  | `atlas_pad_polar.lookahead_ms` | 20 | 並進方向の先読み（0〜80 ms） |

- プランナーは `rvo2`（速度指令）か `visibility_graph`（位置指令）を使えます。Atlas には CM4 の位置制御が無いので、`visibility_graph` の位置指令（mode 4）は sender が CM4 の [位置制御](https://github.com/ibis-ssl/Orion_CM4/blob/main/doc/position_control.md)と同じ式で極座標速度に変換します。実装は [atlas_position_control.hpp](https://github.com/ibis-ssl/crane/blob/develop/crane_sender/include/crane_sender/atlas_position_control.hpp) です。ゲインの kp・deceleration は `atlas_position_control.*`（既定 2.0・3.0。launch 引数 `atlas_position_control_kp`・`atlas_position_control_deceleration`）で、CM4 の遅延補償を通らないため `position_control.*` とは別です。tolerance・lateral_acceleration・path_deceleration・lookahead_distance は `position_control.*` を共用します。経路頂点が有効なら、[経路追従の候補](https://github.com/ibis-ssl/specs/blob/main/proposals/motion_control_packets.md#経路追従の候補)（検討中の手順）で目標点と速度上限を決めます。`atlas_pad_polar.use_path` を `false` にすると基本指令（サブゴールと終端速度）だけを使います（既定は `true`）。経路ビット（bit 6）は PAD_POLAR では送りません。入力が非有限などで変換できないとき、Vision が無効なとき、最後の検出から 500 ms を超えたとき（odom 代用中を除く）は、停止付きの指令になります。
- 機体側の条件は次のとおりです。条件は crane から確認できず、満たさなければ走りません。
  - SW7 を 0〜2 にし、全輪を浮かせて固定する。
  - 操舵初期校正を済ませる。crane は校正指令（STEER_INIT）を送りません。校正が済むと、駆動状態通知の操舵範囲が全軸で有効になります。
    crane の起動し直しなどで指令が途切れると Main は待機に戻り、操舵範囲が無効になります（2026-12-20 に実機で確認）。そのたびに、再校正が必要です。
  - 非常停止を押せる状態にする。手順の正本は [4WS_MainFW の atlas_bringup.md](https://github.com/ibis-ssl/4WS_MainFW/blob/main/doc/atlas_bringup.md#j13で極座標手動操作)。

### 送る内容

`PAD_POLAR` の指令は、Mode 5 A1（または Mode 3）で FLAGS を `PAD_POLAR`・Vision 有効・`STOP_EMERGENCY` に限ります。したがって**この経路ではキック・ドリブル・チップを使えません**（0 にします）。経路・連番の bit 6・7 も 0 です。位置制御設定パケット（12350）は、この経路の機体には送りません。

Mode 5 A1 では、操舵の方式を 1（SBC が基準角を計算）にし、基準角は 4 輪とも 0 rad で送ります。A1 の byte 配置は [crane_sender の robot_packet.h](https://github.com/ibis-ssl/crane/blob/develop/crane_sender/include/crane_sender/robot_packet.h) と仕様を参照してください。方式 1 は、操舵範囲が全軸で有効かつ 40 ms 以内に更新されていることを求めます。満たさないと、非停止の指令が通常の停止に変わります。0番機の Radxa は Mode 5 A1 を受け付けました。

準備から走行までの流れは、駆動状態通知（`/robot_feedback` の `drive_state`）で進めます。

1. 停止付き（`STOP_EMERGENCY`）の準備指令を送る。
2. 状態が 1（手動操作の準備完了）になったら、非停止・速度 0 に切り替え、そのときの機体の方位を維持します。
3. 状態が 2（操作中）になったら、並進方向と目標方位をフィールド座標のまま送ります。

対象機では[FIELD_YAW](https://github.com/ibis-ssl/specs/blob/main/common/control_packet.md#atlasの極座標手動操作)に対応したMainとRadxaを使用してください。方位はMainでVisionとジャイロから推定されます。駆動開始時の方位を送信側で引く必要はありません。

停止要求、位置指令、非有限値、駆動状態の変化、指令の途絶（0.15 秒）、有効化の遅れ（0.5 秒）のいずれでも、停止付きの準備からやり直します。速度・加速度・角速度の上限は、仕様の受理範囲（0.01〜5 m/s、0.1〜20 m/s²、0.1〜10 rad/s）に収めます。**範囲外（0 を含む）の値は指令ごと拒否され、操作中に進みません。**

### Atlas の位置・オドメトリ速度は NaN

現行の Atlas は、帰還の位置とオドメトリ速度が常に NaN です（[フィードバックパケット](https://github.com/ibis-ssl/specs/blob/main/common/feedback_packet.md)）。`robot_receiver_node` は、姿勢（yaw）が有限なら位置が NaN でも `/robot_feedback` に配信します。位置は NaN のまま出るので、使う側で有限判定をします。この配信がないと、機体種別と駆動状態が届かず、この経路は準備に入りません。

### 通信品質

Main は、有効な指令の更新が 100 ms 途絶えると停止を要求します。無線の遅延が数百 ms ばらつくと、準備完了が保持されず、操作中に入りません（Wi‑Fi の省電力などが原因になります）。試験前に機体への ping の平均と最大を確認してください。50 Hz で送ったとき、平均数 ms の環境では準備から操作中まで進みました。0番機では、Mode 3 と Mode 5 A1 のどちらも、全輪を浮かせて 0.1 m/s・3 秒の前進が動きました（ステア反転を伴う動きは未確認）。無線では、マルチキャストの負荷と AP の DTIM が遅延の原因になります。対策は Orion_CM4 の `docs` の無線の項を参照してください。

### 記録

`/sent_robot_commands` の `planning_factors` に、`SenderPadPolarPhase`（0: 通常経路、1: 準備、2: 有効化待ち、3: 走行）と `SenderPadPolarYaw0` が残ります。`/robot_feedback` に `drive_state`（駆動状態の生値）と `drive_status_valid` があります。0 は有効な「待機」でもあるので、必ず `drive_status_valid` と併せて読みます。`RobotFeedback` の型が変わったため、この追加より前に記録した bag の `/robot_feedback` は、新しいビルドでは読み出せません。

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
