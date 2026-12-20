# crane_robot_receiver

## 役割

実機ロボットやシミュレータからのフィードバック（RobotFeedback）を受信し、Ping応答、バッテリー電圧、ハードウェアエラーの健全性監視および診断情報を配信するパッケージです。

## feedback の受信（購読 unicast）

- 生feedback（128B）は multicast ではなく **購読 unicast**。`robot_receiver_node` が CM4 の `192.168.20.(100+N):12360` へ購読パケット（6B、TTL 5 s）を 1 秒ごとに送り、同じソケット（`0.0.0.0:(port_base+N)`）で受ける。配置は [specs](https://github.com/ibis-ssl/specs/blob/main/common/feedback_subscription.md) が正本。ノード終了時は購読を解除する。
- sim（`sim:=true`）は同一ホストで cm4_sim の `127.0.0.1:50100+N` と衝突しないよう、受信ポート基準を `50900`、購読先を `127.0.0.1:(12360+N)` にする（launch が `port_base` / `subscribe_host` / `subscribe_port_stride` を渡す）。
- パラメータ: `port_base`、`feedback_bind_address`、`cm4_ip_base`、`subscribe_host`、`subscribe_port`、`subscribe_port_stride`、`subscribe_interval_ms`、`subscribe_ttl_s`。
- 診断（50300）・状態（50200）・駆動状態（50400）は従来どおり multicast。

## 固有の制約

- **循環参照回避**: 診断入力には `available_vision` 等のみを参照し、診断結果の `available_hardware` に依存させないこと。
- 各ロボットの診断名は `robot_{:02d}/communication`, `robot_{:02d}/battery`, `robot_{:02d}/robot_error` の2桁表記とすること。
- エラー表示は記録から10秒を超えると非表示になり、診断がOKへ戻った項目はエラーマップから削除される。

- **CM4診断パケット**: `224.5.20.(100+N):(50300+N)` の100バイト（version 1）を `robot_receiver_node` が復号して `/cm4_diagnostics`（[`Cm4Diagnostics`](https://github.com/ibis-ssl/crane/blob/develop/crane_msgs/msg/Cm4Diagnostics.msg)）へ出す。制御には使わず、bag に記録して停止理由や実効の設定を調べるために使う。配置は [specs](https://github.com/ibis-ssl/specs/blob/main/common/motion_control_packets.md#cm4-診断パケット)（実装待ち）が正本で、ここへ書き写さない。長さが100バイトでないものと version が1でないものは破棄する。
- **CM4 共通状態パケット**: `224.5.20.(100+N):(50200+N)` の55バイト（version 1）を `robot_receiver_node` が復号して `/robot_status`（[`RobotStatusArray`](https://github.com/ibis-ssl/crane/blob/develop/crane_msgs/msg/RobotStatusArray.msg)）へ出す。配置は [specs](https://github.com/ibis-ssl/specs/blob/main/common/cm4_status_packet.md) が正本で、ここへ書き写さない。長さが55バイトでないもの・version が1でないもの・`machine_type` が未定義のもの・数値が有限でないものは破棄し、機体ごとに10秒に1回まで警告する。到着から100 ms 以上経った状態は配信しない（古い値を繰り返さない）。`/robot_feedback`（生フィードバック）の経路とは独立で、制御入力にはまだ使わない（CM4 側は実装待ち）。診断は `/robot_status` が新しければ電圧とエラーはそれを優先し、無ければ生フィードバックを使う。`communication` の判定は生フィードバック基準のまま。

## トピックガイド

- [Crane Diagnostics System](../docs/diagnostics.md)

## リンク

- ソースディレクトリ: [crane_robot_receiver](https://github.com/ibis-ssl/crane/tree/develop/crane_robot_receiver)
- エラー定義: [robot_errors.hpp](https://github.com/ibis-ssl/crane/blob/develop/crane_robot_receiver/include/crane_robot_receiver/robot_errors.hpp)
