# crane_world_model_publisher

## 役割

SSL-VisionおよびSSL-Vision-TrackerからのUDPパケットを受信・正規化し、ロボットおよびボールの3D物理モデルに基づく状態推定を行い、統合世界モデル（`/world_model`）を配信する知覚層の中核パッケージです。

## 固有の制約

- ボールは外部トラッカー（`TrackedFrame`）を最優先ソースとし、未検出時にVision生データで補完する。ロボット検出の経路は実装を参照すること。

- 観測と指令の遅れの設定はこのノードだけが読み、`/world_model` の `latency_config` で配る。`pose` は進めない（[遅れを補う担当](../docs/duck_control_integration.md#遅れを補う担当)）。未設定なら sender は指令を送らない。
- `yaw_response_lag_estimator_node` は旋回応答の遅れを推定する診断用ノードで、結果を制御に使わない。

## トピックガイド

- [ボールトラッキングシステム設計書](../docs/ball_tracking_system.md)

## リンク

- ソースディレクトリ: [crane_world_model_publisher](https://github.com/ibis-ssl/crane/tree/develop/crane_world_model_publisher)
