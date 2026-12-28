# crane_local_planner

## 役割

上位スキルからの目標位置・速度を受け取り、可視グラフによる経路探索を中核として動的障害物回避と動力学制約を満たす実現可能なロボット制御コマンドを生成するパッケージです。

## 固有の制約

- **実機使用制限**: Orion実機で位置目標モード（`POSITION_TARGET_MODE`）を使用する場合は、ロボット側に位置制御ループを担う CM4（[機種ごとの指令経路](https://github.com/ibis-ssl/specs/blob/main/pc/crane_integration.md#機種ごとの指令経路)）が必要です。詳細は [CM4・cm4-simでの位置制御](../docs/network.md#ロボット側の位置制御) を参照してください。
- ルール上の制約として、ペナルティエリア回避、ボール回避（セットプレー時）、ボールプレイスメントエリア回避を厳格に順守すること。

## トピックガイド

- [局所経路計画](../docs/local_planner.md)

## リンク

- ソースディレクトリ: [crane_local_planner](https://github.com/ibis-ssl/crane/tree/develop/crane_local_planner)
- テスト: [test](https://github.com/ibis-ssl/crane/tree/develop/crane_local_planner/test)
