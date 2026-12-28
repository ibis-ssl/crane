# crane_game_analyzer

## 役割

ワールドモデルとロボット指令（`/robot_commands`）から戦術的判断に必要な情報をリアルタイムで抽出・評価し、ヒステリシス処理によって安定した戦術判断指標を上位層へ提供するパッケージです。

## 固有の制約

- 担当の頻繁な切替を防ぐため、推奨アタッカーは `AttackerSelector` で選ぶ。評価は触れるまでの時間 [s] で行い、距離や二値条件を掛けた点数に戻さないこと（点数が跳び、切替の条件を決められなくなる）。

## リンク

- ソースディレクトリ: [crane_game_analyzer](https://github.com/ibis-ssl/crane/tree/develop/crane_game_analyzer)
