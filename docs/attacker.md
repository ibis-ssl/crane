# Attacker スキル

`SkillBaseWithState` を基底に、ボールの受け取り、シュート、パスを 1 台のロボットで切り替えます。状態名・遷移条件の正本は [`attacker.hpp`](https://github.com/ibis-ssl/crane/blob/develop/crane_robot_skills/include/crane_robot_skills/attacker.hpp) と実装です。

## 状態と責務

- `ENTRY_POINT`: 内部スキルをリセットし、次の行動を選ぶ。
- `RECEIVE`: 移動中のボールを `Receive` に委譲して受け取る。ボールが停止・通過・接触したとき、敵のほうがボールに近いときは `ENTRY_POINT` へ戻る。
- `KICK`: 渡された行動（`AttackAction`）に応じて `GoalKick` または `KickOld` を実行する。何をするかは攻撃セッションが決める（[パス連携](./pass.md)）。ボールが動いていてもロボットが近い間は状態を維持し、再遷移の発振を避ける。

シュート（`GOAL_KICK` と `LOW_CHANCE_GOAL_KICK`）は、機体の向きと球の速度から球の飛ぶ向きを見込み、狙いから 4° を超えて外れるなら、蹴らずに向きを合わせ続けます。敵が球のすぐそばにいるときと、球に触れたまま 0.3 秒待ったときは、外れる見込みでも蹴ります。

## 安全制約

`SkillBaseWithState` がボール保持中の移動距離を積算し、`OVER_DRIBBLE_DISTANCE_THRESHOLD`（現在 0.5 m）を超えると `command->stopHere()` を発行します。ルール制約の責務分担は [ルール制約](./rule.md) を参照してください。

実装:

- [attacker.hpp](https://github.com/ibis-ssl/crane/blob/develop/crane_robot_skills/include/crane_robot_skills/attacker.hpp)
- [attacker.cpp](https://github.com/ibis-ssl/crane/blob/develop/crane_robot_skills/src/attacker.cpp)
- [パス連携](./pass.md) / [Skill の設計契約](./skill.md)
