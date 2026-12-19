# 2026-12-19 Atlas 実機 Test プラン走行の調査記録

Atlas（4WS）ロボット0（`192.168.20.100`）を crane の Test プラン（`TestSession`）で実機走行させ、最大速度 3.0 m/s・加速度 10 m/s² を目標に問題を調査・修正した記録。**事実**と**推測**を分けて書く。推測には「（推測）」を付ける。

- 変更の置き場: PAD_POLAR 経路は PR #1616 / ブランチ `atlas_latest`（develop 未マージ）。本記録の修正は**すべて未コミット**。
- 実機に指令を送る試験は必ず rosbag 記録（`record:=true`）を有効にして行う（運用ルール）。

## 概要（結論）

- 速度が出なかった原因は設定（RVO2 の `planning_deceleration` 既定 1.2、パケット加速度上限の既定 6.0）。明示指定で解消したが、実加速度は指令 10 に対し約 5 m/s²、最高 2.4〜3.1 m/s に留まる。
- 最大の問題だった走行中の `drive_state` 2→0 落下は、駆動状態通知（AB EC）が約 10 ms だけ「無効」になり、crane の Controller が即座に準備へ戻して停止指令を送ることが主因だった。0.1 秒の猶予で、猶予後の 2 走行は走行中の落下 0 回。
- 到着付近の方向反転（ガタつき）は RVO2 が odom 位置を使うことが原因。計画本体は**未修正**。
- トラッカー速度の遅れは Kalman（等速モデル）が原因。無線指令入力の実装は**未了**。生ビジョンでの再検証では、上限 5 m/s² で指令速度を入力にすると遅れが約 85→17 ms になるが、効果の大きさは真のビジョン遅延と、ロボットが実行しない指令成分に依存する（9 節）。

## 時系列の発見表

| # | 現象 | 原因（確度） | 対処 | 状態 |
|---|---|---|---|---|
| 1 | 速度が出ない | RVO2 の制動が `v=sqrt(2·a·d)`、`planning_deceleration` 既定 1.2 で制限（事実）／パケット加速度上限が launch 既定 6.0（事実） | launch 引数で明示 | 解消。実加速度は約 5 m/s² |
| 2 | 起動待ち 60 秒 | `/test_planner/reload` を購読数条件に含めたデッドロック（事実） | 条件から除去、約 0.1 秒に | 未コミット |
| 3 | 端で 14〜19 秒停滞 | 操舵角の巻き込み（wind-up）（事実） | 待機中は厳密な速度 0、待機 3 秒 | 未コミット |
| 4 | 状態 0 のまま動かない（2 回） | 操舵範囲（AB EE）のマスクが 0（校正喪失） | 校正し直しで復帰 | 原因の根本は未調査 |
| 5 | `drive_state` 2→0 落下（1 走行 2〜6 回） | 通知の一瞬の無効 → Controller が準備へ戻す（事実、下記） | 無効の猶予 0.1 秒 | 未コミット、効果確認済み |
| 6 | 到着付近の指令方向反転（1 走行 11〜23 回） | RVO2 が odom 位置を使う（事実、式を再現） | なし | 未決 |
| 7 | 到着判定で急停止 | 目標 0.05 m 以内で待機入り、1 周期で速度 0 | 速度条件を追加したが反転は減らず | 改善案は未実装 |
| 8 | トラッカー速度が位置より遅れる | 等速 Kalman・位置のみ観測 | なし | 調査のみ |

## 1. 前提構成と起動条件

- 経路は PAD_POLAR（手動操作の流用）・Mode 5 A1。実装は PR #1616 / ブランチ `atlas_latest` の `crane_sender/include/crane_sender/atlas_pad_polar.hpp`、手順は [ネットワークと実機通信](../network.md) を参照。sender の位相は Prepare / Enabling / Active。
- launch 引数: `sim:=false record:=true max_vel:=3.5 planning_deceleration:=8.0 planning_acceleration:=10.0 robot_acceleration.acceleration:=10.0 robot_acceleration.deceleration_high:=8.0 robot_acceleration.deceleration_low:=8.0 tracker_port:=10010 atlas_pad_polar_robot_ids:="[0]"`
- Test プランの経由点は (0.3, ±0.65)、各点で 3 秒待機。`tracker_port` と `atlas_pad_polar_robot_ids` の引数化は未コミット（[crane.launch.xml](https://github.com/ibis-ssl/crane/blob/develop/crane_bringup/launch/crane.launch.xml) への変更）。

## 2. 速度が出なかった原因

- RVO2 の制動則が `v=sqrt(2·a·d)` で、`planning_deceleration` の既定 1.2 が目標速度を制限していた。
- パケットの加速度上限が launch の既定 6.0 に固定されていた。
- 両方を 10 / 8 前後に明示。実測は指令 10 に対し実加速度約 5 m/s²（0→1.5 m/s に約 0.28 秒）、最高 2.4〜3.1 m/s。

## 3. 起動待ち 60 秒

[TestSession](https://github.com/ibis-ssl/crane/blob/develop/crane_sessions/src/test_session.cpp) が TEST 注入後にしか購読しない `/test_planner/reload` を購読数条件に含めており、条件が永久に満たされないデッドロックだった。条件から除去して約 0.1 秒になった。

## 4. 端での停滞 = 操舵の巻き込み

- 操舵角が ±π 反転で一方向に累積し、可動端（約 ±7.98 rad）に到達していた（事実）。
- Main / Radxa の巻き戻しは「速度指令ゼロ・車輪 ≤ 0.05 m/s・方位誤差 ≲ 1° が 250 ms 続く」ことが条件。
- 対処: TestSession の待機中は厳密な速度 0（`stopHere`）を送り、待機を 3 秒にした。

## 5. 操舵範囲マスクの喪失

操舵範囲（AB EE）のマスクが 0 になる（校正喪失）と、状態 0 のまま動かない事象が 2 回あった。校正し直しで復帰した。喪失の原因は未調査。

## 6. drive_state 2→0 落下（最大の問題）

1 走行に 2〜6 回落ち、落下後 0.65〜3 秒惰走して壁外へ出た。

調査の経緯:

1. **Radxa ブリッジ（ai_cmd_v2）**: ログ有効化（systemd `StandardOutput=journal`）、失敗理由ログの追加、鮮度判定 40→100 ms（Orion_CM4 側、未コミット、Radxa 配備済み）。ブリッジの強制停止（FLAGS=8）は落下の一部のみ（12 回中 2 回に帰還の 40 ms 超の途絶）。
2. **Main（4WS_MainFW）**: 2→0 は `begin_stop()` で全軸ゼロ。理由 `manual_reason` は UDP に出ない（RTT / OLED のみ）。候補はリース 100 ms、C610 帰還 50 ms 欠け、ANGLE（手動プラン破綻）等。
3. **主因の特定**: 駆動状態通知（AB EC）が周期・エコー照合の 1 周期ずれで約 10 ms だけ「無効」になり、Controller（`atlas_pad_polar.hpp`、PR #1616 / ブランチ `atlas_latest`）が即座に準備（STOP_EMERGENCY）へ戻した。その停止指令で Main が待機に落ちていた。

対処と結果:

- 操作中の無効を 0.1 秒猶予（有効な通知で操作中でないと分かれば猶予なし）。テスト 3 件追加（`test_atlas_pad_polar` 17 件）。いずれも未コミット。
- 猶予後の 2 走行（bag 190932・191535）で走行中の落下 0 回、STRATEGY-FAIL 0 件。

## 7. ガタつきと「到着前の停止」

- 事実: 到着付近（目標まで 0.25 m 以内）で指令方向 θ が 0.1 秒で 100〜200° 反転（1 走行 11〜23 回）。猶予の修正前の記録にもあり、従来からの挙動。
- 原因（式を再現、誤差 0）: RVO2 の希望速度が視覚位置でなく `/robot_feedback` の odom 位置を使う（[rvo2_planner.cpp](https://github.com/ibis-ssl/crane/blob/develop/crane_local_planner/src/rvo2_planner.cpp) の `getCurrentEstimatedPosition`）。odom は視覚より約 0.1 秒先行（速度 2〜3.5 m/s で平均 218 mm のずれ）。軸ごとの sqrt 制動則（`brk_vel`）が目標付近で勾配無限大のため、odom が目標を先に越えると符号反転し方向が跳ぶ。
- damping gain 0.1 は主因でない。衝突回避・境界補正は関与しない。
- 未確認: odom の実際の超過か、スケール誤差か。

## 8. TestSession の到着判定

- 現状: 目標 0.05 m 以内で待機入りし、`stopHere` で速度 0 を 1 周期で指令（急停止）。
- 「距離 < 0.05 かつ world model 速度 < 0.1 m/s」を追加（未コミット、`test_session.cpp`）したが反転は減らなかった（14→18 回）。
- 条件自体は効いていた（7 回すべて wm 速度 < 0.1）。反転が残る理由:
  - (a) ロボットの指令応答が約 0.2〜0.26 秒遅れ、切替直前まで 0.4〜0.94 m/s の指令が出ており、停止後に遅れ分が動きとして出る。
  - (b) world model の速度は位置差分より約 50 ms 遅れ、約 73% のフレームでしか更新されない。
  - (c) 待機入り以外にも速度 0 への切替がある（RVO2 の位置許容 1 cm 内で現在速度を見ずに r=0。26.79 秒、実速度 1.13 m/s）。
- 改善案（未実装）: 「距離 < 0.05 かつ速度 < 0.1 が 0.3 秒連続」で待機入り、速度は位置の後ろ向き差分（0.1 秒窓）、直近指令速度条件、ヒステリシス。

## 9. トラッカー速度が位置より遅れる理由

- 稼働していたトラッカーは ER-Force autoref（`--tracker-port 10010`）。`robotfilter.cpp` は等速運動の Kalman（状態 x, y, φ, vx, vy, ω）で位置のみ観測する。速度は観測されないため、σa = 4 m/s² を超える加速（約 5〜10 m/s²）で遅れる（事実）。
- 無線指令（RadioCommand）を制御入力 u に使う機能はあるが、外部から指令を受ける入口は autoref に無い（strategy を持たないため常に u=0）。使うには Duck トラッカー（`ibis-ssl/Duck`、C#。無線指令は対象外と明記）への入力追加などが必要。
- 選択肢: 案 A ER-Force fork（規模大）／案 B Duck（中）／案 C crane 内で再推定（小）。
- オフライン評価（**近似**: 記録 bag の wm 位置を観測の代用）: 指令速度を u にして `MAX_LINEAR_ACCELERATION` を 5 に下げると、遅れ 54→17 ms・誤差 RMS 約 10% 減。既定の 10 では悪化。指令遅れ 0.2 秒を足したモデル速度も悪化。確度は中〜低（推測を含む）。
- **生ビジョン（SSL ログ `2026-12-19_08-11-58.log.gz`、名前の時刻は UTC）での再検証**（3 走行、黄チーム id=0）。ER-Force フィルタの再現は、入力なしの速度が、ログ上のトラッカー出力と RMS 0.4〜2.5 mm/s で一致した。基準は生ビジョン位置の中心差分（±75 ms）。

  | 条件 | 速度の遅れ | 誤差 RMS [m/s/軸] |
  |---|---|---|
  | 現状（入力なし） | 85 ms | 0.160 |
  | 指令速度を入力、上限 10 m/s² | -45 ms（先行） | 0.200（悪化） |
  | 指令速度を入力、上限 5 m/s² | 17 ms | 0.123 |
  | モデル速度（指令遅れ 0.2 秒） | 159〜198 ms | 0.285〜0.369（悪化） |

  - 遅れの短縮（約 68 ms）は、全走行で一貫し、基準の窓・無線遅延・指令時刻のずれを変えても保たれた。上限 3〜6 が妥当で、5 は実加速度と整合する。
  - 誤差の改善（約 23%）は、ビジョンの真の遅延に依存する。ER-Force の仮定（約 37 ms）より 15 ms 以上小さいと約 10% に縮み、さらに小さいと入力なしが有利になる。ログには共通の時刻軸がなく、真の遅延は決められなかった。
  - ロボットが実行しない指令成分があると逆効果になる。x 方向の指令（RMS 約 0.4 m/s）はほとんど実行されていない（相関 0.05〜0.73。y は 0.97）。走行ごとの改善幅（4〜50%）の差の主因と見られる（推測）。7 節の方向反転で出る指令との関係は未確認。
  - 観測ノイズ R（4 mm）は静止時の実ノイズ（0.1〜0.3 mm）より大きい。R=2 mm にするだけで、遅れは 85→71 ms になる（入力なしの場合）。
  - ログのトラッカー位置は、速度より約 24 ms 古い可能性がある（原因は未調査）。
  - 限界: 3 走行・1 台・1 カメラ・短い疾走（約 2.5 m/s）。基準は推定値で、独立した速度の真値はない。

## 10. 未コミット変更と戻し方

### crane（ブランチ `atlas_latest`、すべて未コミット）

| ファイル | 変更 |
|---|---|
| `crane_bringup/launch/crane.launch.xml` | `atlas_pad_polar_robot_ids`、`tracker_port` を引数化 |
| `crane_sender/src/ibis_sender_node.cpp` | 負 ID の無視 |
| `crane_sender/include/crane_sender/atlas_pad_polar.hpp` | 無効通知の猶予 |
| `crane_sender/test/test_atlas_pad_polar.cpp` | テスト追加 |
| `crane_sessions/src/test_session.cpp` | 待機中の厳密な速度 0、到着の速度条件 |

### Orion_CM4（別リポジトリ、最新 main `d0c3509` 上、未コミット）

`cm4/bridge/atlas_strategy.h`、`forward_ai_cmd_v2.cpp`、`test_atlas_strategy.cpp`。

### Radxa に残っているもの

- 差し替えバイナリ（理由ログ + 鮮度 100 ms）と systemd drop-in（`StandardOutput=journal`）。
- 元のバイナリ・ソースは Radxa の `~/atlas-fw/reasonlog-backup/`。
- 戻し方: drop-in を削除し、`sudo systemctl daemon-reload && sudo systemctl restart orion-command`、元バイナリを復元。SSH はユーザー提供の認証で行う（本書には記載しない）。

## 11. 未決・次の候補

- 計画本体の修正: 希望速度の位置を視覚位置に統一／目標付近の制動則をノルム基準に。
- TestSession 到着判定の改善（0.3 秒滞留・位置差分速度）。
- トラッカー切替（Duck + 無線指令入力）の要否。生ビジョン再検証では遅れの短縮は確認できたが、改善幅は条件に依存する（9 節）。ガタつきの主因（7 節）は計画側のため、計画本体の修正が先。
- 変更のコミット方針。
- [network.md](../network.md) への反映（PAD_POLAR launch 引数・落下原因・巻き込み）。
- Orion_CM4 / G474 の `robot_packet.h` 同期。

## 12. 試験の再現手順の要点

1. 必ず `record:=true` で起動し、bag が書かれていることを確認する。
2. 実機への指令送信は**ユーザーの承認のうえ**で行う。周囲の安全と停止手段を確認する。
3. 状態 0 のまま動かないときは操舵範囲（AB EE）の校正を確認し、必要なら校正し直す。
4. 走行後は停止していることを確認してから終了する。
5. 起動引数は「1. 前提構成と起動条件」を使う。

## 推測を含む箇所

- 9 節のオフライン評価（近似、確度中〜低）。
- 7 節の odom 超過かスケール誤差かは未確認。
- 6 節の Main 側の落下候補（リース・C610 欠け・ANGLE）は候補であり、主因は通知の無効と特定済み。
- 5 節の校正喪失の原因は未調査。
