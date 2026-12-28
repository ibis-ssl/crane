# トラッカーと走行制御の接続

トラッカー（ER-Force・Duck）の推定を走行制御に使うときの、位置・時刻の持ち方と、送信元を切り替える条件をまとめる。Duck は指令や観測の欠測を考慮した予測を出せるようになる可能性があるが、crane は Duck が無くても同じ構成で動く。

## 位置と時刻を分けて持つ

```text
生Vision ─┬→ ER-Force ─┐
          └→ Duck ─────┴→ 送信元の選択 ─┬→ pose（推定。計画・制御に使う）
                                        └→ vision（最後の正常な観測。機体へ送る）
```

[RobotInfo](https://github.com/ibis-ssl/crane/blob/develop/crane_msgs/msg/RobotInfo.msg) は次の約束で使う。

- `pose` は計画と制御に使う推定で、`pose_source` が出どころを示す。予測した位置を入れてよいのはここだけ。
- `vision` は最後の正常な観測で、位置と `stamp` は同じ観測の組にする。機体には、この組を送る。
- `pose_source` がトラッカー以外なら、sender は `pose` ではなく `vision` を機体へ送る。機体は受け取った位置に経過時間分の移動量を足すので、外挿した位置を送ると補償が二重になる（[制御パケット](https://github.com/ibis-ssl/specs/blob/main/common/control_packet.md#各フィールドの使われ方)）。
- 観測が古いときの停止を免除するのは odom 代用だけ。代用の期限は world model が管理する。出どころを足すときは、免除に含めない。

フレームの時刻は送信元で意味が違う。ER-Force は配信時の現在、Duck は撮影時を入れる。crane は制御にフレームの時刻を使わず、受信した時刻を使う。Vision の PC と crane の PC の時計は走行中にもずれるので、撮影時刻と受信時刻の差を、そのまま観測の遅れとして使わない。`/tracker_sources` には、送信元・フレームの時刻・受信時刻・機体ごとの状態を記録する。

## 観測の鮮度

トラッカーは検出が途切れても、しばらく外挿した位置を出し続ける。crane は生 Vision の検出から、機体ごとに最後に観測した時刻（`last_observation_stamp`）を求める。トラッカーの種類・配信の周期・予測の方式に依存しない。

launch 引数 `robot_observation_max_age_sec`（既定は 0 で無効）を超えて観測が無い味方機は、最後に観測した位置と時刻に戻す。観測の古さを `elapsed_time_ms_since_last_vision` にだけ入れることはしない。外挿した位置と古い時刻を組み合わせると、機体側の補償が二重になる。

`tracker_stale_frames`・`tracker_stale_gap_sec` は、トラッカーの出力だけから外挿を見分けるもので、配信の周期が変わると判定も変わる。送信元を替えるときは、観測の鮮度による判定を使う。

## 推定の改善が効く経路

| 対象 | トラッカーの改善が届く経路 |
|---|---|
| Orion の位置制御 | CM4 は Main の帰還位置で制御を閉じる。効くのは、送る観測の質と、`latency_ms`・経過時間の正確さだけ。`pose` に入れた予測は届かない |
| Atlas の位置制御 | sender が `pose` で制御を閉じるので、予測が直接効く |
| 経路計画の開始点・障害物・終端速度 | `pose` と速度の予測が効く |
| パス・守備の判断 | 相手とボールの位置・速度の質が効く |

## 遅れを補う担当

同じ遅れを 2 か所で補わない。

crane が使う遅れの設定（観測・作動）は、`world_model_publisher` だけがパラメータから読み、[`WorldModel.latency_config`](https://github.com/ibis-ssl/crane/blob/develop/crane_msgs/msg/LatencyConfig.msg) で配る。値は [launch](https://github.com/ibis-ssl/crane/blob/develop/crane_bringup/launch/crane.launch.xml) の 1 か所にある。world model は遅れの値を配るだけで、`pose` を進めない。CM4 の遅延補償は CM4 の起動引数で決まり、この設定には含まれない。

| 場所 | 補う遅れ | 送信元を変えるとき |
|---|---|---|
| トラッカー | 撮影からフレームの時刻まで | 送信元ごとに違う |
| 経路計画の `enable_latency_compensation`（既定は無効） | 計画を始める位置。観測 + 作動の設定だけ進める | トラッカーが現在時刻まで予測するなら無効のままにする |
| Main の `latency_ms`（観測の設定）+ 経過時間 | 観測から現在まで | 送信元ごとに測り直す。観測の遅れだけを表し、予測した位置とは組にしない |
| CM4 の遅延補償 | 指令から実速度まで | 変えない |

`/latency_estimation`（`yaw_response_lag_estimator_node`）は、指令した向きに実際の向きが追いつくまでの遅れを推定する診断用の値で、旋回の応答を含む。上のどの遅れでもないので、設定や制御に使わない。

## 送信元を切り替える条件

既定の送信元を替える前に、次の順で確かめる。

1. **並走:** 制御に使う送信元は変えず、同じ走行で両方の送信元を記録して比べる。`/tracker_sources` には採用していない送信元も残る。SSL ログは `scripts/analyze_ssl_log.py tracker-compare` で比べる。
2. **1 台での採用:** 移動中の、受信した時刻での位置誤差の 95 百分位と、欠測から復帰したときの位置の飛びが、今の送信元以下であること。`latency_ms` を測り直し、[走行ベンチ](https://github.com/ibis-ssl/crane/blob/develop/scenario_test/measure_motion_bench.py)を ABAB で取る。行き過ぎの中央値 3 cm 以下、停止誤差の中央値 2 cm 以下で、安全停止が増えないこと。
3. **試合での既定:** 送信元が途絶えたときに、もう一方へ自動で切り替わること。名前で指定した送信元は、途絶えても同じ名前からしか選び直さない（[トラッカーの選択](network.md#トラッカーの選択と録画)）。切り替え時は、フレームの棄却と外挿の検知の状態を初期化する。
4. **予測の利用:** 予測した位置と最後の観測の時刻を、別々に受け取れること。
