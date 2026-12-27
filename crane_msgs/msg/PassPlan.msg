# 攻撃セッションが確定したパス（誰が・誰に・どの受領点へ・どんなキックで）
# /pass_plan で配信する。可視化・記録・検証のためのもので、ほかのノードの判断には使わない。

uint8 STATE_INACTIVE=0        # 確定したパスなし
uint8 STATE_COMMITTED=1       # 確定。蹴るか中断するまで、出し手・受け手・受領点は変わらない
uint8 STATE_KICKED=2          # 出し手が蹴った。受け手が受けに行く
uint8 STATE_COMPLETED=3       # 受け手が受け取った（終わった周期に 1 回だけ配信）
uint8 STATE_ABORTED=4         # 中断・失敗（終わった周期に 1 回だけ配信。理由は end_reason）

uint32 plan_id                # 確定するたびに増える
uint8 state                   # STATE_* のいずれか
string end_reason             # ABORTED になった理由。それ以外では空

int32 kicker_id               # 出し手ロボットID（-1 はなし）
int32 receiver_id             # 受け手ロボットID（-1 はなし）
geometry_msgs/Point receive_point  # 受領点（受け手の現在位置とは限らない＝走り込み先）

float32 kick_speed            # キック初速 [m/s]。固定した受領点と、今のボール位置から求める

float32 ball_travel_time      # ボール到達所要時間 [s]
float32 receiver_travel_time  # 受け手の受領点到達所要時間 [s]

float32 score                 # パス総合スコア（ratePassCandidate）
# スコア内訳（PassRating と対応）
float32 distance_factor
float32 goal_angle_bonus
float32 own_goal_penalty
float32 their_goal_factor
float32 intercept_score
float32 shadow_score
