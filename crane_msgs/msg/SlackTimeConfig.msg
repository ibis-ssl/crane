# slack（ボールより先に着ける余裕）の計算に使う設定
# crane_physics の SlackTimeConfig に対応する。
# world_model_publisher がパラメータから読み、/world_model で各ノードへ配る。
# robot_max_acceleration が 0 以下のメッセージは未設定として扱い、受信側は手元の値を保つ。

float64 robot_max_acceleration  # 到達時間の見積もりに使うロボットの加速度 [m/s^2]
float64 robot_max_velocity      # 到達時間の見積もりに使うロボットの最高速度 [m/s]
float64 time_horizon            # ボール軌道を先読みする時間 [s]
float64 time_step               # ボール軌道を評価する時間刻み [s]
float64 slack_time_offset       # slack に足す余裕 [s]
float64 distance_horizon        # 評価するボール軌道の距離の上限 [m]
float64 velocity_epsilon        # ボールを静止とみなす速さ [m/s]
float64 circling_radius         # ボール後方から追うときの回り込みの基準半径 [m]
