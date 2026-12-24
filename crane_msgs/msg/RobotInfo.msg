uint8 id

# 計画・制御に使う推定位置
geometry_msgs/Pose2D pose

# pose の出どころ。TRACKER 以外では、機体へ観測として送るのは pose ではなく vision
uint8 POSE_SOURCE_TRACKER=0        # トラッカーの最新フレーム
uint8 POSE_SOURCE_ODOM_FALLBACK=1  # ビジョン途絶中の feedback の odom による代用
uint8 POSE_SOURCE_HELD=2           # トラッカーの外挿を捨て、最後の正常な位置に据え置いた値
uint8 pose_source

geometry_msgs/Pose2D velocity
float32 velocity_norm

geometry_msgs/Pose2D acceleration
float32 acceleration_norm

# 最後の正常な観測。pose と stamp は同じ観測の組
Pose2DStamped vision

# 入力ソース別の検出状態
bool available_vision                # ビジョンで検出されているか
bool available_feedback              # フィードバックで検出されているか
bool available_tracker               # トラッカーで検出されているか

# Latest detection time
builtin_interfaces/Time last_tracker_detection_stamp
builtin_interfaces/Time last_feedback_detection_stamp
# 生 Vision で最後に検出された受信時刻。トラッカーの外挿では進まない。未検出は 0
builtin_interfaces/Time last_observation_stamp


BallContact ball_contact

builtin_interfaces/Time last_ball_sensor_stamp
bool ball_sensor

# ロボットのエラー情報（/robot_feedback 由来）
# id または info が非ゼロであればエラー有りとみなす
bool has_error
uint16 error_id
uint16 error_info
float32 error_value
builtin_interfaces/Time last_error_stamp
float32 error_duration_sec

# モーター温度情報（/robot_feedback 由来）
# motor_temperatures[0-3]: モーター1-4の温度（℃）
uint8[] motor_temperatures
