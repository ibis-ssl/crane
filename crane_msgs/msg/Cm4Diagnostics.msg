# CM4 診断パケット（224.5.20.(100+N):(50300+N)、100 バイト、version 1）を復号したもの。
#
# 配置と意味の正本は ibis-ssl/specs の common/motion_control_packets.md「CM4 診断パケット」。
# 制御には使わない。bag に残して停止理由や実効の設定を後から調べるために使う。

std_msgs/Header header
# 受信した機体番号（グループとポートから決める。パケットには含まれない）
uint8 robot_id

# reason の値（位置制御の状態。PositionControllerReason と同じ順）
uint8 REASON_OK=0
uint8 REASON_AT_TARGET=1
uint8 REASON_STOP_EMERGENCY=2
uint8 REASON_COMMAND_STALE=3
uint8 REASON_FEEDBACK_STALE=4
uint8 REASON_VISION_UNAVAILABLE=5
uint8 REASON_VISION_STALE=6
uint8 REASON_INVALID_COMMAND=7

# flags のビット
uint8 FLAG_STOP_EMERGENCY_OUT=1
uint8 FLAG_PATH_ACTIVE=2
uint8 FLAG_PATH_REJECTED=4
uint8 FLAG_FEEDFORWARD_REJECTED=8
uint8 FLAG_CORNER_LIMITED=16
uint8 FLAG_PASSTHROUGH=32
uint8 FLAG_BUILD_DIRTY=64

uint8 version
uint8 reason
uint8 flags
uint8 control_mode
# CM4 のプロセスが起動してからの時間 [ms]
uint32 uptime_ms
# CM4 のビルドのコミットハッシュの先頭 4 バイト（パケットの順のまま）
uint8[4] build_id
uint8 command_check_counter
uint8 tx_check_counter
uint8 feedback_check_counter
uint8 path_header
uint16 command_sequence
uint16 command_age_ms
uint16 command_interval_max_ms
uint16 feedback_age_ms
# 以下の累計は 16 ビットで巻き戻る。uptime_ms が減ったら基準を取り直す
uint16 command_count
uint16 command_lost_count
uint16 command_discard_count
uint16 feedback_discard_count
uint16 config_accept_count
uint16 config_reject_count
float32 output_velocity_r
float32 output_velocity_theta
float32 position_x
float32 position_y
float32 target_x
float32 target_y
float32 target_speed
float32 path_remaining
float32 position_gain
float32 integral_gain
float32 derivative_gain
float32 deceleration
float32 position_tolerance
float32 lateral_acceleration
float32 path_deceleration
float32 lookahead_distance
