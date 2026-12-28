builtin_interfaces/Time received_stamp
uint8 robot_id
uint8 MACHINE_TYPE_UNKNOWN=0
uint8 MACHINE_TYPE_ORION=1
uint8 MACHINE_TYPE_4WS=2
uint8 machine_type
float32 packet_frequency_hz
float32 receive_interval_mean_ms
float32 receive_interval_min_ms
float32 receive_interval_max_ms
float32 receive_interval_stddev_ms
float32 feedback_age_ms

uint32 valid_packet_count
uint32 invalid_packet_count
uint32 sync_error_count
uint32 crc_error_count
uint32 size_mismatch_count
uint32 counter_jump_count

uint8 counter

uint8 kick_state

uint8 TEMP_MOTOR_1=0
uint8 TEMP_MOTOR_2=1
uint8 TEMP_MOTOR_3=2
uint8 TEMP_MOTOR_4=3
uint8 TEMP_FET=4
uint8 TEMP_COIL_1=5
uint8 TEMP_COIL_2=6

uint8[] temperatures

uint16 ERR_INFO_POWER_NONE           = 0x0000
uint16 ERR_INFO_POWER_UNDER_VOLTAGE  = 0x0001
uint16 ERR_INFO_POWER_OVER_VOLTAGE   = 0x0002
uint16 ERR_INFO_POWER_OVER_CURRENT   = 0x0004
uint16 ERR_INFO_POWER_SHORT_CIRCUIT  = 0x0008
uint16 ERR_INFO_POWER_CHARGE_TIME    = 0x0010
uint16 ERR_INFO_POWER_CHARGE_POWER   = 0x0020
uint16 ERR_INFO_POWER_DISCHARGE      = 0x0040
uint16 ERR_INFO_POWER_PARAMETER      = 0x0080
uint16 ERR_INFO_POWER_COMMAND        = 0x0100
uint16 ERR_INFO_POWER_NO_CAP         = 0x0200
uint16 ERR_INFO_POWER_DISCHARGE_FAIL = 0x0400
uint16 ERR_INFO_POWER_GD_POWER_FAIL  = 0x0800
uint16 ERR_INFO_POWER_COIL_OVER_HEAT = 0x1000
uint16 ERR_INFO_POWER_FET_OVER_HEAT  = 0x2000

uint16 ERR_INFO_BLDC_NONE            = 0x0000
uint16 ERR_INFO_BLDC_UNDER_VOLTAGE   = 0x0001
uint16 ERR_INFO_BLDC_OVER_CURRENT    = 0x0002
uint16 ERR_INFO_BLDC_MOTOR_OVER_HEAT = 0x0004
uint16 ERR_INFO_BLDC_OVER_LOAD       = 0x0008
uint16 ERR_INFO_BLDC_ENC_ERROR       = 0x0010
uint16 ERR_INFO_BLDC_OVER_VOLTAGE    = 0x0020
uint16 ERR_INFO_BLDC_FET_OVER_HEAT   = 0x0040

uint16 ERR_ID_POWER = 100
uint16 ERR_ID_BLDC_RF = 0
uint16 ERR_ID_BLDC_RB = 1
uint16 ERR_ID_BLDC_LB = 2
uint16 ERR_ID_BLDC_LF = 3

uint16 error_id
uint16 error_info
float32 error_value

uint8 CURRENT_1=0
uint8 CURRENT_2=1
uint8 CURRENT_3=2
uint8 CURRENT_4=3

float32[] motor_current
uint8[] ball_detection

bool ball_sensor

float32 yaw_angle
float32 diff_angle
float32[] odom
float32[] odom_speed
float32[] mouse_odom
float32[] mouse_vel

float32[] voltage

# 共通 feedback 配置（specs common/feedback_packet.md）にローカルカメラ値は含まれないため、
# camera_* と check_ver は常に 0。
uint8 camera_pos_x_div2
uint8 camera_pos_y
uint8 camera_radius_div4
uint8 camera_fps
uint8 check_ver  # legacy alias of camera_pos_x_div2

uint8 VALUES_MOUSE_ODOM_1=0
uint8 VALUES_MOUSE_ODOM_2=1
uint8 VALUES_GLOBAL_VEL_1=2
uint8 VALUES_GLOBAL_VEL_2=3
uint8 VALUES_OUT_VEL_1=4
uint8 VALUES_OUT_VEL_2=5
uint8 VALUES_MOTOR_FEEDBACK_1=6
uint8 VALUES_MOTOR_FEEDBACK_2=7
uint8 VALUES_MOTOR_FEEDBACK_3=8
uint8 VALUES_MOTOR_FEEDBACK_4=9
uint8 VALUES_LOCAL_ODOM_SPEED_MVF_1=10
uint8 VALUES_LOCAL_ODOM_SPEED_MVF_2=11
uint8 VALUES_LOCAL_ODOM_SPEED_MVF_3=12
uint8 VALUES_MOUSE_QUALITY=13

float32[] values

# 4WS（Atlas）のステア現在角度 [rad]（輪番号 0..3）。未校正・未取得の軸（0xFFFF）は NaN。
# Orion では各輪 0.0 rad（0x7FFF）。
float32[] steering_angles
# 4WS（Atlas）のステアモーター温度 [°C]（輪番号 0..3）。Orion では 0。
uint8[] steering_motor_temperatures

# Atlas 駆動状態通知（specs common/drive_status.md）。
# 共通帰還と周期番号・指令エコーが照合済みかつ 100ms 未満のときのみ drive_status_valid = true。
# 未受信・期限切れ・Orion 等の未対応機種では false / false。
bool drive_status_valid
bool ai_drive_allowed

# 駆動状態の生値 （ drive_status_valid = true のときだけ意味を持つ。 false のときは 0 ）。
# 値は specs common/drive_status.md の byte 6 。 0 は有効な「待機」でもあるので valid と併せて読む。
# Atlas の PAD_POLAR 経路 （手動操作） では、 1 = 準備完了、 2 = 操作中 を見て停止付き/非停止を切り替える。
uint8 DRIVE_STATE_STANDBY=0
uint8 DRIVE_STATE_MANUAL_READY=1
uint8 DRIVE_STATE_MANUAL_ACTIVE=2
uint8 DRIVE_STATE_CALIBRATING=3
uint8 DRIVE_STATE_MOTOR_FAULT=4
uint8 DRIVE_STATE_BOOTING=5
uint8 DRIVE_STATE_BOOT_FAILED=6
uint8 DRIVE_STATE_OTHER_SOURCE=7
uint8 DRIVE_STATE_AI_ALLOWED=128
uint8 drive_state
