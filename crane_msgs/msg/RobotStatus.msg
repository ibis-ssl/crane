# CM4 共通状態パケット（specs common/cm4_status_packet.md, version 1）を復号した値。
# 配置の正本は specs。位置・速度・yaw はフィールド座標。
builtin_interfaces/Time received_stamp
uint8 robot_id
uint8 version
uint8 MACHINE_TYPE_ORION=1
uint8 MACHINE_TYPE_4WS=2
uint8 machine_type

# bit 0 のみ定義（CM4 接続ローカルカメラの搭載有無）。稼働状態は表さない。
uint8 hardware_flags
bool has_local_camera

float32 position_x  # [m]
float32 position_y  # [m]
float32 velocity_x  # [m/s]
float32 velocity_y  # [m/s]
float32 yaw         # [rad] [-pi, pi)

# 機体のボールセンサ。ローカルカメラの検出ではない。
bool ball_detect

uint16 error_id
uint16 error_info
float32 error_value

float32 battery_voltage    # [V]
float32 capacitor_voltage  # [V]

# 温度 [°C]。0 は未取得・非搭載を含むので、正常動作の証明として扱わない。
uint8[4] drive_motor_temp
uint8[4] steering_motor_temp
uint8 fet_temp
uint8[2] coil_temp

float32[4] drive_motor_current  # [A]（パケットは 0.1 A/LSB）

# 受信から配信までの経過時間 [ms]
float32 status_age_ms
