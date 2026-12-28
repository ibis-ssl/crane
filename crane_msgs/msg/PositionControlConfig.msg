# CM4 側の位置制御 PID へ crane が送った設定そのもの。
#
# v2 は specs/common/config_packet.md、v3 は specs/common/motion_control_packets.md を参照。
# 設定パケットを送るたびに publish するので、bag にはゲイン変更の時刻が残る。
# 記録する理由と読み方は docs/network.md を参照。

std_msgs/Header header

# 全機に適用する値であることを示す target_robot_id
uint8 TARGET_ALL_ROBOTS=255

# パケット byte 4: フォーマット版（2 = PID 対応版 28B、3 = 経路・横加速度の項目を足した 40B）
uint8 packet_version
# パケット byte 5: 適用先ロボット。255 なら全機に適用（UDP の宛先は機体ごとに指定する）
uint8 target_robot_id

# パケット byte 8..27: この順序で float32 が 5 つ並ぶ
float32 kp
float32 deceleration
float32 tolerance
float32 ki
float32 kd

# パケット byte 28..39（version 3 のときだけ送る。version 2 では 0）。
# 正本は ibis-ssl/specs の common/motion_control_packets.md「位置制御設定：version 3」
float32 lateral_acceleration
float32 path_deceleration
float32 lookahead_distance

# 直近に指令を送った機体すべての宛先について、UDP ソケットへ値を渡せたか。
# 送る機体が無かったときは false。CM4 は ACK を返さないので true でも受信・受理の
# 証拠にはならない（範囲外の値はデータグラムごと CM4 に破棄される）。
# 送信に失敗した場合も値は残す（黙って消えると原因追跡ができない）
bool sent
