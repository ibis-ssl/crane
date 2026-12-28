# トラッカーの送信元 1 つについて、配信周期の間に届いた最新のフレーム

string source_name
string uuid

# world_model に採用している送信元か
bool selected

# 前回の配信から届いたフレームの数（最新のフレームを含む）
uint32 received_frames

# 以下は最新のフレーム
uint32 frame_number

# フレームが表す時刻（unix 秒）。意味は送信元で違う（ER-Force は配信時の現在、Duck は撮影時）
float64 frame_timestamp

# UDP を受信した時刻。フレームの時刻と比べるため、ROS 時計ではなくシステム時計で記録する
builtin_interfaces/Time received_stamp

# received_stamp - frame_timestamp。送信元と時計がずれていれば負にもなる
float32 frame_age_ms

TrackedRobotState[] robots
