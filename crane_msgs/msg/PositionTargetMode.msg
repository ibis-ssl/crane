float32 target_x
float32 target_y

# for local planner
float32 position_tolerance 0.0

float32 speed_limit_at_target 0.0

# 目標位置に到着した瞬間の速度ベクトル (グローバル座標, m/s)
float32 terminal_velocity_x 0.0
float32 terminal_velocity_y 0.0

# 経路追従パケット用（最大4頂点、byte 38..60）
bool path_valid false
uint8 path_generation 0
float32 path_end_speed 0.0
float32[] path_vertex_x
float32[] path_vertex_y
float32[] path_vertex_tolerance
