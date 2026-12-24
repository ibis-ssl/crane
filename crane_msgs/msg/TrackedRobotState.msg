# トラッカーが配信した機体 1 台の状態。座標はフィールド座標で、トラッカーの値をそのまま載せる

bool is_yellow
uint8 id

geometry_msgs/Pose2D pose

# velocity.theta は角速度 [rad/s]。トラッカーが省略した項目は NaN
geometry_msgs/Pose2D velocity

# 0〜1。トラッカーが省略したときは NaN
float32 visibility
