# 機体の観測と指令の遅れの設定
# world_model_publisher がパラメータから読み、/world_model で各ノードへ配る。
# 推定値ではなく設定値。WorldModel の位置はこの遅れのぶん進めていない（補う担当は下流）。

# 値が設定されているか。遅れ 0 は有効な値なので、未設定（ゼロ初期化）と区別する
bool valid

float64 observation_sec  # 機体が動いてから、その位置が /world_model に載るまで [s]
float64 actuation_sec    # 指令を送ってから、車輪が動き出すまで [s]
