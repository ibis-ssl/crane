# ボール軌道上の 1 点と、その点での slack（先着の余裕）
#
# valid が false のときは該当する点がない。slack_time と x, y は読まないこと。
# 「間に合う点がない」は slack 0 ではなく valid = false で表す。
bool valid
float32 slack_time
float32 x
float32 y
