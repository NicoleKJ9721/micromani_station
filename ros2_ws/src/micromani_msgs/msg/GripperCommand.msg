# 夹爪目标。/hw_left/gripper/command、/hw_right/gripper/command
# 驱动对（开口, 力, 速度）去重：与上次相同则不下发。

std_msgs/Header header
float32 opening_mm             # 0–10（PGEA-2-10 行程）
uint8 force_percent            # 20–100
uint8 speed_percent            # 1–100
