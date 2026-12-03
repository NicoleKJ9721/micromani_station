# 遥操作映射状态。/teleop/status（10–30 Hz）
# 数组下标 0 = 操作者左手（硬件右臂），1 = 操作者右手（硬件左臂）。

uint8 GEAR_COARSE = 0
uint8 GEAR_MEDIUM = 1
uint8 GEAR_FINE = 2

std_msgs/Header header
uint8 gear
bool[2] clutch_engaged
bool[2] rotation_enabled
float32 rate_hz
