# PICO 4 状态。/pico/state（72–90 Hz）

std_msgs/Header header
XrController left
XrController right
geometry_msgs/Pose headset
bool connected
int8 battery_percent           # 头显电量 0–100；-1 = 未知
