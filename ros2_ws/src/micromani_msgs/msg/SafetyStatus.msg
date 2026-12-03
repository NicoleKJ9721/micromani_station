# 安全状态机。/safety/status（10–30 Hz）
# 任意状态触发急停 → ESTOP_LATCHED，只有显式确认（/safety/ack）才回到 READY。

uint8 OFFLINE = 0
uint8 READY = 1
uint8 ARMED = 2
uint8 TELEOP = 3
uint8 RECORDING = 4
uint8 ESTOP_LATCHED = 5

std_msgs/Header header
uint8 state
string[] active_faults
string last_estop_source
builtin_interfaces/Time last_estop_time
