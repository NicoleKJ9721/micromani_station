# 夹爪状态。/hw_left/gripper/state、/hw_right/gripper/state（30 Hz）

uint8 GRIP_MOVING = 0
uint8 GRIP_ARRIVED = 1
uint8 GRIP_GRASPED = 2
uint8 GRIP_DROPPED = 3
uint8 GRIP_NOT_INITIALIZED = 255

uint8 THERMAL_NORMAL = 0
uint8 THERMAL_DERATED = 1          # 已降力
uint8 THERMAL_PROTECT = 2          # 过热保护：拒收指令，默认原地最小力保持（可配置为张开）；降温后自动恢复

std_msgs/Header header
string side
bool online
bool initialized
bool enabled
bool disable_latched           # 断使能锁存：为 true 时任何运动指令都被驱动拒绝
bool watchdog_holding          # 遥操作断流超时后保持当前开口；收到新指令自动解除

float32 opening_mm
uint16 position_permille       # 0–1000（夹爪寄存器原值，录制旁路 gripper_raw/ 的来源）
uint8 grip_state
uint8 force_percent            # 当前力设定 20–100
int16 current_raw
int16 temperature_c            # 90 ℃ 本体过热报警；驱动在更低阈值先降力
uint8 thermal_state
uint16 error_code                  # 夹爪本体错误码
string error_text
string fault_text                  # 驱动侧故障/告警（通信、过热处理）
float32 loop_rate_hz
