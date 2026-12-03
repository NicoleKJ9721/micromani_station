# 单臂状态。驱动层按硬件侧发布：/hw_left/arm/state、/hw_right/arm/state
# 轴序固定为 MC600 物理轴 X,Y,Z,A,B,C；单位为控制器单位（直线 mm、旋转 deg）。
# 物理轴 → 语义轴（X,Y,Z,Roll,Pitch,Yaw / μm、degree）的换算在上层按 config/sides.yaml 完成，
# 见 docs/坐标与轴序契约.md。

std_msgs/Header header
string side                    # "hw_left" | "hw_right"
bool online

float64[6] cmd_pos             # 指令位置（数据集 observation.state 的来源）
float64[6] cmd_pulses          # 指令脉冲 = cmd_pos ÷ 脉冲当量（observation.pulses 的来源）；当量未知时为 NaN
float64[6] enc_pos             # 编码器换算位置；编码器当量未知时为 NaN
int32[6] encoder_raw           # 编码器原始计数（录制旁路 encoder_raw/ 的来源）
float64[6] following_error     # enc_pos - cmd_pos

bool[6] axis_running
bool group_running
uint32 run_state_raw
uint32 inputs_raw              # INPUT_LO 原始值（限位/原点电平，位序待真机核实）

bool watchdog_holding          # 遥操作断流超时后已缓停、正在保持；收到新目标自动解除

uint16 fault_code              # 0 = 正常
string fault_text
float32 loop_rate_hz           # 驱动实际状态轮询频率
