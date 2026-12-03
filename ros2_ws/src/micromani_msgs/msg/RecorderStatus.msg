# 录制节点状态。/recorder/status（10 Hz）
# 录制的开始 / 停止跟随安全监督（/safety/start_recording、/safety/stop_recording，状态 RECORDING）；
# 停止（或急停）后片段进入 PENDING，由操作者 /recorder/save_episode 或 /recorder/discard_episode 处理。

uint8 IDLE = 0
uint8 RECORDING = 1
uint8 PENDING = 2
uint8 ERROR = 3

std_msgs/Header header
uint8 state
string message
bool writer_ready              # 已打开数据集（LeRobot 写入进程在线）
string dataset_root
string dataset
string task

uint32 frames                  # 当前片段帧数（IDLE 时为 0）
float32 elapsed_s
float32 measured_fps           # frames ÷ elapsed（目标 30）
uint32 alignment_exceptions    # 回退到旧样本的次数（对齐异常）
uint32 force_alarm_frames      # 本条中任一通道力超提醒阈值的帧数

uint32 saved_episodes          # 数据集已有 episode 数
uint32 total_frames
