# 六维力传感器状态。/<hw>/force/status（2 Hz）。力值本身在 /<hw>/force/wrench（WrenchStamped，去皮 + 方向 + 10 Hz 低通）。

std_msgs/Header header
string side                    # hw_left | hw_right
string port
bool connected                 # 串口打开且 0.5 s 内有有效帧
float32 sample_hz              # 实测帧率（标称 1000）
float32 sample_age_s           # 最近一帧距今（没有帧时为 -1）
uint64 valid_frames
uint64 crc_errors
uint64 non_finite_frames
uint64 resync_bytes
float64[6] tare_bias           # 当前零点（传感器坐标，N / N·m）
float64[6] tared               # 最新未滤波去皮值（已方向校准；力超限判断用）
bool tare_active
string tare_message            # 最近一次去皮结果
string error
