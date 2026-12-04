# 相机状态。/camera/<key>/status（2 Hz）。图像本身不走 ROS 话题，在共享内存帧环 ring_path 里（micromani_hw.camera.ring）。

std_msgs/Header header
string key                     # microscope | global | wrist_left | wrist_right
string device                  # V4L2 设备路径；sim = 合成画面
bool online                    # 1 s 内有新帧
bool record                    # 是否写进数据集
uint32 width
uint32 height
float32 fps_target
float32 fps                    # 最近 2 s 实测帧率
float32 frame_age_s            # 最近一帧距今（没有帧时为 -1）
uint64 frames
uint32 reconnects
string error
string ring_path
