# 单臂目标。/hw_left/arm/target、/hw_right/arm/target（≥30 Hz）
# 驱动只执行最新一帧：未发出的旧帧被覆盖（队列深度 1），急停服务优先于任何目标。

uint8 MODE_ABSOLUTE = 0
uint8 MODE_RELATIVE = 1

std_msgs/Header header
uint32 seq                     # 单调递增；驱动丢弃 seq 不大于已执行值的帧
uint8 mode
uint8 axis_mask                # bit0..bit5 = X..C；未置位的轴保持不动
float64[6] position            # 控制器单位，物理轴序
float64[6] max_velocity        # 0 = 使用驱动默认值
