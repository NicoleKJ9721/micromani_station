# 单个 PICO 4 手柄。

geometry_msgs/Pose pose        # 头显世界坐标系
bool tracked
float32 trigger                # 扳机 0–1 → 夹爪开口
float32 grip                   # 握持键 0–1 → 离合
float32[2] joystick            # [-1, 1]，微动
bool primary_button            # A / X：档位循环
bool secondary_button          # B / Y：按住时旋转生效
bool menu_button
bool joystick_click
