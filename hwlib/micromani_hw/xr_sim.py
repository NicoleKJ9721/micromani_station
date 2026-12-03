"""假的 xrobotoolkit_sdk：接口与真 SDK 同名，供测试和“不戴头显”演示整条链路。

用法：pico_bridge 节点参数 sdk_module:=micromani_hw.xr_sim
行为：时间戳随墙钟前进（约每次调用都是新帧）；左手柄被跟踪、握持键按下，X 方向以 1 mm 幅值、0.2 Hz 缓慢摆动；
右手柄被跟踪、静止。环境变量 XR_SIM_FREEZE_AFTER_S=N 可让时间戳在 N 秒后冻结，模拟头显断开。
"""
from __future__ import annotations

import math
import os
import time

_t0: float | None = None


def init() -> None:
    global _t0
    _t0 = time.monotonic()


def close() -> None:
    pass


def _elapsed() -> float:
    return 0.0 if _t0 is None else time.monotonic() - _t0


def get_time_stamp_ns() -> int:
    t = _elapsed()
    freeze = os.environ.get("XR_SIM_FREEZE_AFTER_S")
    if freeze:
        t = min(t, float(freeze))
    return int(1_000_000_000 + t * 1e9)


def get_left_controller_pose() -> list[float]:
    x = 0.001 * math.sin(2 * math.pi * 0.2 * _elapsed())
    return [0.2 + x, 1.0, -0.3, 0.0, 0.0, 0.0, 1.0]


def get_right_controller_pose() -> list[float]:
    return [-0.2, 1.0, -0.3, 0.0, 0.0, 0.0, 1.0]


def get_headset_pose() -> list[float]:
    return [0.0, 1.6, 0.0, 0.0, 0.0, 0.0, 1.0]


def get_left_trigger() -> float:
    return 0.0


def get_right_trigger() -> float:
    return 0.0


def get_left_grip() -> float:
    return 1.0


def get_right_grip() -> float:
    return 0.0


def get_left_axis() -> list[float]:
    return [0.0, 0.0]


def get_right_axis() -> list[float]:
    return [0.0, 0.0]


def get_left_axis_click() -> bool:
    return False


def get_right_axis_click() -> bool:
    return False


def get_left_menu_button() -> bool:
    return False


def get_right_menu_button() -> bool:
    return False


def get_X_button() -> bool:
    return False


def get_Y_button() -> bool:
    return False


def get_A_button() -> bool:
    return False


def get_B_button() -> bool:
    return False
