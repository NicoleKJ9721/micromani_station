"""PICO 4 → /pico/state 桥接核心（不依赖 ROS）。

数据通路用现成方案 XRoboToolkit（PICO 官方开源）：
    PICO 头显上的 XRoboToolkit App ──Wi-Fi──▶ PC 上的 XRoboToolkit-PC-Service ──▶ xrobotoolkit_sdk（pip 包）
本模块只负责从 SDK 读一帧、判断是否新帧，并换成 micromani_msgs/XrState 需要的字段；
离合、档位、滤波等全部在 teleop_mapper 里，这里不做任何映射。

新鲜度：SDK 在头显断开后会一直返回最后一帧，所以只看 get_time_stamp_ns() 是否前进。
时间戳不动 → 不发布 → teleop_mapper 150 ms 后清离合保持，safety_supervisor 1 s 后锁存（两级设计不变）。
SDK 以模块形式注入，单测用假 SDK，不需要真的装 xrobotoolkit_sdk。
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from typing import Any, Callable

ZERO_POSE = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)


@dataclass
class ControllerFrame:
    pose: tuple[float, ...] = ZERO_POSE          # x, y, z (m), qx, qy, qz, qw —— XRoboToolkit / OpenXR 世界系
    tracked: bool = False
    trigger: float = 0.0
    grip: float = 0.0
    joystick: tuple[float, float] = (0.0, 0.0)
    primary: bool = False                        # 左 X / 右 A
    secondary: bool = False                      # 左 Y / 右 B
    menu: bool = False
    joystick_click: bool = False


@dataclass
class XrFrame:
    stamp_ns: int
    left: ControllerFrame
    right: ControllerFrame
    headset: tuple[float, ...] = ZERO_POSE
    received: float = 0.0                        # 本机单调时钟，桥接节点读到这一帧的时刻


def _pose(raw: Any) -> tuple[float, ...]:
    vals = tuple(float(v) for v in (raw or ()))
    return vals if len(vals) == 7 else ZERO_POSE


def _tracked(pose: tuple[float, ...]) -> bool:
    """SDK 在没收到过数据时返回全 0；四元数模长接近 1 才算有效位姿。"""
    if not all(math.isfinite(v) for v in pose[:7]):     # R-10：平移 NaN 不能靠四元数模长漏过去
        return False
    qn = sum(v * v for v in pose[3:7])
    return 0.5 < qn < 1.5


def _controller(sdk: Any, side: str) -> ControllerFrame:
    g = lambda name: getattr(sdk, f"get_{side}_{name}")()      # noqa: E731
    pose = _pose(g("controller_pose"))
    primary, secondary = (sdk.get_X_button(), sdk.get_Y_button()) if side == "left" else \
                         (sdk.get_A_button(), sdk.get_B_button())
    axis = tuple(float(v) for v in g("axis"))
    return ControllerFrame(pose=pose, tracked=_tracked(pose), trigger=float(g("trigger")), grip=float(g("grip")),
                           joystick=(axis[0], axis[1]) if len(axis) >= 2 else (0.0, 0.0),
                           primary=bool(primary), secondary=bool(secondary),
                           menu=bool(g("menu_button")), joystick_click=bool(g("axis_click")))


def read_frame(sdk: Any, received: float) -> XrFrame:
    return XrFrame(stamp_ns=int(sdk.get_time_stamp_ns()), left=_controller(sdk, "left"),
                   right=_controller(sdk, "right"), headset=_pose(sdk.get_headset_pose()), received=received)


@dataclass
class XrBridge:
    """轮询 SDK，只在时间戳前进时交出新帧；connected = 最近 stale_s 内有新帧。"""
    sdk: Any
    stale_s: float = 0.5
    clock: Callable[[], float] = time.monotonic
    last_stamp: int | None = None
    last_new: float | None = None
    stats: dict = field(default_factory=lambda: {"frames": 0, "repeats": 0, "errors": 0})

    def poll(self) -> XrFrame | None:
        now = self.clock()
        try:
            frame = read_frame(self.sdk, now)
        except Exception:  # noqa: BLE001  SDK 偶发异常只计数，不让节点退出
            self.stats["errors"] += 1
            return None
        if frame.stamp_ns <= 0 or frame.stamp_ns == self.last_stamp:
            self.stats["repeats"] += 1
            return None
        if self.last_stamp is not None and frame.stamp_ns < self.last_stamp:
            self.last_stamp = None                   # 服务重启时间戳回退：当作重新开始
        self.last_stamp, self.last_new = frame.stamp_ns, now
        self.stats["frames"] += 1
        return frame

    @property
    def connected(self) -> bool:
        return self.last_new is not None and self.clock() - self.last_new <= self.stale_s
