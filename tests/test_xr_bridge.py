"""XrBridge 单测：假 XRoboToolkit SDK，不需要安装 xrobotoolkit_sdk、也不需要头显。"""
from __future__ import annotations

import pytest

from micromani_hw.runtime.xr_bridge import XrBridge, read_frame


class FakeSdk:
    def __init__(self):
        self.stamp = 0
        self.left_pose = [0.0] * 7
        self.right_pose = [0.1, 1.2, -0.3, 0.0, 0.0, 0.0, 1.0]
        self.values = {"left_trigger": 0.25, "right_trigger": 0.0, "left_grip": 0.9, "right_grip": 0.0,
                       "left_axis": [0.1, -0.5], "right_axis": [0.0, 0.0], "left_menu_button": False,
                       "right_menu_button": True, "left_axis_click": True, "right_axis_click": False}
        self.buttons = {"X": True, "Y": False, "A": False, "B": True}
        self.fail = False

    def __getattr__(self, name):
        if not name.startswith("get_"):
            raise AttributeError(name)
        key = name[4:]

        def f():
            if self.fail:
                raise RuntimeError("sdk hiccup")
            if key == "time_stamp_ns":
                return self.stamp
            if key == "left_controller_pose":
                return self.left_pose
            if key == "right_controller_pose":
                return self.right_pose
            if key == "headset_pose":
                return [0.0, 1.6, 0.0, 0.0, 0.0, 0.0, 1.0]
            if key.endswith("_button") and key[0] in "XYAB" and len(key) == 8:
                return self.buttons[key[0]]
            return self.values[key]
        return f


class Clock:
    def __init__(self):
        self.t = 10.0

    def __call__(self):
        return self.t


def test_read_frame_maps_sdk_fields():
    sdk = FakeSdk()
    sdk.stamp = 123
    f = read_frame(sdk, received=5.0)
    assert f.stamp_ns == 123 and f.received == 5.0
    assert not f.left.tracked                                   # 全 0 位姿 = 无效
    assert f.right.tracked and f.right.pose == (0.1, 1.2, -0.3, 0.0, 0.0, 0.0, 1.0)
    assert f.left.trigger == 0.25 and f.left.grip == 0.9 and f.left.joystick == (0.1, -0.5)
    assert f.left.primary and not f.left.secondary              # 左手 X / Y
    assert not f.right.primary and f.right.secondary            # 右手 A / B
    assert f.right.menu and f.left.joystick_click
    assert f.headset[1] == 1.6


def test_only_new_timestamps_are_frames_and_connected_tracks_freshness():
    sdk, clk = FakeSdk(), Clock()
    br = XrBridge(sdk, stale_s=0.5, clock=clk)
    assert br.poll() is None and not br.connected               # 时间戳 0：服务还没收到头显数据
    sdk.stamp = 1000
    assert br.poll() is not None and br.connected
    clk.t += 0.01
    assert br.poll() is None                                    # 时间戳没动（头显断开后 SDK 会一直返回最后一帧）
    clk.t += 0.6
    assert not br.connected
    sdk.stamp = 2000
    assert br.poll().stamp_ns == 2000 and br.connected
    assert br.stats["frames"] == 2 and br.stats["repeats"] == 2


def test_timestamp_going_backwards_restarts():
    sdk, clk = FakeSdk(), Clock()
    br = XrBridge(sdk, clock=clk)
    sdk.stamp = 5000
    assert br.poll() is not None
    sdk.stamp = 10                                              # PC 服务重启
    assert br.poll() is not None
    assert br.last_stamp == 10


def test_sdk_exception_is_counted_not_raised():
    sdk, clk = FakeSdk(), Clock()
    br = XrBridge(sdk, clock=clk)
    sdk.fail = True
    assert br.poll() is None and br.stats["errors"] == 1


@pytest.mark.parametrize("pose, ok", [
    ([0, 0, 0, 0, 0, 0, 1], True),
    ([0, 0, 0, 0.7071, 0, 0, 0.7071], True),
    ([0.0] * 7, False),
    ([1, 2, 3], False),                                         # 长度不对
    ([float("nan"), 0, 0, 0, 0, 0, 1], False),                  # R-10：平移 NaN
    ([0, 0, 0, 0, 0, float("inf"), 1], False),
])
def test_tracked_heuristic(pose, ok):
    sdk = FakeSdk()
    sdk.stamp = 1
    sdk.left_pose = pose
    assert read_frame(sdk, 0.0).left.tracked is ok
