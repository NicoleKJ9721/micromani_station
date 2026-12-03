"""ROS 2 集成：pico_bridge + 假 SDK（micromani_hw.xr_sim）。

需要先 source /opt/ros/humble/setup.bash 和 ros2_ws/install/setup.bash，否则整文件跳过。
覆盖：/pico/state 以接近轮询频率发布、connected / tracked / 握持键字段正确；
假 SDK 时间戳冻结（模拟头显断开）后节点停止发布（下游 teleop 150 ms 保持、safety 1 s 锁存靠这个）。
"""
from __future__ import annotations

import os
import subprocess
import sys
import time
from pathlib import Path

import pytest

rclpy = pytest.importorskip("rclpy")
msgs = pytest.importorskip("micromani_msgs.msg")
pytest.importorskip("micromani_drivers")

ROOT = Path(__file__).resolve().parents[1]


def spin_until(node, cond, timeout_s: float) -> bool:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.01)
        if cond():
            return True
    return False


def test_pico_bridge_with_fake_sdk():
    env = dict(os.environ, PYTHONPATH=f"{ROOT / 'hwlib'}{os.pathsep}{os.environ.get('PYTHONPATH', '')}",
               XR_SIM_FREEZE_AFTER_S="5.0")
    proc = subprocess.Popen([sys.executable, "-m", "micromani_drivers.pico_bridge_node", "--ros-args",
                             "-p", "sdk_module:=micromani_hw.xr_sim", "-p", "rate_hz:=100.0"],
                            env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    rclpy.init()
    node = rclpy.create_node("test_pico_bridge_client")
    got: list = []
    stamps: list[float] = []

    def on(m):
        got.append(m)
        stamps.append(time.monotonic())

    node.create_subscription(msgs.XrState, "/pico/state", on, 100)
    out = ""
    try:
        assert spin_until(node, lambda: len(got) >= 20, 10.0), len(got)
        m = got[-1]
        assert m.connected and m.left.tracked and m.right.tracked
        assert m.left.grip == pytest.approx(1.0) and m.right.grip == pytest.approx(0.0)
        assert m.left.pose.orientation.w == pytest.approx(1.0)
        n0, t0 = len(got), time.monotonic()
        spin_until(node, lambda: False, 0.5)
        rate = (len(got) - n0) / (time.monotonic() - t0)
        assert rate > 50.0, rate
        # 假 SDK 在启动 5 s 后冻结时间戳：之后不应再有新消息
        spin_until(node, lambda: (time.monotonic() - stamps[-1]) > 0.3, 8.0)
        n1 = len(got)
        spin_until(node, lambda: False, 0.5)
        assert len(got) == n1, "时间戳冻结后仍在发布"
        assert proc.poll() is None
    finally:
        node.destroy_node()
        rclpy.shutdown()
        proc.terminate()
        try:
            out, _ = proc.communicate(timeout=5)
        except subprocess.TimeoutExpired:
            proc.kill()
            out, _ = proc.communicate()
        print(out[-2000:])
    assert "PICO 数据中断" in out
