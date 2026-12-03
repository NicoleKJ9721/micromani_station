"""ROS 2 集成：pty 夹爪模拟器 + pgea_node 子进程 + 测试侧 rclpy 节点。

需要先 source /opt/ros/humble/setup.bash 和 ros2_ws/install/setup.bash，否则整文件跳过。
覆盖：状态发布与频率、初始化服务、夹住物体、断使能锁存（对应旧平台“断不了使能”）、重新使能。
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
from std_srvs.srv import Trigger  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
SIDE = "hw_gtest"


@pytest.fixture()
def stack():
    sim = subprocess.Popen([sys.executable, str(ROOT / "tools" / "sim_serial.py"), "pgea", "--object-width", "400"],
                           stdout=subprocess.PIPE, text=True)
    line = sim.stdout.readline()
    assert "ready on" in line, line
    port = line.split("ready on ")[1].split()[0]
    env = dict(os.environ, PYTHONPATH=f"{ROOT / 'hwlib'}{os.pathsep}{os.environ.get('PYTHONPATH', '')}")
    node_proc = subprocess.Popen(
        [sys.executable, "-m", "micromani_drivers.pgea_node", "--ros-args",
         "-p", f"side:={SIDE}", "-p", f"port:={port}", "-p", "rate_hz:=30.0"],
        env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    rclpy.init()
    node = rclpy.create_node("test_pgea_node_client")
    states: list = []
    node.create_subscription(msgs.GripperState, f"/{SIDE}/gripper/state", states.append, 50)
    cmd_pub = node.create_publisher(msgs.GripperCommand, f"/{SIDE}/gripper/command", 10)
    clients = {n: node.create_client(Trigger, f"/{SIDE}/gripper/{n}") for n in ("initialize", "disable", "enable")}
    try:
        yield node, states, cmd_pub, clients, node_proc
    finally:
        node.destroy_node()
        rclpy.shutdown()
        node_proc.terminate()
        try:
            out, _ = node_proc.communicate(timeout=5)
        except subprocess.TimeoutExpired:
            node_proc.kill()
            out = ""
        sim.terminate()
        print(out[-3000:])


def spin_until(node, cond, timeout_s: float) -> bool:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.02)
        if cond():
            return True
    return False


def call(node, client, timeout_s: float = 10.0):
    assert client.wait_for_service(timeout_sec=5.0)
    fut = client.call_async(Trigger.Request())
    assert spin_until(node, fut.done, timeout_s)
    return fut.result()


def command(mm: float, force: int = 30, speed: int = 100):
    return msgs.GripperCommand(opening_mm=mm, force_percent=force, speed_percent=speed)


def test_pgea_node_end_to_end(stack):
    node, states, cmd_pub, clients, node_proc = stack
    assert spin_until(node, lambda: len(states) >= 10, 15.0), "没收到状态"
    s = states[-1]
    assert s.online and not s.initialized and s.grip_state == msgs.GripperState.GRIP_NOT_INITIALIZED
    assert s.loop_rate_hz > 20.0, s.loop_rate_hz

    n_before = len(states)
    assert call(node, clients["initialize"]).success
    assert len(states) - n_before >= 5                      # 初始化期间状态照常发布（不再阻塞循环）
    assert spin_until(node, lambda: states[-1].initialized, 3.0)

    # 闭合到 2 mm，模拟器在 4 mm 处夹到物体
    cmd_pub.publish(command(2.0))
    assert spin_until(node, lambda: states[-1].grip_state == msgs.GripperState.GRIP_GRASPED, 5.0)
    assert states[-1].opening_mm == pytest.approx(4.0, abs=0.05) and states[-1].force_percent == 30

    # 断使能：锁存后不再响应运动指令
    assert call(node, clients["disable"]).success
    assert spin_until(node, lambda: states[-1].disable_latched and not states[-1].enabled, 3.0)
    cmd_pub.publish(command(10.0))
    spin_until(node, lambda: False, 0.8)
    assert states[-1].opening_mm == pytest.approx(4.0, abs=0.05)

    # 重新使能后恢复响应
    assert call(node, clients["enable"]).success
    assert spin_until(node, lambda: not states[-1].disable_latched, 3.0)
    cmd_pub.publish(command(10.0, speed=100))
    assert spin_until(node, lambda: states[-1].opening_mm > 9.9, 5.0)
    assert node_proc.poll() is None
