"""ROS 2 集成：pty 模拟器 + mc600_node 子进程 + 测试侧 rclpy 节点。

需要先 source /opt/ros/humble/setup.bash 和 ros2_ws/install/setup.bash，否则整文件跳过。
覆盖：状态发布与频率、目标跟随、看门狗缓停保持（不急停）、急停服务。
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
SIDE = "hw_test"


def start_sim() -> tuple[subprocess.Popen, str]:
    proc = subprocess.Popen([sys.executable, str(ROOT / "tools" / "sim_serial.py"), "mc600"],
                            stdout=subprocess.PIPE, text=True)
    line = proc.stdout.readline()
    assert "ready on" in line, line
    return proc, line.split("ready on ")[1].split()[0]


@pytest.fixture()
def stack():
    sim, port = start_sim()
    env = dict(os.environ, PYTHONPATH=f"{ROOT / 'hwlib'}{os.pathsep}{os.environ.get('PYTHONPATH', '')}")
    node_proc = subprocess.Popen(
        [sys.executable, "-m", "micromani_drivers.mc600_node", "--ros-args",
         "-p", f"side:={SIDE}", "-p", f"port:={port}", "-p", "rate_hz:=50.0", "-p", "codec:=m4"],
        env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    rclpy.init()
    node = rclpy.create_node("test_mc600_node_client")
    states: list = []
    node.create_subscription(msgs.ArmState, f"/{SIDE}/arm/state", states.append, 50)
    target_pub = node.create_publisher(msgs.ArmTarget, f"/{SIDE}/arm/target", 10)
    safety_pub = node.create_publisher(msgs.SafetyStatus, "/safety/status", 10)
    estop_cli = node.create_client(Trigger, f"/{SIDE}/arm/estop")
    try:
        yield node, states, target_pub, safety_pub, estop_cli, node_proc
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


def make_target(seq: int, x: float, vel: float = 0.0):
    t = msgs.ArmTarget(seq=seq, mode=msgs.ArmTarget.MODE_ABSOLUTE, axis_mask=0b1)
    t.position = [x, 0.0, 0.0, 0.0, 0.0, 0.0]
    t.max_velocity = [vel, 0.0, 0.0, 0.0, 0.0, 0.0]
    return t


def test_mc600_node_end_to_end(stack):
    node, states, target_pub, safety_pub, estop_cli, node_proc = stack
    assert spin_until(node, lambda: len(states) >= 20, 15.0), "没收到状态"
    assert states[-1].online and states[-1].side == SIDE
    assert states[-1].loop_rate_hz > 30.0, states[-1].loop_rate_hz
    assert states[-1].cmd_pulses[0] == pytest.approx(states[-1].cmd_pos[0] / 0.0001)   # 模拟器默认当量
    assert abs(states[-1].following_error[0]) < 1e-3          # 编码器当量已自动读取，不再是 NaN

    # 目标跟随
    target_pub.publish(make_target(1, 0.2))
    assert spin_until(node, lambda: abs(states[-1].cmd_pos[0] - 0.2) < 1e-4, 5.0)

    # 看门狗：遥操作中发一个慢目标后断流 → 缓停保持，不急停
    safety_pub.publish(msgs.SafetyStatus(state=msgs.SafetyStatus.TELEOP))
    target_pub.publish(make_target(2, 0.0, vel=0.1))          # 需要 2 s 才能走完
    # 必须是“动过之后”被看门狗停住（排除激活遥操作后、目标到达前的那次空跳）
    assert spin_until(node, lambda: states[-1].watchdog_holding and states[-1].cmd_pos[0] < 0.199, 3.0)
    # 触发那一帧的位置是缓停前读的；等停稳后再取参考点（真机缓停也有减速段）
    spin_until(node, lambda: False, 0.3)
    x_hold = states[-1].cmd_pos[0]
    spin_until(node, lambda: False, 0.5)
    assert 0.05 < x_hold < 0.2 and abs(states[-1].cmd_pos[0] - x_hold) < 1e-6   # 停住且保持

    # 新目标解除保持
    target_pub.publish(make_target(3, 0.1))
    assert spin_until(node, lambda: not states[-1].watchdog_holding, 2.0)

    # ESTOP_LATCHED 期间驱动拒收目标（锁存真源在 safety_supervisor）
    assert spin_until(node, lambda: abs(states[-1].cmd_pos[0] - 0.1) < 1e-4, 3.0)
    x_now = states[-1].cmd_pos[0]
    safety_pub.publish(msgs.SafetyStatus(state=msgs.SafetyStatus.ESTOP_LATCHED))
    spin_until(node, lambda: False, 0.3)
    target_pub.publish(make_target(4, 0.15))
    spin_until(node, lambda: False, 0.5)
    assert abs(states[-1].cmd_pos[0] - x_now) < 1e-4

    # 急停服务
    safety_pub.publish(msgs.SafetyStatus(state=msgs.SafetyStatus.READY))
    assert estop_cli.wait_for_service(timeout_sec=5.0)
    fut = estop_cli.call_async(Trigger.Request())
    assert spin_until(node, fut.done, 5.0) and fut.result().success
    assert node_proc.poll() is None
