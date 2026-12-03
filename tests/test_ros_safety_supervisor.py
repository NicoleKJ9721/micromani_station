"""ROS 2 集成：safety_supervisor + mc600_node + pgea_node（各接 pty 模拟器）+ 测试侧 rclpy 节点。

需要先 source /opt/ros/humble/setup.bash 和 ros2_ws/install/setup.bash，否则整文件跳过。
覆盖：设备齐全自动 READY → arm；运动中外部急停（先发布锁存，再调驱动急停，轴停住）；
锁存驻留时间内拒绝 ACK、驻留后 ACK 回 READY；急停闸门过后重新备战可正常运动；
遥操作中夹爪驱动掉线 → 心跳超时锁存；设备不全时 ACK 回 OFFLINE。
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
SIDE = "hw_sv"
S = msgs.SafetyStatus


def start_sim(*args: str) -> tuple[subprocess.Popen, str]:
    proc = subprocess.Popen([sys.executable, str(ROOT / "tools" / "sim_serial.py"), *args],
                            stdout=subprocess.PIPE, text=True)
    line = proc.stdout.readline()
    assert "ready on" in line, line
    return proc, line.split("ready on ")[1].split()[0]


def start_node(module: str, *params: str) -> subprocess.Popen:
    env = dict(os.environ, PYTHONPATH=f"{ROOT / 'hwlib'}{os.pathsep}{os.environ.get('PYTHONPATH', '')}")
    cmd = [sys.executable, "-m", f"micromani_drivers.{module}", "--ros-args"]
    for p in params:
        cmd += ["-p", p]
    return subprocess.Popen(cmd, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)


def stop(proc: subprocess.Popen) -> str:
    if proc.poll() is None:
        proc.terminate()
    try:
        out, _ = proc.communicate(timeout=5)
    except subprocess.TimeoutExpired:
        proc.kill()
        out, _ = proc.communicate()
    return out or ""


@pytest.fixture()
def stack():
    sims = [start_sim("mc600"), start_sim("pgea")]
    procs = {
        "mc600": start_node("mc600_node", f"side:={SIDE}", f"port:={sims[0][1]}", "rate_hz:=50.0", "codec:=m4"),
        "pgea": start_node("pgea_node", f"side:={SIDE}", f"port:={sims[1][1]}", "rate_hz:=30.0"),
        "sup": start_node("safety_supervisor_node", f"arms:=['{SIDE}']", f"grippers:=['{SIDE}']",
                          "min_latch_dwell_s:=1.0", "rate_hz:=20.0", "require_xr:=false"),
    }
    rclpy.init()
    node = rclpy.create_node("test_safety_client")
    rec = {"safety": [], "arm": []}
    node.create_subscription(S, "/safety/status", rec["safety"].append, 50)
    node.create_subscription(msgs.ArmState, f"/{SIDE}/arm/state", rec["arm"].append, 50)
    target_pub = node.create_publisher(msgs.ArmTarget, f"/{SIDE}/arm/target", 10)
    clients = {n: node.create_client(Trigger, f"/safety/{n}") for n in ("estop", "ack", "arm", "start_teleop")}
    outs: dict[str, str] = {}
    try:
        yield node, rec, target_pub, clients, procs, outs
    finally:
        node.destroy_node()
        rclpy.shutdown()
        for name, proc in procs.items():
            outs.setdefault(name, stop(proc))
        for sim, _ in sims:
            sim.terminate()
        for name, out in outs.items():
            print(f"===== {name} =====\n{out[-2000:]}")


def spin_until(node, cond, timeout_s: float) -> bool:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.02)
        if cond():
            return True
    return False


def call(node, client, timeout_s: float = 5.0):
    assert client.wait_for_service(timeout_sec=10.0)
    fut = client.call_async(Trigger.Request())
    assert spin_until(node, fut.done, timeout_s)
    return fut.result()


def make_target(seq: int, x: float, vel: float = 0.0):
    t = msgs.ArmTarget(seq=seq, mode=msgs.ArmTarget.MODE_ABSOLUTE, axis_mask=0b1)
    t.position = [x, 0.0, 0.0, 0.0, 0.0, 0.0]
    t.max_velocity = [vel, 0.0, 0.0, 0.0, 0.0, 0.0]
    return t


def test_safety_supervisor_end_to_end(stack):
    node, rec, target_pub, clients, procs, outs = stack
    safety, arm = rec["safety"], rec["arm"]
    state = lambda: safety[-1].state if safety else None  # noqa: E731

    # 设备齐全后自动 READY
    assert spin_until(node, lambda: state() == S.READY, 25.0), [m.active_faults for m in safety[-3:]]
    assert spin_until(node, lambda: len(arm) > 5, 5.0)
    x0 = arm[-1].cmd_pos[0]
    assert call(node, clients["arm"]).success and spin_until(node, lambda: state() == S.ARMED, 2.0)

    # 运动中外部急停：锁存 → 驱动急停 → 轴停住
    target_pub.publish(make_target(1, x0 + 0.3, vel=0.1))                    # 3 s 才能走完
    assert spin_until(node, lambda: arm[-1].cmd_pos[0] > x0 + 0.02, 3.0)
    r = call(node, clients["estop"])
    assert r.success
    assert spin_until(node, lambda: state() == S.ESTOP_LATCHED, 1.0)
    assert "外部急停" in safety[-1].last_estop_source and safety[-1].last_estop_time.sec > 0
    assert spin_until(node, lambda: not arm[-1].axis_running[0], 1.0)
    x_stop = arm[-1].cmd_pos[0]
    spin_until(node, lambda: False, 0.5)
    assert abs(arm[-1].cmd_pos[0] - x_stop) < 1e-6 and x_stop < x0 + 0.25

    # 锁存驻留时间内拒绝 ACK；锁存期间驱动拒收目标
    r = call(node, clients["ack"])
    assert not r.success and "锁存不足" in r.message
    target_pub.publish(make_target(2, x0))
    spin_until(node, lambda: False, 0.6)
    assert abs(arm[-1].cmd_pos[0] - x_stop) < 1e-6 and state() == S.ESTOP_LATCHED
    spin_until(node, lambda: False, 0.5)
    r = call(node, clients["ack"])
    assert r.success, r.message
    assert spin_until(node, lambda: state() == S.READY, 1.0)

    # 重新备战后正常运动（驱动急停闸门 0.5 s 早已过）
    assert call(node, clients["arm"]).success
    target_pub.publish(make_target(3, x0))
    assert spin_until(node, lambda: abs(arm[-1].cmd_pos[0] - x0) < 1e-4, 5.0)

    # 遥操作中夹爪驱动掉线 → 心跳超时锁存
    assert call(node, clients["start_teleop"]).success and spin_until(node, lambda: state() == S.TELEOP, 1.0)
    outs["pgea"] = stop(procs["pgea"])
    assert spin_until(node, lambda: state() == S.ESTOP_LATCHED, 3.0)
    assert "夹爪" in safety[-1].last_estop_source, safety[-1].last_estop_source
    spin_until(node, lambda: False, 1.1)
    r = call(node, clients["ack"])
    assert r.success and "OFFLINE" in r.message
    assert spin_until(node, lambda: state() == S.OFFLINE, 1.0)
    assert any("夹爪" in f for f in safety[-1].active_faults)

    assert procs["mc600"].poll() is None and procs["sup"].poll() is None
    outs["sup"] = stop(procs["sup"])
    assert outs["sup"].count(f"{SIDE} 急停回包：True") >= 2, outs["sup"][-2000:]   # 外部急停 + 心跳锁存各一次
