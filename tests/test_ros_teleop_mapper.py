"""ROS 2 集成：teleop_mapper + safety_supervisor + mc600_node + pgea_node（pty 模拟器）+ 测试侧假 PICO。

需要先 source /opt/ros/humble/setup.bash 和 ros2_ws/install/setup.bash，否则整文件跳过。
覆盖：TELEOP 前不输出；夹爪初始化（全开）后对位接管；捏离合取参考后手动 1 mm → 臂动 1 mm（粗档增益 1.0）；
捏住离合静止时持续保活，驱动看门狗不进入保持；扳机 → 夹爪指令；PICO 断流 → 映射立即停发、监督节点 1 s 后锁存急停。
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
HW = "hw_tp"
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
        "mc600": start_node("mc600_node", f"side:={HW}", f"port:={sims[0][1]}", "rate_hz:=50.0", "codec:=m4"),
        "pgea": start_node("pgea_node", f"side:={HW}", f"port:={sims[1][1]}", "rate_hz:=30.0"),
        "sup": start_node("safety_supervisor_node", f"arms:=['{HW}']", f"grippers:=['{HW}']",
                          "require_xr:=true", "xr_timeout_s:=1.0"),
        "teleop": start_node("teleop_mapper_node", f"left_hand_arm:={HW}", "right_hand_arm:=''",
                             "translation_gain:=[1.0, 0.1, 0.01]", "one_euro_min_cutoff:=0.0",
                             "deadband_mm:=0.0", "max_step:=[1.0, 1.0, 1.0, 1.0, 1.0, 1.0]", "rate_hz:=50.0"),
    }
    rclpy.init()
    node = rclpy.create_node("test_teleop_client")
    rec = {"safety": [], "arm": [], "grip_cmd": [], "teleop": []}
    node.create_subscription(S, "/safety/status", rec["safety"].append, 50)
    node.create_subscription(msgs.ArmState, f"/{HW}/arm/state", rec["arm"].append, 50)
    node.create_subscription(msgs.GripperCommand, f"/{HW}/gripper/command", rec["grip_cmd"].append, 50)
    node.create_subscription(msgs.TeleopStatus, "/teleop/status", rec["teleop"].append, 50)
    xr_pub = node.create_publisher(msgs.XrState, "/pico/state", 10)
    xr = msgs.XrState(connected=True)
    xr.left.tracked = True
    xr.left.pose.orientation.w = 1.0
    xr.right.pose.orientation.w = 1.0
    feed = {"on": True}
    node.create_timer(1 / 72, lambda: feed["on"] and xr_pub.publish(xr))
    clients = {n: node.create_client(Trigger, f"/safety/{n}") for n in ("arm", "start_teleop")}
    clients["grip_init"] = node.create_client(Trigger, f"/{HW}/gripper/initialize")
    outs: dict[str, str] = {}
    try:
        yield node, rec, xr, feed, clients, procs, outs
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
        rclpy.spin_once(node, timeout_sec=0.01)
        if cond():
            return True
    return False


def call(node, client, timeout_s: float = 5.0):
    assert client.wait_for_service(timeout_sec=10.0)
    fut = client.call_async(Trigger.Request())
    assert spin_until(node, fut.done, timeout_s)
    return fut.result()


def test_teleop_mapper_end_to_end(stack):
    node, rec, xr, feed, clients, procs, outs = stack
    safety, arm, grip_cmd, teleop = rec["safety"], rec["arm"], rec["grip_cmd"], rec["teleop"]
    state = lambda: safety[-1].state if safety else None  # noqa: E731

    assert spin_until(node, lambda: state() == S.READY and len(arm) > 5, 25.0), \
        [m.active_faults for m in safety[-3:]]
    x0 = arm[-1].cmd_pos[0]
    assert call(node, clients["grip_init"], 10.0).success      # 夹爪初始化后全开 10 mm（未初始化时 teleop 不接管夹爪）
    xr.left.grip = 1.0                                        # READY 时捏离合：不输出
    spin_until(node, lambda: False, 0.4)
    assert abs(arm[-1].cmd_pos[0] - x0) < 1e-9 and not grip_cmd

    assert call(node, clients["arm"]).success
    r = call(node, clients["start_teleop"])
    assert r.success, r.message
    assert spin_until(node, lambda: state() == S.TELEOP, 1.0)
    # 进入 TELEOP：扳机松开对应 10 mm，与夹爪实际开口一致 → 立即对位接管；离合已捏住 → 取参考
    assert spin_until(node, lambda: grip_cmd and abs(grip_cmd[-1].opening_mm - 10.0) < 1e-6, 2.0)
    assert spin_until(node, lambda: teleop and teleop[-1].clutch_engaged[0], 2.0)

    xr.left.pose.position.x = 0.001                           # 手 +1 mm → 臂 +1 mm（粗档增益 1.0）
    assert spin_until(node, lambda: abs(arm[-1].cmd_pos[0] - (x0 + 1.0)) < 1e-4, 3.0), arm[-1].cmd_pos[0]

    # 捏住离合静止 0.8 s：持续发保持目标，驱动看门狗（0.2 s）不应进入保持
    n0 = len(arm)
    spin_until(node, lambda: False, 0.8)
    assert not any(s.watchdog_holding for s in arm[n0:])
    assert teleop[-1].rate_hz > 40.0, teleop[-1].rate_hz

    xr.left.trigger = 1.0                                     # 扳机到底 → 最小开口
    assert spin_until(node, lambda: abs(grip_cmd[-1].opening_mm) < 1e-6, 2.0)

    # PICO 断流：映射立即停发（0.15 s 后清离合），监督节点 1 s 后锁存
    feed["on"] = False
    t_cut = time.monotonic()
    assert spin_until(node, lambda: not teleop[-1].clutch_engaged[0], 1.0)
    assert spin_until(node, lambda: state() == S.ESTOP_LATCHED, 3.0)
    assert time.monotonic() - t_cut > 0.9
    assert "PICO" in safety[-1].last_estop_source, safety[-1].last_estop_source
    assert all(p.poll() is None for p in procs.values())
