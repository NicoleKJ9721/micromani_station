"""ROS 2 冒烟：用 station.launch.py + 临时 sides.yaml（端口指向 4 个 pty 模拟器）一键起整套控制层。

需要先 source /opt/ros/humble/setup.bash 和 ros2_ws/install/setup.bash，否则整文件跳过。
覆盖：launch 能读配置并起 mc600×2、pgea×2、safety_supervisor、pico_bridge（假 SDK）、teleop_mapper；
双臂双夹爪状态、PICO 状态、teleop 状态都在发；监督节点自动进入 READY（证明必需集合从配置正确传入）；Ctrl-C 干净退出。
"""
from __future__ import annotations

import os
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path

import pytest
import yaml

rclpy = pytest.importorskip("rclpy")
msgs = pytest.importorskip("micromani_msgs.msg")
pytest.importorskip("micromani_drivers")

ROOT = Path(__file__).resolve().parents[1]


def start_sim(*args: str) -> tuple[subprocess.Popen, str]:
    proc = subprocess.Popen([sys.executable, str(ROOT / "tools" / "sim_serial.py"), *args],
                            stdout=subprocess.PIPE, text=True)
    line = proc.stdout.readline()
    assert "ready on" in line, line
    return proc, line.split("ready on ")[1].split()[0]


def spin_until(node, cond, timeout_s: float) -> bool:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.02)
        if cond():
            return True
    return False


@pytest.mark.skipif(shutil.which("ros2") is None, reason="ros2 CLI 不在 PATH")
def test_station_launch_brings_up_everything(tmp_path):
    sims = {}
    for hw in ("hw_left", "hw_right"):
        sims[f"mc600_{hw}"] = start_sim("mc600")
        sims[f"pgea_{hw}"] = start_sim("pgea")
    cfg = yaml.safe_load((ROOT / "config" / "sides.yaml").read_text(encoding="utf-8"))
    for hw in ("hw_left", "hw_right"):
        cfg["arms"][hw]["mc600"].update(port=sims[f"mc600_{hw}"][1], codec="m4")
        cfg["arms"][hw]["pgea"]["port"] = sims[f"pgea_{hw}"][1]
    cfg["nodes"]["pico_bridge"]["sdk_module"] = "micromani_hw.xr_sim"     # 无头显：假 SDK
    (tmp_path / "config").mkdir()
    (tmp_path / "hwlib").symlink_to(ROOT / "hwlib")               # launch 按“配置所在仓库/hwlib”找代码
    cfg_path = tmp_path / "config" / "sides.yaml"
    cfg_path.write_text(yaml.safe_dump(cfg, allow_unicode=True), encoding="utf-8")

    env = dict(os.environ, PATH=f"{Path(sys.executable).parent}{os.pathsep}{os.environ['PATH']}")  # 节点用 venv 的 python
    launch = subprocess.Popen(["ros2", "launch", "micromani_drivers", "station.launch.py", f"config:={cfg_path}"],
                              env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                              start_new_session=True)
    rclpy.init()
    node = rclpy.create_node("test_launch_client")
    seen: dict[str, list] = {k: [] for k in ("safety", "teleop", "arm_l", "arm_r", "grip_l", "grip_r", "xr")}
    node.create_subscription(msgs.XrState, "/pico/state", seen["xr"].append, 10)
    node.create_subscription(msgs.SafetyStatus, "/safety/status", seen["safety"].append, 10)
    node.create_subscription(msgs.TeleopStatus, "/teleop/status", seen["teleop"].append, 10)
    node.create_subscription(msgs.ArmState, "/hw_left/arm/state", seen["arm_l"].append, 10)
    node.create_subscription(msgs.ArmState, "/hw_right/arm/state", seen["arm_r"].append, 10)
    node.create_subscription(msgs.GripperState, "/hw_left/gripper/state", seen["grip_l"].append, 10)
    node.create_subscription(msgs.GripperState, "/hw_right/gripper/state", seen["grip_r"].append, 10)
    out = ""
    try:
        ok = spin_until(node, lambda: all(seen.values()) and seen["safety"][-1].state == msgs.SafetyStatus.READY, 30.0)
        assert ok, {k: len(v) for k, v in seen.items()}
        assert launch.poll() is None
    finally:
        node.destroy_node()
        rclpy.shutdown()
        launch.send_signal(signal.SIGINT)                     # 只发给 launch，由它转发给各节点（同 Ctrl-C 一次）
        try:
            out, _ = launch.communicate(timeout=15)
        except subprocess.TimeoutExpired:
            os.killpg(launch.pid, signal.SIGKILL)
            out, _ = launch.communicate()
        for proc, _ in sims.values():
            proc.terminate()
        print(out[-4000:])
    assert "Traceback" not in out, out[-4000:]
