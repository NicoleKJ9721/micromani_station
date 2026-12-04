"""ROS 2 冒烟：用 station.launch.py + 临时 sides.yaml（端口指向 4 个 pty 模拟器）一键起整套控制层。

需要先 source /opt/ros/humble/setup.bash 和 ros2_ws/install/setup.bash，否则整文件跳过。
覆盖：launch 能读配置并起 mc600×2、pgea×2、safety_supervisor、pico_bridge（假 SDK）、teleop_mapper、web_gateway；
双臂双夹爪状态、PICO 状态、teleop 状态都在发；监督节点自动进入 READY（证明必需集合从配置正确传入）；
Web 网关：页面、配置、快照（含六维力模拟、夹爪指令）、WebSocket、经网关调服务（夹爪初始化、使能 / 失能）并记录事件；
录制（仓库有 .venv-lerobot 时）：经网关设数据集 → 遥操作 → 录 ~2 s → 停止进入待保存 → 保存，数据集落盘；Ctrl-C 干净退出。
"""
from __future__ import annotations

import json
import os
import shutil
import signal
import socket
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


def free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def web_checks(port: int, spin) -> None:
    import httpx                                           # noqa: PLC0415
    from websockets.sync.client import connect             # noqa: PLC0415
    base = f"http://127.0.0.1:{port}"
    deadline = time.monotonic() + 10
    while True:                                            # 等 uvicorn 起来、快照里四个设备都到齐
        spin()
        try:
            snap = httpx.get(f"{base}/api/snapshot", timeout=1).json()
            if (snap["safety"] and snap["safety"]["state"] == 1 and all(snap["arms"].values())
                    and all(snap["grippers"].values()) and snap["teleop"] and snap["xr"]):
                break
        except httpx.HTTPError:
            pass
        assert time.monotonic() < deadline, "web_gateway 未就绪"
    assert snap["arms"]["hw_left"]["online"] and len(snap["arms"]["hw_left"]["cmd_pos"]) == 6
    assert snap["xr"]["connected"] and snap["teleop"] is not None and len(snap["teleop"]["blocker"]) == 2
    deadline = time.monotonic() + 5
    while not all(snap["force"].values()):                  # 六维力：HKVL pty 模拟 → hkvl_node（mN / mN·m）
        assert time.monotonic() < deadline, snap["force"]
        time.sleep(0.1)
        snap = httpx.get(f"{base}/api/snapshot", timeout=1).json()
    assert all(len(f["values"]) == 6 and f["age_s"] < 1.0 for f in snap["force"].values())
    deadline = time.monotonic() + 5
    while not all((snap.get("force_status") or {}).values()):
        assert time.monotonic() < deadline, snap.get("force_status")
        time.sleep(0.1)
        snap = httpx.get(f"{base}/api/snapshot", timeout=1).json()
    fs = snap["force_status"]["hw_left"]
    assert fs["connected"] and 800 < fs["sample_hz"] < 1200 and fs["crc_errors"] == 0, fs
    assert 1400 < snap["force"]["hw_left"]["values"][2] < 2100              # 未去皮：Fz ≈ 偏置 2.1 N − 0.4 N
    r = httpx.post(f"{base}/api/force/hw_left/tare", timeout=10).json()
    assert r["success"], r
    time.sleep(0.6)
    snap = httpx.get(f"{base}/api/snapshot", timeout=1).json()
    assert abs(snap["force_status"]["hw_left"]["tare_bias"][2] - 1.7) < 0.3
    assert abs(snap["force"]["hw_left"]["values"][2]) < 200                  # 去皮后 Fz 回到零附近（mN）
    deadline = time.monotonic() + 5
    while not (snap.get("cameras", {}).get("global") or {}).get("online"):       # 合成相机（共享内存帧环）
        assert time.monotonic() < deadline, snap.get("cameras")
        time.sleep(0.1)
        snap = httpx.get(f"{base}/api/snapshot", timeout=1).json()
    cam = snap["cameras"]["global"]
    assert cam["width"] == 160 and cam["fps"] > 20 and list(snap["cameras"]) == ["global"]
    r = httpx.get(f"{base}/api/camera/global/snapshot.jpg?w=80", timeout=2)
    assert r.status_code == 200 and r.content[:2] == b"\xff\xd8"
    with httpx.stream("GET", f"{base}/api/camera/global/mjpeg?w=80", timeout=3) as st:   # 预览流：读到两帧即可
        buf = b""
        for chunk in st.iter_bytes():
            buf += chunk
            if buf.count(b"--frame") >= 2:
                break
    assert buf.count(b"\xff\xd8") >= 1
    assert "<div id=\"root\">" in httpx.get(f"{base}/", timeout=2).text            # 前端页面（web/dist）
    assert httpx.get(f"{base}/api/config", timeout=2).json()["operator_to_hw"]["left"] == "hw_right"
    with connect(f"ws://127.0.0.1:{port}/ws", open_timeout=3) as ws:
        assert json.loads(ws.recv(timeout=3))["safety"]["state"] == 1
    from test_compat import check_like_old_frontend                             # B-35：旧前端兼容层（18082）
    with connect("ws://127.0.0.1:18082/ws", open_timeout=3) as ws:
        msgs = [json.loads(ws.recv(timeout=3)) for _ in range(3)]
        assert msgs[0]["type"] == "control_lease" and msgs[0]["data"]["status"] == "active", msgs[0]
        tele = next(m["data"] for m in msgs if m["type"] == "telemetry")
        check_like_old_frontend(tele)
        assert tele["halOk"] and tele["forceStatus"]["sides"]["left"]["healthy"], tele["forceStatus"]
    assert httpx.get("http://127.0.0.1:18082/api/settings", timeout=3).json()["force"]["source"] == "hkvl_serial"
    assert httpx.get("http://127.0.0.1:18082/api/datasets", timeout=5).json()["ok"]
    r = httpx.post("http://127.0.0.1:18082/api/motion/manual_axis_move", timeout=5,    # 兼容层第 2 期：就绪态点动被原生门控拒绝
                   json={"side": "right", "axis": "Z", "direction": 1, "step": 10, "speedMode": "fine"}).json()
    assert r["ok"] is False and "ARMED" in r["message"], r
    r = httpx.post(f"{base}/api/gripper/hw_left/initialize", timeout=15).json()
    assert r["success"], r
    r = httpx.post(f"{base}/api/manual/hw_right/jog", json={"axis": 2, "delta": 0.1}, timeout=5).json()
    assert not r["success"] and "ARMED" in r["message"], r                       # 就绪态不许点动
    opening = lambda: (httpx.get(f"{base}/api/snapshot", timeout=1).json()["grippers"]["hw_left"] or {}).get("opening_mm", -9)  # noqa: E731
    o0 = opening()
    for target in (4.0, o0):                                                     # 手动开合（非遥操作），再回原开口
        r = httpx.post(f"{base}/api/gripper/hw_left/move",
                       json={"opening_mm": round(target, 3), "force_pct": 30, "speed_pct": 100}, timeout=5).json()
        assert r["success"], r
        deadline = time.monotonic() + 6
        while abs(opening() - target) > 0.05:
            assert time.monotonic() < deadline, f"夹爪没有到 {target} mm（{opening()}）"
            time.sleep(0.1)
    r = httpx.post(f"{base}/api/safety/arm", timeout=5).json()
    assert r["success"], r
    deadline = time.monotonic() + 3
    while httpx.get(f"{base}/api/snapshot", timeout=1).json()["safety"]["state"] != 2:
        assert time.monotonic() < deadline, "使能后快照未进入 ARMED"
        time.sleep(0.05)
    manual_checks(base)
    settings_checks(base)
    d = httpx.get(f"{base}/api/force/hw_left/stats", params={"seconds": 1}, timeout=3).json()      # 力统计（HKVL 模拟器）
    assert d["n"] > 50 and set(d["channels"]) == {"Fx", "Fy", "Fz", "Mx", "My", "Mz"}, d
    csv = httpx.get(f"{base}/api/force/hw_left/export.csv", params={"seconds": 1}, timeout=3).text.splitlines()
    assert csv[0].startswith("t_s,") and len(csv) > 50
    assert httpx.get(f"{base}/api/camera/global/controls", timeout=3).status_code == 409             # 合成画面无控件
    assert httpx.post(f"{base}/api/safety/disarm", timeout=5).json()["success"]
    assert httpx.post(f"{base}/api/safety/bogus", timeout=2).status_code == 404
    time.sleep(0.3)
    texts = [e["text"] for e in httpx.get(f"{base}/api/snapshot", timeout=1).json()["events"]]
    assert any("就绪 → 已使能" in x for x in texts) and any("硬件左臂 夹爪初始化" in x for x in texts), texts


def settings_checks(base: str) -> None:
    """B-31：热更新经 ROS 参数服务到节点；网关本地参数立即反映；需重启的只保存；交叉校验；快照。"""
    import httpx                                           # noqa: PLC0415
    post = lambda path, body=None: httpx.post(f"{base}/api/settings{path}", json=body, timeout=10).json()  # noqa: E731
    items = {i["key"]: i for i in httpx.get(f"{base}/api/settings", timeout=5).json()["items"]}
    assert items["nodes.teleop_mapper.translation_gain"]["value"] == [0.5, 0.15, 0.03]
    r = post("", {"changes": {"nodes.teleop_mapper.translation_gain": [0.8, 0.2, 0.04],
                              "nodes.hkvl_node.lowpass_cutoff_hz": 20.0,
                              "arms.hw_left.hkvl.axis_sign": [1, 1, -1, 1, 1, -1],
                              "nodes.safety_supervisor.following_error_ticks": 4,
                              "nodes.mc600_node.default_velocity": [2.0] * 6,
                              "nodes.manual.max_step": [2.0, 2.0, 2.0, 10.0, 10.0, 1.0],
                              "arms.hw_right.soft_max": [24.0, 37.5, 37.5, 180.0, 70.0, 7.5]}})
    assert r["success"], r
    res = r["results"]
    for k in ("nodes.teleop_mapper.translation_gain", "nodes.hkvl_node.lowpass_cutoff_hz", "arms.hw_left.hkvl.axis_sign",
              "nodes.safety_supervisor.following_error_ticks", "nodes.mc600_node.default_velocity", "nodes.manual.max_step"):
        assert res[k]["applied"] == "live", (k, res[k])
    assert res["arms.hw_right.soft_max"]["applied"] == "restart" and "teleop_mapper" in r["restart"]
    assert httpx.get(f"{base}/api/config", timeout=2).json()["manual"]["max_step"][0] == 2.0
    r = post("", {"changes": {"arms.hw_left.soft_min": [-25.0, -37.5, -37.5, -180.0, -70.0, 8.0]}})
    assert not r["success"] and "min 必须小于 max" in r["message"], r
    r = post("", {"changes": {"nodes.teleop_mapper.translation_gain": [0.8, 0.2]}})
    assert not r["success"], r
    assert post("/snapshots", {"name": "测试快照"})["success"]
    r = post("/reset", {"keys": ["nodes.teleop_mapper.translation_gain", "arms.hw_right.soft_max"]})
    assert r["success"] and r["results"]["nodes.teleop_mapper.translation_gain"]["applied"] == "live", r
    items = {i["key"]: i for i in httpx.get(f"{base}/api/settings", timeout=5).json()["items"]}
    assert not items["nodes.teleop_mapper.translation_gain"]["overridden"]
    assert items["nodes.hkvl_node.lowpass_cutoff_hz"]["overridden"]
    r = post("/snapshots/测试快照/load")
    assert r["success"] and r["results"]["nodes.teleop_mapper.translation_gain"]["applied"] == "live", r
    snaps = httpx.get(f"{base}/api/settings", timeout=5).json()["snapshots"]
    assert [s["name"] for s in snaps] == ["测试快照"]
    assert httpx.delete(f"{base}/api/settings/snapshots/测试快照", timeout=5).json()["success"]


def manual_checks(base: str) -> None:
    """B-30：ARMED 下点动 / 回零 / 读参数走通，越软限位被拒（模拟器）。"""
    import httpx                                           # noqa: PLC0415
    arm = lambda: httpx.get(f"{base}/api/snapshot", timeout=1).json()["arms"]["hw_right"]   # noqa: E731

    def wait_pos(i: int, v: float, timeout_s: float = 3.0) -> None:
        deadline = time.monotonic() + timeout_s
        while abs(arm()["cmd_pos"][i] - v) > 1e-4:
            assert time.monotonic() < deadline, f"轴 {i} 未到 {v}：{arm()['cmd_pos']}"
            time.sleep(0.05)

    for _ in range(2):
        r = httpx.post(f"{base}/api/manual/hw_right/jog", json={"axis": 2, "delta": 0.1}, timeout=5).json()
        assert r["success"], r
    assert r["target"] == pytest.approx(0.2)                                    # 连点：以上一目标为基准
    wait_pos(2, 0.2)
    for k in range(7):                                                           # yaw 软限位 ±7.5°，单步 1°
        r = httpx.post(f"{base}/api/manual/hw_right/jog", json={"axis": 5, "delta": 1.0}, timeout=5).json()
        assert r["success"], (k, r)
    r = httpx.post(f"{base}/api/manual/hw_right/jog", json={"axis": 5, "delta": 1.0}, timeout=5).json()
    assert not r["success"] and "软限位" in r["message"], r
    r = httpx.post(f"{base}/api/manual/hw_right/jog", json={"axis": 0, "delta": 5.0}, timeout=5).json()
    assert not r["success"] and "单步" in r["message"], r
    r = httpx.post(f"{base}/api/manual/hw_right/home", json={"axes": 0b100}, timeout=6).json()
    assert r["success"], r
    wait_pos(2, 0.0)
    r = httpx.post(f"{base}/api/origin/hw_right/record", timeout=5).json()      # 工作原点：Z 在 0 时记录
    assert r["success"] and r["origin"]["current"][2] == pytest.approx(0.0, abs=1e-6), r
    r = httpx.post(f"{base}/api/manual/hw_right/jog", json={"axis": 2, "delta": 0.3}, timeout=5).json()
    assert r["success"], r
    wait_pos(2, 0.3)
    r = httpx.post(f"{base}/api/origin/hw_right/goto", json={"speed_scale": 1.0}, timeout=5).json()
    assert r["success"], r
    wait_pos(2, 0.0)
    mem = lambda: httpx.get(f"{base}/api/memory", timeout=2).json()            # noqa: E731
    assert httpx.post(f"{base}/api/memory/record/start", json={"name": "冒烟"}, timeout=2).json()["success"]
    assert httpx.post(f"{base}/api/manual/hw_right/jog", json={"axis": 2, "delta": 0.15}, timeout=5).json()["success"]
    wait_pos(2, 0.15)
    assert httpx.post(f"{base}/api/manual/hw_right/goto", json={"axis": 0, "target": 0.2}, timeout=5).json()["success"]
    wait_pos(0, 0.2)
    r = httpx.post(f"{base}/api/memory/record/stop", json={"save": True}, timeout=2).json()
    assert r["success"] and "2 步" in r["message"], r
    mid = mem()["memories"][-1]["id"]
    assert httpx.post(f"{base}/api/origin/hw_right/goto", json={"speed_scale": 1.0}, timeout=5).json()["success"]
    wait_pos(2, 0.0)
    wait_pos(0, 0.0)
    r = httpx.post(f"{base}/api/memory/{mid}/replay", timeout=2).json()
    assert r["success"], r
    deadline = time.monotonic() + 20
    while mem()["replay"]["state"] == "running":
        assert time.monotonic() < deadline, mem()
        time.sleep(0.1)
    assert mem()["replay"]["state"] == "done", mem()
    wait_pos(2, 0.15)
    wait_pos(0, 0.2)
    assert httpx.post(f"{base}/api/origin/hw_right/goto", json={"speed_scale": 1.0}, timeout=5).json()["success"]
    wait_pos(2, 0.0)
    wait_pos(0, 0.0)
    r = httpx.post(f"{base}/api/arm/hw_right/probe", timeout=8).json()
    assert r["success"] and r["data"]["axes"]["Z"]["HOME_SPD"] == 1.0, r
    r = httpx.post(f"{base}/api/arm/hw_right/params", timeout=10,
                   json={"writes": [{"axis": 0, "param": "HIGH_SPD", "value": 6.5}]}).json()
    assert r["success"] and r["data"]["results"][0]["readback"] == 6.5, r
    r = httpx.post(f"{base}/api/arm/hw_right/params", timeout=10,
                   json={"writes": [{"axis": 0, "param": "PULSE_EQUIV", "value": 0.002}]}).json()
    assert not r["success"] and "专家" in r["message"], r


def recorder_checks(port: int, ds_root: Path) -> None:
    import httpx                                           # noqa: PLC0415
    base = f"http://127.0.0.1:{port}"
    snap = lambda: httpx.get(f"{base}/api/snapshot", timeout=1).json()            # noqa: E731
    deadline = time.monotonic() + 10
    while not snap().get("recorder"):
        assert time.monotonic() < deadline, "录制节点状态未出现在快照里"
        time.sleep(0.1)
    assert httpx.get(f"{base}/api/config", timeout=2).json()["recording_available"] is True
    r = httpx.post(f"{base}/api/recorder/dataset", json={"name": "smoke", "task": "冒烟测试"}, timeout=200).json()
    assert r["success"], r
    assert httpx.post(f"{base}/api/safety/arm", timeout=5).json()["success"]
    r = httpx.post(f"{base}/api/safety/start_teleop", timeout=5).json()
    assert r["success"], r
    r = httpx.post(f"{base}/api/safety/start_recording", timeout=5).json()
    assert r["success"], r
    time.sleep(2.0)
    rec = snap()["recorder"]
    assert rec["state_name"] == "RECORDING" and rec["frames"] > 30 and 25 < rec["measured_fps"] < 35, rec
    assert httpx.post(f"{base}/api/safety/stop_recording", timeout=5).json()["success"]
    deadline = time.monotonic() + 5
    while (rec := snap()["recorder"])["state_name"] != "PENDING":
        assert time.monotonic() < deadline, rec
        time.sleep(0.05)
    frames = rec["frames"]
    assert 50 <= frames <= 80, rec
    r = httpx.post(f"{base}/api/recorder/save", timeout=300).json()
    assert r["success"] and "episode 000" in r["message"], r
    deadline = time.monotonic() + 3
    while (rec := snap()["recorder"])["saved_episodes"] != 1:
        assert time.monotonic() < deadline, rec
        time.sleep(0.05)
    assert rec["state_name"] == "IDLE" and rec["total_frames"] == frames
    info = json.loads((ds_root / "smoke" / "meta" / "info.json").read_text(encoding="utf-8"))
    assert info["total_episodes"] == 1 and info["total_frames"] == frames and info["fps"] == 30
    assert info["features"]["observation.state"]["names"][0] == "left_x_um"
    assert info["features"]["observation.images.global"]["shape"] == [120, 160, 3]
    assert info["features"]["observation.images.global"]["dtype"] == "video"
    assert "observation.images.microscope" not in info["features"]                 # 未接入的相机不进数据集
    assert (ds_root / "smoke" / "encoder_raw" / "episode_000000.parquet").is_file()
    app = json.loads((ds_root / "smoke" / "meta" / "appstation_info.json").read_text(encoding="utf-8"))
    assert app["episodeQuality"][0]["frames"] == frames and app["dataContract"]["version"].endswith(".v2")
    lst = httpx.get(f"{base}/api/datasets", timeout=10).json()                     # B-32：数据集复核（旧平台接口形状）
    assert lst["ok"] and [d["id"] for d in lst["data"]["datasets"]] == ["smoke"], lst
    ep = lst["data"]["datasets"][0]["episodes"][0]
    assert ep["id"] == "episode_000000" and ep["frames"] == frames and ep["status"] == "review", ep
    assert ep["qualityAssessment"]["recommendation"] in ("accept", "review", "rerecord"), ep
    assert ep["trainingQuality"]["sides"]["left"]["hardwareSide"] == "hw_right", ep
    det = httpx.get(f"{base}/api/datasets/smoke/episodes/episode_000000", timeout=10).json()["data"]["episode"]
    assert len(det["samples"]) == frames and len(det["samples"][0]["leftJoints"]) == 6, det["samples"][:1]
    img = httpx.get(f"{base}/api/datasets/smoke/frame_image",
                    params={"episode_id": "episode_000000", "camera": "global", "frame": 10}, timeout=20)
    assert img.status_code == 200 and img.content[:2] == b"\xff\xd8", (img.status_code, img.text[:200])
    r = httpx.patch(f"{base}/api/datasets/smoke/episodes/episode_000000", json={"status": "valid"}, timeout=5).json()
    assert r["ok"], r
    assert httpx.get(f"{base}/api/datasets/smoke/stats", timeout=5).json()["data"]["statusCounts"] == {"valid": 1}
    assert httpx.delete(f"{base}/api/datasets/smoke", timeout=5).status_code == 409          # 录制节点正在用
    assert httpx.post(f"{base}/api/safety/stop_teleop", timeout=5).json()["success"]
    assert httpx.post(f"{base}/api/safety/disarm", timeout=5).json()["success"]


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
        sims[f"hkvl_{hw}"] = start_sim("hkvl", "--seed", "1" if hw == "hw_left" else "2")
    cfg = yaml.safe_load((ROOT / "config" / "sides.yaml").read_text(encoding="utf-8"))
    for hw in ("hw_left", "hw_right"):
        cfg["arms"][hw]["mc600"].update(port=sims[f"mc600_{hw}"][1], codec="m4")
        cfg["arms"][hw]["pgea"]["port"] = sims[f"pgea_{hw}"][1]
        cfg["arms"][hw]["hkvl"]["port"] = sims[f"hkvl_{hw}"][1]
    cfg["nodes"]["pico_bridge"]["sdk_module"] = "micromani_hw.xr_sim"     # 无头显：假 SDK
    for key in cfg["cameras"]:                                            # 相机：只接 global（合成画面，小尺寸）
        cfg["cameras"][key]["device"] = ""
    cfg["cameras"]["global"].update(device="sim", width=160, height=120)
    ds_root = tmp_path / "datasets"
    cfg["nodes"].setdefault("recorder", {})["dataset_root"] = str(ds_root)
    with_recorder = (ROOT / ".venv-lerobot" / "bin" / "python").exists()
    (tmp_path / "config").mkdir()
    for d in ("hwlib", "web", ".venv", ".venv-lerobot", "tools"):  # launch 按“配置所在仓库”找 hwlib、web/dist、.venv、录制环境
        if (ROOT / d).exists():
            (tmp_path / d).symlink_to(ROOT / d)
    port = free_port()
    cfg_path = tmp_path / "config" / "sides.yaml"
    cfg_path.write_text(yaml.safe_dump(cfg, allow_unicode=True), encoding="utf-8")

    env = dict(os.environ, PATH=f"{Path(sys.executable).parent}{os.pathsep}{os.environ['PATH']}",  # 节点用 venv 的 python
               MICROMANI_NO_OVERRIDES="0")                     # 硬件设置写到临时 config/overrides.yaml
    launch = subprocess.Popen(["ros2", "launch", "micromani_drivers", "station.launch.py", f"config:={cfg_path}", f"web_port:={port}"],
                              env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                              start_new_session=True,      # 后台任务里 SIGINT 是忽略的；子进程恢复默认，才像终端 Ctrl-C
                              preexec_fn=lambda: signal.signal(signal.SIGINT, signal.SIG_DFL))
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
        web_checks(port, lambda: rclpy.spin_once(node, timeout_sec=0.01))
        assert launch.poll() is None
        if with_recorder:
            recorder_checks(port, ds_root)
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
    assert not Path("/dev/shm/micromani_cam_global").exists(), "camera_node 退出时没有删除帧环文件"
