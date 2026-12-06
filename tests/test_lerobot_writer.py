"""录制核心 + 真实 LeRobot 写入进程（.venv-lerobot，Python 3.12）。没有该环境时整文件跳过。

覆盖：新建数据集 → 录两条、丢一条 → 关闭 → 重新打开续写第三条；用 LeRobotDataset 读回，核对条数、帧数、特征名与旧契约一致、
单位换算与侧序、task 文本、旁路 parquet、appstation_info 的质检记录与会话历史；特征不一致的已有数据集拒绝续写。
"""
from __future__ import annotations

import json
import subprocess
from pathlib import Path

import pytest

from micromani_hw.config import load
from micromani_hw.recording import contract as C
from micromani_hw.recording.core import IDLE, PENDING, RecorderConfig, RecorderCore
from micromani_hw.recording.writer_client import SubprocessWriter, WriterError

ROOT = Path(__file__).resolve().parents[1]
PY = ROOT / ".venv-lerobot" / "bin" / "python"
SCRIPT = ROOT / "tools" / "lerobot_writer.py"
pytestmark = pytest.mark.skipif(not PY.exists(), reason="没有 .venv-lerobot（LeRobot 写入环境）")


def feed(core, t0, t1):
    t = t0
    while t < t1:
        k = round(t * 1000)
        if k % 20 == 0:
            for hw, x in (("hw_left", 0.1), ("hw_right", 1.2)):
                core.on_arm(hw, t, {"cmd_pos": [x + t * 0.01, 0.0, 0.5, 1.5, 0.0, -0.25], "cmd_pulses": [100, 0, 50, 3, 0, -1],
                                    "enc_pos": [x, 0.0, 0.5, 1.5, 0.0, -0.25], "encoder_raw": [1, 2, 3, 4, 5, 6],
                                    "following_error": [0.0] * 6, "online": True})
        if k % 33 == 0:
            for hw in ("hw_left", "hw_right"):
                core.on_gripper(hw, t, {"opening_mm": 6.5, "current_raw": 7, "usable": True, "position_permille": 650,
                                        "temperature_c": 30, "grip_state": 1, "thermal_state": 0})
        if k % 10 == 0:
            core.on_force("hw_right", t, [0.1, -0.2, -0.5, 0.001, 0.0, 0.0])
        t = round(t + 0.001, 6)


def episode(core, t0, seconds):
    feed(core, t0 - 0.2, t0)
    core.on_recording_state(True, t0)
    t = t0
    while t < t0 + seconds:
        feed(core, t, t + 0.5)
        t += 0.5
        core.tick(t)
    core.on_recording_state(False, t0 + seconds)
    assert core.state == PENDING
    return core.k


def make(tmp_path):
    station = load(ROOT / "config" / "sides.yaml")
    log = tmp_path / "writer.log"
    return RecorderCore(station, RecorderConfig(), lambda: SubprocessWriter(str(PY), str(SCRIPT), str(log)), clock=lambda: 0.0)


def test_record_resume_and_read_back(tmp_path):
    root = tmp_path / "ds"
    core = make(tmp_path)
    ok, msg = core.set_dataset(str(root), "peg", "插装测试")
    assert ok, msg
    n0 = episode(core, 10.0, 1.0)
    ok, msg = core.save()
    assert ok and "episode 000" in msg, msg
    episode(core, 20.0, 0.5)
    assert core.discard()[0] and core.state == IDLE
    n1 = episode(core, 30.0, 2.0)
    assert core.save()[0]
    core.close()

    core = make(tmp_path)                                           # 续写
    ok, msg = core.set_dataset(str(root), "peg", "插装测试 2")
    assert ok and core.saved_episodes == 2, msg
    n2 = episode(core, 40.0, 0.7)
    ok, msg = core.save()
    assert ok and "episode 002" in msg, msg
    core.close()

    ds = root / "peg"
    check = r"""
import json, sys
from lerobot.datasets.lerobot_dataset import LeRobotDataset
ds = LeRobotDataset("local/peg", root=sys.argv[1])
f0 = ds[0]
last = ds[len(ds) - 1]
print(json.dumps({
    "episodes": ds.meta.total_episodes, "frames": len(ds), "fps": ds.fps,
    "names": {k: v.get("names") for k, v in ds.features.items()},
    "state0": f0["observation.state"].tolist(), "action0": f0["action"].tolist(),
    "force_left0": f0["observation.force_left"].tolist(), "force_right0": f0["observation.force_right"].tolist(),
    "task0": f0["task"], "task_last": last["task"], "ep_last": int(last["episode_index"]),
}))
"""
    out = subprocess.run([str(PY), "-c", check, str(ds)], capture_output=True, text=True, timeout=300)
    assert out.returncode == 0, out.stderr[-3000:]
    r = json.loads(out.stdout.strip().splitlines()[-1])
    assert r["episodes"] == 3 and r["frames"] == n0 + n1 + n2 and r["fps"] == 30
    assert r["names"]["observation.state"] == list(C.STATE_FEATURE_NAMES)
    assert r["names"]["observation.pulses"] == list(C.PULSE_FEATURE_NAMES)
    assert r["names"]["observation.gripper_current_raw"] == list(C.GRIPPER_CURRENT_FEATURE_NAMES)
    s = r["state0"]
    assert s[0] == pytest.approx(1200.0 + 10.0 * 10, abs=1.0) and s[3] == pytest.approx(1500.0) and s[6] == pytest.approx(6.5)
    assert s[7] == pytest.approx(100.0 + 10.0 * 10, abs=1.0)        # 操作者右手 = 硬件左臂
    assert r["action0"][:7] == pytest.approx(s[:7])                   # 无 teleop 目标 → action 取观测
    assert r["force_left0"][2] == pytest.approx(-0.5) and r["force_right0"] == [0.0] * 6
    assert r["task0"] == "插装测试" and r["task_last"] == "插装测试 2" and r["ep_last"] == 2
    assert sorted(p.name for p in (ds / "encoder_raw").iterdir()) == [f"episode_{i:06d}.parquet" for i in range(3)]
    assert len(list((ds / "gripper_raw").iterdir())) == 3
    app = json.loads((ds / "meta" / "appstation_info.json").read_text(encoding="utf-8"))
    assert [q["episodeIndex"] for q in app["episodeQuality"]] == [0, 1, 2]
    assert [q["frames"] for q in app["episodeQuality"]] == [n0, n1, n2]
    assert len(app["sessionHistory"]) == 2 and app["dataContract"]["version"] == C.DATA_CONTRACT_VERSION


def test_refuses_resume_with_different_features(tmp_path):
    root = tmp_path / "ds"
    core = make(tmp_path)
    assert core.set_dataset(str(root), "a", "")[0]
    episode(core, 5.0, 0.3)
    assert core.save()[0]
    core.close()
    station = load(ROOT / "config" / "sides.yaml")
    other = RecorderCore(station, RecorderConfig(cameras=(("global", 640, 480),)),
                         lambda: SubprocessWriter(str(PY), str(SCRIPT), str(tmp_path / "w2.log")))
    ok, msg = other.set_dataset(str(root), "a", "")
    assert not ok and "不一致" in msg
    other.close()
    with pytest.raises(WriterError):
        SubprocessWriter(str(tmp_path / "nope" / "python"), str(SCRIPT), str(tmp_path / "w3.log"))


def test_refuses_resume_when_camera_missing(tmp_path):
    """R-06：原数据集有某路相机、本次没接（特征少了），open 就拒绝，不等到首帧 add_frame 才崩。"""
    station = load(ROOT / "config" / "sides.yaml")
    root = tmp_path / "ds"
    two = RecorderConfig(cameras=(("global", 64, 48), ("wrist_left", 64, 48)))
    core = RecorderCore(station, two, lambda: SubprocessWriter(str(PY), str(SCRIPT), str(tmp_path / "w1.log")), clock=lambda: 0.0)
    assert core.set_dataset(str(root), "a", "")[0]
    core.close()
    one = RecorderConfig(cameras=(("global", 64, 48),))
    other = RecorderCore(station, one, lambda: SubprocessWriter(str(PY), str(SCRIPT), str(tmp_path / "w2.log")), clock=lambda: 0.0)
    ok, msg = other.set_dataset(str(root), "a", "")
    assert not ok and "不一致" in msg and "wrist_left" in msg
    other.close()
    info = json.loads((root / "a" / "meta" / "appstation_info.json").read_text(encoding="utf-8"))
    assert info["sessionHistory"]                                   # 原子写出的完整 JSON
    assert not list((root / "a" / "meta").glob(".appstation_info.json.*.tmp"))


def test_camera_frames_from_ring(tmp_path):
    """图像从共享内存帧环读进 LeRobot 视频特征（帧亮度随帧号递增，读回后单调）。"""
    import numpy as np
    from micromani_hw.camera.ring import RingWriter
    from micromani_hw.recording.images import CameraRings
    ring = RingWriter("global", 64, 48, 3, slots=64, path=tmp_path / "global")
    station = load(ROOT / "config" / "sides.yaml")
    core = RecorderCore(station, RecorderConfig(cameras=(("global", 64, 48),)),
                        lambda: SubprocessWriter(str(PY), str(SCRIPT), str(tmp_path / "w.log")), clock=lambda: 0.0,
                        rings=CameraRings(["global"], path_of=lambda k: tmp_path / k))
    ok, msg = core.set_dataset(str(tmp_path / "ds"), "cam", "相机")
    assert ok, msg
    n = 0

    def cam_until(t_end):
        nonlocal n
        while 5.0 + n / 30 <= t_end:
            ring.write(np.full((48, 64, 3), min(250, 20 + n * 4), np.uint8), 5.0 + n / 30, 0.0)
            n += 1

    cam_until(5.0)
    feed(core, 4.8, 5.0)
    core.on_recording_state(True, 5.0)
    assert core.state == "RECORDING", core.message
    t = 5.0
    while t < 6.5:
        cam_until(t + 0.25)
        feed(core, t, t + 0.25)
        t += 0.25
        core.tick(t)
    core.on_recording_state(False, 6.5)
    frames = core.k
    assert core.exceptions == {}, core.exceptions
    ok, msg = core.save()
    assert ok, msg
    core.close()
    ring.unlink()
    check = r"""
import json, sys
from lerobot.datasets.lerobot_dataset import LeRobotDataset
ds = LeRobotDataset("local/cam", root=sys.argv[1])
im = [ds[i]["observation.images.global"] for i in (0, 10, 30)]
print(json.dumps({"frames": len(ds), "shape": list(im[0].shape), "means": [float(x.mean()) for x in im],
                  "dtype": ds.features["observation.images.global"]["dtype"]}))
"""
    out = subprocess.run([str(PY), "-c", check, str(tmp_path / "ds" / "cam")], capture_output=True, text=True, timeout=300)
    assert out.returncode == 0, out.stderr[-3000:]
    r = json.loads(out.stdout.strip().splitlines()[-1])
    assert r["frames"] == frames and r["shape"] == [3, 48, 64] and r["dtype"] == "video"
    m = r["means"]
    assert abs(m[0] - 20 / 255) < 0.03 and abs(m[1] - 60 / 255) < 0.03 and abs(m[2] - 140 / 255) < 0.03, m
    app = json.loads((tmp_path / "ds" / "cam" / "meta" / "appstation_info.json").read_text(encoding="utf-8"))
    assert app["cameras"]["global"]["width"] == 64 and app["vcodec"] == "h264"
