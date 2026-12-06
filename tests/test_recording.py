"""M4 录制核心（不需要 ROS / LeRobot）：契约与旧平台一致、协议、时间对齐、组帧单位与侧序、episode 状态机、旁路数据。"""
from __future__ import annotations

import io
import math
from pathlib import Path

import pytest

from micromani_hw.config import load
from micromani_hw.recording import contract as C
from micromani_hw.recording.aligner import TimedBuffer
from micromani_hw.recording.core import ERROR, IDLE, PENDING, RECORDING, RecorderConfig, RecorderCore
from micromani_hw.recording.protocol import read_msg, write_msg

ROOT = Path(__file__).resolve().parents[1]


def test_contract_matches_old_platform():
    # 旧平台 backend/services/dataset_recorder.py：STATE_FEATURE_NAMES / PULSE_FEATURE_NAMES / GRIPPER_CURRENT_*
    assert C.STATE_FEATURE_NAMES[:7] == ("left_x_um", "left_y_um", "left_z_um", "left_roll_mdeg", "left_pitch_mdeg",
                                         "left_yaw_mdeg", "left_gripper_gap_mm")
    assert C.STATE_FEATURE_NAMES[7] == "right_x_um" and len(C.STATE_FEATURE_NAMES) == 14
    assert C.PULSE_FEATURE_NAMES[0] == "left_x_pulse" and C.PULSE_FEATURE_NAMES[-1] == "right_yaw_pulse"
    assert C.GRIPPER_CURRENT_FEATURE_NAMES == ("operator_left.gcu_raw", "operator_right.gcu_raw")
    assert C.DATASET_CONTRACT_METADATA["stateOrder"][6] == "operator_left.gripper_gap_mm"
    assert C.DATASET_CONTRACT_METADATA["version"] == "appstation.dual_arm.operator_sides.v2"
    f = C.features(["microscope"])
    assert f["observation.state"]["shape"] == [14] and f["action"]["names"] == list(C.STATE_FEATURE_NAMES)
    assert f["observation.images.microscope"] == {"dtype": "video", "shape": [2160, 3840, 3], "names": ["height", "width", "channels"]}


def test_protocol_roundtrip():
    buf = io.BytesIO()
    write_msg(buf, {"cmd": "frame", "values": {"a": [1.5, -2.0]}, "task": "插装"}, [b"\x00\x01\x02", b""])
    write_msg(buf, {"cmd": "save"})
    buf.seek(0)
    h, blobs = read_msg(buf)
    assert h == {"cmd": "frame", "values": {"a": [1.5, -2.0]}, "task": "插装"} and blobs == [b"\x00\x01\x02", b""]
    assert read_msg(buf) == ({"cmd": "save"}, [])
    with pytest.raises(EOFError):
        read_msg(buf)
    with pytest.raises(ValueError):                       # NaN 不能进协议（严格 JSON）
        write_msg(io.BytesIO(), {"v": math.nan})


def test_timed_buffer():
    b = TimedBuffer(retention_s=1.0)
    for i in range(10):
        b.append(i * 0.02, i)
    assert b.nearest(0.051, 0.01).value == 3 and b.nearest(0.5, 0.05) is None
    assert b.at_or_before(0.059, 1.0).value == 2 and b.at_or_before(-0.1, 1.0) is None
    b.append(0.031, "late")                                # 乱序插入
    assert b.nearest(0.031, 0.001).value == "late"
    b.append(5.0, "new")                                   # 超出保留时长的旧样本被裁掉
    assert b.at_or_before(0.2, 10.0) is None


class FakeWriter:
    def __init__(self):
        self.frames, self.saved, self.discarded, self.opened, self.closed = [], [], 0, None, False

    def open(self, root, repo_id, fps, features, app_info):
        self.opened = (root, repo_id, fps, features, app_info)
        return {"episodes": 3, "frames": 900}

    def frame(self, values, task, images=None):
        self.frames.append((values, task))
        self.images = getattr(self, "images", []) + [images]
        return {}

    def save(self, sidecars, quality):
        self.saved.append((sidecars, quality))
        return {"episode_index": 3 + len(self.saved) - 1, "episodes": 3 + len(self.saved), "frames": 900 + len(self.frames)}

    def discard(self):
        self.discarded += 1

    def close(self):
        self.closed = True


def make():
    station = load(ROOT / "config" / "sides.yaml")
    w = FakeWriter()
    core = RecorderCore(station, RecorderConfig(), lambda: w, clock=lambda: 0.0)
    return core, w


def feed(core, t0, t1, force_hw="hw_right", fz=-0.5):
    """模拟真实频率：滑台 50 Hz、夹爪 30 Hz、力 100 Hz、teleop 目标 50 Hz。"""
    t = t0
    while t < t1:
        k = round(t * 1000)
        if k % 20 == 0:
            for hw, x in (("hw_left", 0.1), ("hw_right", 1.2)):
                core.on_arm(hw, t, {"cmd_pos": [x, 0.0, 0.5, 1.5, 0.0, -0.25], "cmd_pulses": [100, 0, 50, 3, 0, -1],
                                    "enc_pos": [x, 0.0, 0.5, 1.5, 0.0, -0.25], "encoder_raw": [1, 2, 3, 4, 5, 6],
                                    "following_error": [0.0] * 6, "online": True})
                core.on_arm_target(hw, t, [x + 0.002, 0.0, 0.5, 1.5, 0.0, -0.25])
        if k % 33 == 0:
            for hw in ("hw_left", "hw_right"):
                core.on_gripper(hw, t, {"opening_mm": 6.5, "current_raw": 7, "usable": True, "position_permille": 650,
                                        "temperature_c": 30, "grip_state": 1, "thermal_state": 0})
        if k % 10 == 0:
            core.on_force(force_hw, t, [0.1, -0.2, fz, 0.001, 0.0, 0.0])
        t = round(t + 0.001, 6)


def test_no_dataset_does_not_record():
    core, _ = make()
    core.on_recording_state(True, 0.0)
    assert core.state == IDLE and "未设置数据集" in core.message


def test_episode_frames_units_sides_and_save():
    core, w = make()
    ok, msg = core.set_dataset("/data", "peg_1204", "插装")
    assert ok and w.opened[0] == "/data/peg_1204" and w.opened[1] == "local/peg_1204" and core.saved_episodes == 3
    assert w.opened[4]["dataContract"]["version"] == C.DATA_CONTRACT_VERSION
    feed(core, 0.0, 0.5, fz=-3.5)
    core.on_recording_state(True, 0.5)
    assert core.state == RECORDING
    feed(core, 0.5, 2.5, fz=-3.5)                             # 录制期间数据持续到达（旁路行也在此期间记录）
    core.tick(1.6)                                            # 帧时刻 ≤ 1.5 s 的帧
    assert len(w.frames) == 30                                # 0.5 + k/30 ≤ 1.5 → k = 0..30，单次最多 30 帧
    core.on_recording_state(False, 1.5)                       # 停止：补齐到停止时刻
    assert core.state == PENDING and core.k == 31 and len(w.frames) == 31
    v, task = w.frames[0]
    assert task == "插装"
    s = v["observation.state"]
    # 操作者左手 = 硬件右臂（x = 1.2 mm → 1200 µm；roll 1.5° → 1500 mdeg；yaw −0.25° → −250 mdeg）
    assert s[0] == pytest.approx(1200.0) and s[3] == pytest.approx(1500.0) and s[5] == pytest.approx(-250.0)
    assert s[6] == pytest.approx(6.5) and s[7] == pytest.approx(100.0)               # 左手夹爪；右手 x = 0.1 mm
    assert v["action"][0] == pytest.approx(1202.0) and v["action"][6] == pytest.approx(6.5)
    assert v["observation.pulses"][:3] == [100, 0, 50] and len(v["observation.pulses"]) == 12
    assert v["observation.force_left"][2] == pytest.approx(-3.5) and v["observation.force_right"] == [0.0] * 6
    assert v["observation.gripper_current_raw"] == [7.0, 7.0] and v["observation.gripper_current_valid"] == [1.0, 1.0]
    assert core.status()["alignment_exceptions"] == 0
    ok, msg = core.save()
    assert ok and "episode 003" in msg and core.state == IDLE and core.saved_episodes == 4
    assert "质检：建议复核" in msg
    side, q = w.saved[0]
    assert q["frames"] == 31 and q["forceAlarmFrames"] == 31 and q["maxForceLeft"] > 3.4 and q["status"] == "review"
    qa = q["qualityAssessment"]
    assert qa["recommendation"] == "review"
    assert {r["code"] for r in qa["reasons"]} >= {"force_alarm", "active_side_unknown"}   # 静止不动、力超提醒
    assert q["trainingQuality"]["sides"]["left"]["hardwareSide"] == "hw_right"
    assert q["health"]["arms"]["hw_left"]["offline"] == 0 and 40 <= q["quality"] <= 99
    assert len(side["encoder_raw"]) >= 2 * 49 and side["encoder_raw"][0]["dataset_side"] in ("left", "right")
    assert len(side["gripper_raw"]) >= 2 * 29


def test_pending_blocks_new_episode_and_discard():
    core, w = make()
    core.set_dataset("/data", "ds", "")
    feed(core, 0.0, 0.2)
    core.on_recording_state(True, 0.2)
    feed(core, 0.2, 1.0)
    core.on_recording_state(False, 0.5)
    assert core.state == PENDING
    core.on_recording_state(True, 0.6)
    assert core.state == PENDING and "尚未保存" in core.message
    ok, _ = core.discard()
    assert ok and w.discarded == 1 and core.state == IDLE
    assert core.save() == (False, "没有待保存的片段")
    assert not core.set_dataset("/data", "../x", "")[0]


def test_alignment_exception_when_source_missing():
    core, w = make()
    core.set_dataset("/data", "ds", "")
    feed(core, 0.0, 0.25)
    core.on_recording_state(True, 0.25)
    feed(core, 0.25, 0.3)                                      # 0.3 s 之后不再有数据
    core.on_recording_state(False, 0.6)
    assert core.k == 11 and core.exceptions.get("arm", 0) > 0                   # 回退到最近旧样本并计数
    assert w.frames[-1][0]["observation.state"][0] == pytest.approx(1200.0)


def test_images_are_picked_from_rings(tmp_path):
    import numpy as np
    from micromani_hw.camera.ring import RingWriter
    from micromani_hw.recording.images import CameraRings
    station = load(ROOT / "config" / "sides.yaml")
    w = FakeWriter()
    ring = RingWriter("global", 8, 6, 3, slots=64, path=tmp_path / "global")
    core = RecorderCore(station, RecorderConfig(cameras=(("global", 8, 6),)), lambda: w, clock=lambda: 0.0,
                        rings=CameraRings(["global"], path_of=lambda k: tmp_path / k))
    assert core.features()["observation.images.global"]["shape"] == [6, 8, 3]
    assert core.app_info()["cameras"]["global"]["feature"] == "observation.images.global"
    core.set_dataset("/data", "ds", "")
    feed(core, 0.0, 0.5)
    core.on_recording_state(True, 0.5)
    assert core.state == IDLE and "相机无画面" in core.message           # 相机没出图：拒绝开始
    for i in range(1, 26):                                              # 30 Hz 相机，t = 0.5 + i/30（到 1.33 s 为止）
        ring.write(np.full((6, 8, 3), i, np.uint8), 0.5 + i / 30, 0.0)
    core.on_recording_state(True, 0.56)
    assert core.state == RECORDING
    feed(core, 0.5, 2.0)
    core.on_recording_state(False, 1.5)
    refs = [im[0] for im in w.images]
    assert all(r["key"] == "observation.images.global" for r in refs)
    assert refs[0]["seq"] == 2 and refs[10]["seq"] == 12                 # t_k = 0.56 + k/30 → 最近帧 i = k + 2（偏差 0.007 s）
    assert core.exceptions.get("camera:global", 0) > 0                  # 1.33 s 之后相机没新帧 → 回退计数
    ring.unlink()


def test_writer_error_on_final_tick_is_not_overwritten_by_pending():
    """R-06：停止录制收尾时写入进程出错（ERROR），状态不能被无条件改回 PENDING 而吞掉异常。"""
    core, w = make()
    assert core.set_dataset("/tmp/r06", "a", "")[0]
    feed(core, -0.2, 0.0)
    core.on_recording_state(True, 0.0)
    feed(core, 0.0, 0.5)
    core.tick(0.5)

    def boom(*_a, **_k):
        raise RuntimeError("写盘失败")
    w.frame = boom
    feed(core, 0.5, 1.0)
    core.on_recording_state(False, 1.0)
    assert core.state == ERROR and "写盘失败" in core.message


def test_callbacks_status_and_state_machine_are_thread_safe():
    """T-05：数据回调线程、10 Hz status() 线程与录制状态机 / 组帧并发跑，不能出现 t0=None 相减或字典迭代中被改。"""
    import threading
    core, _ = make()
    assert core.set_dataset("/tmp/t05", "a", "")[0]
    stop, errors = threading.Event(), []

    def spam_callbacks():
        t = 0.0
        while not stop.is_set():
            t += 0.001
            try:
                core.on_arm("hw_left", t, {"cmd_pos": [0.0] * 6, "online": True})
                core.on_gripper("hw_left", t, {"opening_mm": 5.0, "usable": True})
            except Exception as exc:  # noqa: BLE001
                errors.append(exc)

    def spam_status():
        while not stop.is_set():
            try:
                core.status()
            except Exception as exc:  # noqa: BLE001
                errors.append(exc)
    ts = [threading.Thread(target=spam_callbacks), threading.Thread(target=spam_status)]
    for th in ts:
        th.start()
    try:
        for i in range(30):
            t0 = 1.0 + i
            feed(core, t0 - 0.2, t0)
            core.on_recording_state(True, t0)
            feed(core, t0, t0 + 0.3)
            core.tick(t0 + 0.3)
            core.on_recording_state(False, t0 + 0.3)
            core.discard()
    finally:
        stop.set()
        for th in ts:
            th.join()
    assert errors == []


def test_writer_handshake_failure_kills_child_and_closes_log(tmp_path):
    """T-05：写入进程握手超时 / 失败时，子进程被结束、日志句柄关闭，不留孤儿进程。"""
    import sys
    from micromani_hw.recording.writer_client import SubprocessWriter, WriterError
    script = tmp_path / "silent.py"
    script.write_text("import time\ntime.sleep(60)\n", encoding="utf-8")
    created = []
    real_init = SubprocessWriter.__init__

    def spy(self, *a, **k):
        created.append(self)
        return real_init(self, *a, **k)
    SubprocessWriter.__init__ = spy
    try:
        with pytest.raises(WriterError, match="无响应"):
            SubprocessWriter(sys.executable, str(script), str(tmp_path / "w.log"), start_timeout_s=0.3)
    finally:
        SubprocessWriter.__init__ = real_init
    w = created[0]
    assert w.p.poll() is not None and w._log.closed
