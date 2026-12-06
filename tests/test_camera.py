"""相机（B-28，不需要 ROS）：共享内存帧环（seqlock、覆盖、重建）、合成采集线程、配置解析、录制挑帧、网页预览。"""
from __future__ import annotations

import time
from pathlib import Path

import numpy as np
import pytest

from micromani_hw.camera.ring import RingReader, RingWriter, open_reader
from micromani_hw.camera.source import CameraConfig, CameraWorker, SyntheticSource
from micromani_hw.config import ConfigError, load, parse
from micromani_hw.recording.images import CameraRings

ROOT = Path(__file__).resolve().parents[1]


def img(v: int, w: int = 8, h: int = 6) -> np.ndarray:
    return np.full((h, w, 3), v, np.uint8)


def test_ring_write_read_and_overwrite(tmp_path):
    p = tmp_path / "ring"
    w = RingWriter("t", 8, 6, 3, slots=4, path=p)
    r = RingReader("t", p)
    assert r.latest() is None and r.latest_seq() == 0 and r.times() == []
    for i in range(1, 7):
        assert w.write(img(i), 10.0 + i * 0.033, 1e9 + i) == i
    assert r.latest_seq() == 6 and r.latest().image[0, 0, 0] == 6
    assert r.read(3).image[0, 0, 0] == 3 and r.read(2) is None          # 4 槽：1、2 已被覆盖
    assert [s for s, _ in r.times()] == [3, 4, 5, 6]
    assert r.nearest(10.0 + 4 * 0.033 + 0.01, 0.02)[0] == 4 and r.nearest(20.0, 0.02) is None
    assert r.at_or_before(10.0 + 5.5 * 0.033, 1.0)[0] == 5
    f = r.read(5)
    f.image[:] = 0                                                       # 读者拿到的是拷贝
    assert r.read(5).image[0, 0, 0] == 5
    with pytest.raises(ValueError):
        w.write(img(1, 4, 4), 0.0, 0.0)
    assert not r.stale()
    w2 = RingWriter("t", 4, 4, 3, slots=2, path=p)                        # 相机重连 / 改分辨率：重建文件
    assert r.stale()
    r2 = RingReader("t", p)
    assert r2.shape == (4, 4, 3) and r2.latest() is None
    w2.unlink()
    assert r2.stale() and open_reader("t", p) is None
    w.close()


def test_ring_seqlock_detects_slot_being_written(tmp_path):
    p = tmp_path / "ring"
    w = RingWriter("t", 8, 6, 3, slots=2, path=p)
    r = RingReader("t", p)
    w.write(img(1), 1.0, 1.0)
    off = w._slot_off(1)
    w._mm[off:off + 8] = (0).to_bytes(8, "little")                       # 模拟写者正在改这个槽
    assert r.read(1) is None and r.latest() is None
    w.unlink()


def test_synthetic_worker_fills_ring(tmp_path):
    cfg = CameraConfig("global", "sim", 64, 48, fps=60.0)
    wk = CameraWorker(cfg, ring_path=tmp_path / "ring").start()
    r = None
    deadline = time.monotonic() + 3
    while time.monotonic() < deadline:
        r = r or open_reader("global", tmp_path / "ring")
        if r is not None and r.latest_seq() >= 20:
            break
        time.sleep(0.02)
    s = wk.stats()
    assert s["online"] and s["frames"] >= 20 and 30 < s["fps"] < 90 and s["error"] == ""
    f = r.latest()
    assert f.image.shape == (48, 64, 3) and abs(f.t_mono - time.monotonic()) < 0.5
    wk.stop()
    assert not (tmp_path / "ring").exists()


def test_bad_device_reports_error_and_retries(tmp_path):
    pytest.importorskip("cv2")
    wk = CameraWorker(CameraConfig("global", "/dev/nonexistent_cam", 64, 48), reconnect_s=0.05,
                      ring_path=tmp_path / "ring").start()
    time.sleep(0.3)
    s = wk.stats()
    assert not s["online"] and s["reconnects"] >= 2 and s["error"]
    wk.stop()


def test_synthetic_frame_counter_pattern():
    src = SyntheticSource(CameraConfig("x", "sim", 96, 48, fps=1000.0))
    a, b = src.read(), src.read()
    assert a.shape == (48, 96, 3) and not np.array_equal(a, b)


def test_config_cameras():
    st = load(ROOT / "config" / "sides.yaml")
    assert set(st.cameras) == {"microscope", "global", "wrist_left", "wrist_right"}
    assert st.cameras["microscope"].width == 3840 and not st.cameras["global"].connected
    assert st.recorded_cameras() == []                                   # 硬件未到：都未接入
    data = __import__("yaml").safe_load((ROOT / "config" / "sides.yaml").read_text(encoding="utf-8"))
    data["cameras"]["global"]["device"] = "sim"
    data["cameras"]["microscope"]["device"] = "/dev/video9"
    data["cameras"]["microscope"]["record"] = False
    st = parse(data)
    assert [c.key for c in st.recorded_cameras()] == ["global"]
    data["cameras"]["side"] = {"width": 1, "height": 1}
    with pytest.raises(ConfigError):
        parse(data)
    del data["cameras"]["side"]
    data["cameras"]["global"]["width"] = 0
    with pytest.raises(ConfigError):
        parse(data)


def test_camera_rings_pick_and_problems(tmp_path):
    w = RingWriter("global", 8, 6, 3, slots=8, path=tmp_path / "global")
    rings = CameraRings(["global", "wrist_left"], path_of=lambda k: tmp_path / k)
    assert rings.problems(1.0, now=0.0) == ["global", "wrist_left"]
    for i in range(1, 6):
        w.write(img(i), 1.0 + i * 0.033, 0.0)
    ref = rings.pick("global", 1.0 + 3 * 0.033 + 0.01, 0.035, 1.0)
    assert ref.seq == 3 and not ref.fallback and ref.wire("observation.images.global")["seq"] == 3
    ref = rings.pick("global", 1.5, 0.035, 1.0)                          # 0.5 s 后没有新帧：回退并记异常
    assert ref.seq == 5 and ref.fallback
    assert rings.pick("wrist_left", 1.0, 0.035, 1.0).seq == 0
    assert rings.problems(1.0, now=1.2) == ["wrist_left"] and rings.problems(1.0, now=5.0) == ["global", "wrist_left"]
    rings.close()
    w.unlink()


def test_previewer_jpeg(tmp_path):
    cv2 = pytest.importorskip("cv2")
    from micromani_hw.web.gateway import Previewer
    pv = Previewer(path_of=lambda k: tmp_path / k)
    assert pv.jpeg("global", 0) is None
    w = RingWriter("global", 64, 48, 3, slots=4, path=tmp_path / "global")
    frame = np.zeros((48, 64, 3), np.uint8)
    frame[:, :, 0] = 200                                                 # 纯红（RGB）
    w.write(frame, 1.0, 1.0)
    seq, jpg = pv.jpeg("global", 32)
    dec = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
    assert seq == 1 and dec.shape == (24, 32, 3) and dec[12, 16, 2] > 150 and dec[12, 16, 0] < 60   # BGR 解码后红在第 2 通道
    assert pv.jpeg("global", 32)[1] is jpg                               # 同一帧同一宽度不重复编码
    w.unlink()


def test_ring_inode_race_and_unlink_only_own_file(tmp_path, monkeypatch):
    """R-07：读者打开期间写者重建了环文件 → 读者判为 stale（inode 取自实际映射的文件）；
    旧写者退出时不能删掉新写者刚建的环。"""
    from micromani_hw.camera import ring as ring_mod
    p = tmp_path / "ring"
    w1 = RingWriter("t", 8, 6, 3, slots=2, path=p)
    real_close, holder = ring_mod.os.close, {}

    def close_then_rebuild(fd):
        real_close(fd)
        if "w2" not in holder:                                   # 读者关 fd 的瞬间，写者重建
            holder["w2"] = None
            holder["w2"] = RingWriter("t", 4, 4, 3, slots=2, path=p)
    monkeypatch.setattr(ring_mod.os, "close", close_then_rebuild)
    r = RingReader("t", p)
    monkeypatch.setattr(ring_mod.os, "close", real_close)
    assert r.shape == (6, 8, 3) and r.stale()                    # 映射的是旧文件，必须判过期，不会读死帧
    w1.unlink()                                                  # 旧写者退出
    assert p.exists() and RingReader("t", p).shape == (4, 4, 3)  # 新写者的环还在
    holder["w2"].unlink()
    assert not p.exists()


def test_zero_copy_v4l2_path_writes_rgb_into_ring(tmp_path):
    """T-05：V4L2 帧复用 BGR 缓冲，BGR→RGB 直接写进帧环槽（省一次整帧拷贝）；尺寸不符本帧作废、序号不前进。"""
    pytest.importorskip("cv2")
    from micromani_hw.camera.source import CameraConfig, V4L2Source
    bgr = np.zeros((6, 8, 3), np.uint8)
    bgr[..., 0] = 10                                                 # B
    bgr[..., 2] = 200                                                # R

    class FakeCap:
        def __init__(self):
            self.bufs = []

        def read(self, image=None):
            self.bufs.append(image)
            out = image if image is not None else bgr.copy()
            out[:] = bgr
            return True, out
    src = V4L2Source(CameraConfig("global", "0", 8, 6, 30))
    src.cap = FakeCap()
    a = src.read_raw()
    b = src.read_raw()
    assert a is b and src.cap.bufs[1] is a                            # 第二帧复用第一帧的缓冲
    w = RingWriter("t", 8, 6, 3, slots=4, path=tmp_path / "ring")
    r = RingReader("t", tmp_path / "ring")
    assert w.write_with(lambda dst: src.to_rgb(b, dst), 1.0, 2.0) == 1
    f = r.read(1)
    assert f.image[0, 0, 0] == 200 and f.image[0, 0, 2] == 10        # 已是 RGB
    with pytest.raises(ValueError):
        w.write_with(lambda dst: src.to_rgb(np.zeros((4, 4, 3), np.uint8), dst), 1.1, 2.1)
    assert r.latest_seq() == 1
    w.unlink()
