"""相机采集：V4L2（OpenCV，UVC 相机）与合成画面（无硬件演示 / 测试），采集线程把 RGB 帧写进帧环。

  CameraWorker(cfg)   一路相机一个线程：打开 → 循环读帧 → 写环；读失败自动重连（间隔 reconnect_s）
  stats()             在线、实测帧率、最近帧龄、累计帧数、重连次数、最近错误（camera_node 发 CameraStatus 用）
设备路径建议写 /dev/v4l/by-id/… 或 /dev/v4l/by-path/…（固定到具体相机 / USB 口，B-14 udev 规则一并整理）。
"""
from __future__ import annotations

import math
import threading
import time
from collections import deque
from dataclasses import dataclass
from typing import Any

import numpy as np

from micromani_hw.camera.ring import RingWriter


@dataclass
class CameraConfig:
    key: str
    device: str                  # "" = 未接入；"sim" = 合成画面；其余为 V4L2 设备路径或编号
    width: int
    height: int
    fps: float = 30.0
    fourcc: str = "MJPG"
    record: bool = True
    ring_slots: int = 0          # 0 = 按帧大小自动（约 1 s，4K 约 0.8 s）

    @property
    def connected(self) -> bool:
        return bool(self.device)

    def slots(self) -> int:
        if self.ring_slots > 0:
            return self.ring_slots
        mb = self.width * self.height * 3 / 1e6
        return 24 if mb > 8 else 32


class SyntheticSource:
    """合成画面：渐变底 + 随时间移动的竖条 + 帧号方块，可用来检查时间对齐与录制完整性。"""

    def __init__(self, cfg: CameraConfig, seed: int = 0) -> None:
        self.cfg = cfg
        h, w = cfg.height, cfg.width
        y = np.linspace(0, 255, h, dtype=np.float32)[:, None]
        x = np.linspace(0, 255, w, dtype=np.float32)[None, :]
        tint = [(60, 110, 160), (160, 110, 60), (80, 150, 90), (150, 80, 150)][seed % 4]
        self.base = np.stack([(0.25 * x + 0.25 * y) * k / 255 + 20 for k in tint], axis=-1).astype(np.uint8)
        self.n = 0
        self.period = 1.0 / max(cfg.fps, 1.0)
        self.next_t = time.monotonic()

    def open(self) -> None:
        self.next_t = time.monotonic()

    def read(self) -> np.ndarray | None:
        now = time.monotonic()
        if self.next_t > now:
            time.sleep(self.next_t - now)
        self.next_t = max(self.next_t + self.period, time.monotonic() - self.period)
        img = self.base.copy()
        w = self.cfg.width
        bar = max(4, w // 40)
        x0 = int((self.n * 4) % max(1, w - bar))
        img[:, x0:x0 + bar] = (240, 240, 240)
        s = max(6, self.cfg.height // 24)            # 帧号低 8 位编码成 8 个方块（白 = 1）
        for b in range(8):
            v = 255 if (self.n >> b) & 1 else 0
            img[s:2 * s, (b + 1) * s:(b + 2) * s] = v
        self.n += 1
        return img

    def close(self) -> None:
        pass


class V4L2Source:
    def __init__(self, cfg: CameraConfig) -> None:
        self.cfg = cfg
        self.cap: Any = None
        import cv2                                    # noqa: PLC0415
        self.cv2 = cv2
        self.actual: tuple[int, int, float] = (0, 0, 0.0)
        self._bgr: np.ndarray | None = None

    def open(self) -> None:
        cv2 = self.cv2
        dev: Any = int(self.cfg.device) if self.cfg.device.isdigit() else self.cfg.device
        cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
        if not cap.isOpened():
            raise RuntimeError(f"打不开相机 {self.cfg.device}")
        if self.cfg.fourcc:
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*self.cfg.fourcc[:4]))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.cfg.width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.cfg.height)
        cap.set(cv2.CAP_PROP_FPS, self.cfg.fps)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        w, h = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        self.actual = (w, h, float(cap.get(cv2.CAP_PROP_FPS)))
        if (w, h) != (self.cfg.width, self.cfg.height):
            cap.release()
            raise RuntimeError(f"相机 {self.cfg.device} 不支持 {self.cfg.width}×{self.cfg.height}（实际 {w}×{h}）")
        self.cap = cap

    def read(self) -> np.ndarray | None:
        bgr = self.read_raw()
        return None if bgr is None else self.cv2.cvtColor(bgr, self.cv2.COLOR_BGR2RGB)

    def read_raw(self) -> np.ndarray | None:
        """T-05：取一帧 BGR，复用同一块缓冲（不每帧新分配 25 MB）。"""
        ok, bgr = self.cap.read(self._bgr) if getattr(self, "_bgr", None) is not None else self.cap.read()
        if not ok or bgr is None:
            return None
        self._bgr = bgr
        return bgr

    def to_rgb(self, bgr: np.ndarray, dst: np.ndarray) -> None:
        """BGR → RGB 直接写进帧环槽位。"""
        if bgr.shape != dst.shape:
            raise ValueError(f"帧尺寸 {bgr.shape} 与环 {dst.shape} 不符")
        self.cv2.cvtColor(bgr, self.cv2.COLOR_BGR2RGB, dst=dst)

    def close(self) -> None:
        if self.cap is not None:
            self.cap.release()
            self.cap = None


def make_source(cfg: CameraConfig, seed: int = 0):
    return SyntheticSource(cfg, seed) if cfg.device == "sim" else V4L2Source(cfg)


class CameraWorker:
    def __init__(self, cfg: CameraConfig, seed: int = 0, reconnect_s: float = 2.0, ring_path=None,
                 on_open=None) -> None:
        self.cfg, self.seed, self.reconnect_s = cfg, seed, reconnect_s
        self.on_open = on_open                    # 打开真相机后回调（下发保存的 V4L2 控件，B-31）
        self.ring = RingWriter(cfg.key, cfg.width, cfg.height, 3, cfg.slots(), ring_path)
        self._stop = threading.Event()
        self._times: deque[float] = deque(maxlen=120)
        self._lock = threading.Lock()
        self.online = False
        self.frames = 0
        self.reconnects = 0
        self.error = ""
        self.last_t = 0.0
        self._thread = threading.Thread(target=self._run, name=f"camera_{cfg.key}", daemon=True)

    def start(self) -> "CameraWorker":
        self._thread.start()
        return self

    def stop(self, unlink: bool = True) -> None:
        self._stop.set()
        self._thread.join(timeout=3.0)
        if unlink:
            self.ring.unlink()

    def _run(self) -> None:
        src = None
        while not self._stop.is_set():
            if src is None:
                try:
                    src = make_source(self.cfg, self.seed)
                    src.open()
                    self.error = ""
                    if self.on_open is not None and self.cfg.device != "sim":
                        try:
                            self.on_open(self.cfg)
                        except Exception as exc:  # noqa: BLE001
                            self.error = f"相机控件下发失败：{exc}"
                except Exception as exc:  # noqa: BLE001
                    self.error, self.online, src = str(exc), False, None
                    self.reconnects += 1
                    self._stop.wait(self.reconnect_s)
                    continue
            zero_copy = hasattr(src, "read_raw") and hasattr(src, "to_rgb")
            try:
                img = src.read_raw() if zero_copy else src.read()
            except Exception as exc:  # noqa: BLE001
                img, self.error = None, str(exc)
            t = time.monotonic()
            if img is None:
                self.online = False
                self.error = self.error or "读帧失败"
                src.close()
                src = None
                self.reconnects += 1
                self._stop.wait(self.reconnect_s)
                continue
            try:
                if zero_copy:
                    raw = img
                    self.ring.write_with(lambda dst: src.to_rgb(raw, dst), t, time.time())
                else:
                    self.ring.write(img, t, time.time())
            except ValueError as exc:
                self.error = str(exc)
                continue
            with self._lock:
                self._times.append(t)
                self.frames += 1
                self.last_t = t
            self.online = True
        if src is not None:
            src.close()

    def stats(self) -> dict[str, Any]:
        now = time.monotonic()
        with self._lock:
            ts = [t for t in self._times if now - t <= 2.0]
            fps = (len(ts) - 1) / (ts[-1] - ts[0]) if len(ts) >= 2 and ts[-1] > ts[0] else 0.0
            age = now - self.last_t if self.last_t else math.inf
        return {"key": self.cfg.key, "device": self.cfg.device, "online": self.online and age < 1.0,
                "width": self.cfg.width, "height": self.cfg.height, "fps_target": self.cfg.fps,
                "fps": round(fps, 2), "frame_age_s": age, "frames": self.frames, "reconnects": self.reconnects,
                "error": self.error, "ring": str(self.ring.path), "record": self.cfg.record}
