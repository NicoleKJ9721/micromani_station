"""录制侧的相机帧选择：按帧时刻从共享内存帧环里挑帧，只传“环路径 + 帧序号”给写入进程（图像不经管道）。

挑帧规则同滑台 / 力：|帧时刻 − t_k| ≤ max_skew（旧平台 camera 0.035 s）取最近帧；没有则取不晚于 t_k 的最新帧
（≤ stale_s）并记对齐异常；仍没有则 seq = 0（写入进程填黑帧）也记异常。
"""
from __future__ import annotations

import time
from dataclasses import dataclass
from pathlib import Path
from typing import Callable

from micromani_hw.camera.ring import RingReader, open_reader, ring_path


@dataclass
class ImageRef:
    key: str          # 相机名
    ring: str         # 帧环文件路径
    seq: int          # 0 = 没有可用帧
    fallback: bool    # 不在 max_skew 内（对齐异常）

    def wire(self, feature: str) -> dict:
        return {"key": feature, "ring": self.ring, "seq": self.seq}


class CameraRings:
    def __init__(self, keys: list[str], path_of: Callable[[str], Path] = ring_path) -> None:
        self.keys = list(keys)
        self._path_of = path_of
        self._readers: dict[str, RingReader | None] = {k: None for k in self.keys}

    def reader(self, key: str) -> RingReader | None:
        r = self._readers.get(key)
        if r is None or r.stale():
            if r is not None:
                r.close()
            r = open_reader(key, self._path_of(key))
            self._readers[key] = r
        return r

    def pick(self, key: str, t: float, max_skew: float, stale_s: float) -> ImageRef:
        r = self.reader(key)
        path = str(self._path_of(key))
        if r is None:
            return ImageRef(key, path, 0, True)
        hit = r.nearest(t, max_skew)
        if hit is not None:
            return ImageRef(key, path, hit[0], False)
        old = r.at_or_before(t, stale_s)
        return ImageRef(key, path, old[0] if old else 0, True)

    def problems(self, max_age_s: float = 1.0, now: float | None = None) -> list[str]:
        """没有新帧的相机（开始录制前检查）。"""
        now = time.monotonic() if now is None else now
        bad = []
        for k in self.keys:
            r = self.reader(k)
            f = None if r is None else r.times()
            if not f or now - f[-1][1] > max_age_s:
                bad.append(k)
        return bad

    def close(self) -> None:
        for r in self._readers.values():
            if r is not None:
                r.close()
        self._readers = {k: None for k in self.keys}
