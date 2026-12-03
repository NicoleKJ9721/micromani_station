"""按时间对齐的环形缓冲（思路沿用旧平台 TimedRingBuffer：nearest 只接受最大偏差内的样本，缺样由上层决定回退）。"""
from __future__ import annotations

import bisect
import threading
from dataclasses import dataclass
from typing import Any


@dataclass
class Sample:
    t: float            # 主机单调时钟（秒）
    value: Any


class TimedBuffer:
    def __init__(self, retention_s: float = 3.0) -> None:
        self.retention_s = retention_s
        self._t: list[float] = []
        self._v: list[Any] = []
        self._lock = threading.Lock()

    def append(self, t: float, value: Any) -> None:
        with self._lock:
            if self._t and t < self._t[-1]:            # 乱序样本按时间插入
                i = bisect.bisect_right(self._t, t)
                self._t.insert(i, t)
                self._v.insert(i, value)
            else:
                self._t.append(t)
                self._v.append(value)
            cut = bisect.bisect_left(self._t, self._t[-1] - self.retention_s)
            if cut:
                del self._t[:cut], self._v[:cut]

    def nearest(self, t: float, max_skew: float) -> Sample | None:
        """|样本时刻 − t| ≤ max_skew 的最近样本。"""
        with self._lock:
            if not self._t:
                return None
            i = bisect.bisect_left(self._t, t)
            best = None
            for j in (i - 1, i):
                if 0 <= j < len(self._t) and (best is None or abs(self._t[j] - t) < abs(self._t[best] - t)):
                    best = j
            if best is None or abs(self._t[best] - t) > max_skew:
                return None
            return Sample(self._t[best], self._v[best])

    def at_or_before(self, t: float, stale_s: float) -> Sample | None:
        """不晚于 t、且不早于 t − stale_s 的最新样本（用于 action：取当时已下发的目标）。"""
        with self._lock:
            i = bisect.bisect_right(self._t, t) - 1
            if i < 0 or t - self._t[i] > stale_s:
                return None
            return Sample(self._t[i], self._v[i])

    def latest_time(self) -> float | None:
        with self._lock:
            return self._t[-1] if self._t else None
