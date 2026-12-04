"""单侧 HKVL 处理链（纯 Python，可测）：字节 → 帧 → 去皮 → 方向校准 → 一阶低通，外加去皮流程与统计。

同旧平台 HAL（HkvlForceDriver + ForceControlRuntime）：
  tared    = raw − tare_bias
  aligned  = tared × axis_sign                     （传感器坐标 → 语义方向，六轴各 ±1，待标定 B-20）
  filtered = 一阶 RC 低通(aligned)，截止 10 Hz     （界面 / 数据集用滤波值；力超限检查用未滤波值）
去皮（tare）两段式，样本驱动、不阻塞读线程：
  1) 稳定窗口 N 帧（200..1000，默认 200）：标准差 / 峰峰值过门槛才取均值作候选零点；
  2) 验证窗口 N 帧：用候选零点算残差，残差均值过门槛才提交；任一步失败保留旧零点。
  每段窗口须跨越 ≥100 ms 收包时间、2 s 内完成（拒绝积压的旧数据冒充静置窗口）。
"""
from __future__ import annotations

import math
import threading
from collections import deque
from dataclasses import dataclass

from micromani_hw.hkvl.protocol import (TARE_MAX_SAMPLES, TARE_MIN_SAMPLES, TARE_MIN_SPAN_S, TARE_WINDOW_TIMEOUT_S,
                                        Accumulator, HkvlParser, residual_blocker, stability_blocker)


@dataclass
class Sample:
    t: float                     # 收包时刻（主机单调时钟）
    raw: tuple[float, ...]
    tared: list[float]           # 已方向校准
    filtered: list[float]        # 已方向校准 + 低通


class TareJob:
    def __init__(self, samples: int, started: float) -> None:
        self.samples = samples
        self.phase = "stability"
        self.acc = Accumulator()
        self.first_t = self.last_t = None
        self.deadline = started + TARE_WINDOW_TIMEOUT_S
        self.candidate: list[float] | None = None
        self.done = threading.Event()
        self.ok = False
        self.message = ""
        self.before = self.after = None

    def finish(self, ok: bool, message: str) -> None:
        self.ok, self.message = ok, message
        self.done.set()


class HkvlSensor:
    def __init__(self, axis_sign=(1, 1, 1, 1, 1, 1), lowpass_cutoff_hz: float = 10.0) -> None:
        if len(axis_sign) != 6 or any(s not in (-1, 1) for s in axis_sign):
            raise ValueError("axis_sign 必须是 6 个 ±1")
        self.axis_sign = [float(s) for s in axis_sign]
        self.cutoff = float(lowpass_cutoff_hz)
        self.parser = HkvlParser()
        self.bias = [0.0] * 6
        self.filtered: list[float] | None = None
        self._prev_t: float | None = None
        self.latest: Sample | None = None
        self._lock = threading.Lock()
        self._rate: deque[float] = deque(maxlen=2048)
        self._first_t: float | None = None
        self.tare_job: TareJob | None = None
        self.last_tare: dict | None = None

    # ------------------------------------------------------------ 在线修改（B-31）
    def set_lowpass(self, cutoff_hz: float) -> None:
        if not 0.0 <= cutoff_hz <= 500.0:
            raise ValueError("低通截止须在 [0, 500] Hz")
        with self._lock:
            self.cutoff = float(cutoff_hz)

    def set_axis_sign(self, axis_sign) -> None:
        if len(axis_sign) != 6 or any(s not in (-1, 1) for s in axis_sign):
            raise ValueError("axis_sign 必须是 6 个 ±1")
        with self._lock:
            self.axis_sign = [float(s) for s in axis_sign]
            self.filtered = None                        # 方向变了：滤波状态从新值重新开始，避免慢慢翻转

    # ------------------------------------------------------------ 数据流
    def feed(self, data: bytes, t: float) -> list[Sample]:
        """一批收到的字节（同一收包时刻 t）。"""
        out = []
        with self._lock:
            for raw in self.parser.feed(data):
                if self._first_t is None:
                    self._first_t = t
                out.append(self._process(raw, t))
                self._rate.append(t)
            self._check_tare(t)
        return out

    def _process(self, raw: tuple[float, ...], t: float) -> Sample:
        job = self.tare_job
        if job is not None and job.phase != "done":
            if job.first_t is None:
                job.first_t = t
            job.last_t = t
            vals = raw if job.phase == "stability" else [r - c for r, c in zip(raw, job.candidate)]
            job.acc.add(vals)
        tared = [(r - b) * s for r, b, s in zip(raw, self.bias, self.axis_sign)]
        if self.filtered is None or self.cutoff <= 0 or self._prev_t is None:
            self.filtered = list(tared)
        else:
            dt = max(0.0, t - self._prev_t)
            if dt == 0.0:                               # 同一批里的多帧：按标称 1 kHz 间隔
                dt = 0.001
            rc = 1.0 / (2.0 * math.pi * self.cutoff)
            a = min(1.0, max(0.0, dt / (rc + dt)))
            self.filtered = [f + a * (x - f) for f, x in zip(self.filtered, tared)]
        self._prev_t = t
        s = Sample(t, raw, tared, list(self.filtered))
        self.latest = s
        return s

    def sample_hz(self, now: float, window: float = 0.5) -> float:
        with self._lock:
            n = sum(1 for x in self._rate if now - x <= window)
            first = self._first_t
        if first is None:
            return 0.0
        span = min(window, now - first + 0.001)        # 刚开始收数时窗口还没满
        return n / span if span > 0 else 0.0

    # ------------------------------------------------------------ 去皮
    def start_tare(self, samples: int, now: float) -> TareJob:
        samples = samples or TARE_MIN_SAMPLES
        if not TARE_MIN_SAMPLES <= samples <= TARE_MAX_SAMPLES:
            raise ValueError(f"去皮帧数须在 {TARE_MIN_SAMPLES}..{TARE_MAX_SAMPLES}")
        with self._lock:
            if self.tare_job is not None and not self.tare_job.done.is_set():
                raise RuntimeError("去皮正在进行")
            self.tare_job = TareJob(samples, now)
            return self.tare_job

    def cancel_tare(self, reason: str) -> None:
        with self._lock:
            job = self.tare_job
            if job is not None and not job.done.is_set():
                job.phase = "done"
                job.finish(False, reason)

    def check_timeout(self, now: float) -> None:
        with self._lock:
            self._check_tare(now)

    def _check_tare(self, now: float) -> None:
        job = self.tare_job
        if job is None or job.done.is_set():
            return
        if now > job.deadline:
            job.phase = "done"
            job.finish(False, f"去皮超时（{TARE_WINDOW_TIMEOUT_S:g} s 内没收满 {job.samples} 帧，传感器断流？）")
            return
        if job.acc.n < job.samples:
            return
        st = job.acc.stats()
        span = (job.last_t or 0.0) - (job.first_t or 0.0)
        if span < TARE_MIN_SPAN_S:
            job.phase = "done"
            job.finish(False, f"去皮窗口只跨 {span * 1000:.0f} ms（至少 {TARE_MIN_SPAN_S * 1000:.0f} ms，疑似积压数据）")
            return
        if job.phase == "stability":
            b = stability_blocker(st)
            if b:
                job.phase = "done"
                job.finish(False, b)
                return
            job.before, job.candidate = st, list(st.mean)
            job.phase, job.acc, job.first_t = "validation", Accumulator(), None
            job.deadline = now + TARE_WINDOW_TIMEOUT_S
            return
        b = residual_blocker(st)
        job.after = st
        job.phase = "done"
        if b:
            job.finish(False, b)
            return
        self.bias = job.candidate
        self.filtered, self._prev_t = None, None          # 换零点后滤波器从新值起步（同旧平台）
        self.last_tare = {"bias": list(self.bias), "std": job.before.std, "residual": st.mean}
        job.finish(True, "去皮完成：零点 " + ", ".join(f"{v:.4g}" for v in self.bias))
