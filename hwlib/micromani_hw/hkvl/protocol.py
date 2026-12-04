"""HKVL-36A 六维力传感器主动上传协议（hkvl_active_v1），移植自旧平台 HAL（hal/src/HkvlForceProtocol.cpp，已真机验证）。

帧：28 字节 = 帧头 0x53 0x54 + 6 × float32 小端（Fx Fy Fz N、Mx My Mz N·m）+ CRC-16/Modbus（覆盖前 26 字节，低字节在前）。
串口 1 Mbps，传感器上电即以 1 kHz 主动上传，无需下发指令。
分帧：帧头不对或 CRC 错就丢 1 字节重同步；非有限值的帧丢弃并计数（同旧平台统计项）。
去皮门槛（同旧平台 kMaxTare*）：静置窗口 ≥200 帧，各通道标准差 / 峰峰值不超限；去皮后残差均值不超限。
"""
from __future__ import annotations

import math
import struct
from dataclasses import dataclass, field

FRAME_SIZE = 28
HEADER = b"\x53\x54"
CHANNELS = ("Fx", "Fy", "Fz", "Mx", "My", "Mz")
TARE_MIN_SAMPLES = 200
TARE_MAX_SAMPLES = 1000
TARE_WINDOW_TIMEOUT_S = 2.0
TARE_MIN_SPAN_S = 0.100              # 200 帧 @1 kHz 约 199 ms；拒绝积压整批回放的窗口
MAX_TARE_STD = (0.05, 0.05, 0.05, 0.0025, 0.0025, 0.0025)
MAX_TARE_P2P = (0.30, 0.30, 0.30, 0.015, 0.015, 0.015)
MAX_TARE_RESIDUAL = (0.10, 0.10, 0.10, 0.005, 0.005, 0.005)
_VALUES = struct.Struct("<6f")


def crc16_modbus(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc


def encode_frame(values) -> bytes:
    """传感器侧编码（模拟器 / 测试用）。"""
    body = HEADER + _VALUES.pack(*values)
    return body + struct.pack("<H", crc16_modbus(body))


@dataclass
class ParserStats:
    valid_frames: int = 0
    crc_errors: int = 0
    non_finite_frames: int = 0
    resync_bytes: int = 0


@dataclass
class HkvlParser:
    stats: ParserStats = field(default_factory=ParserStats)
    _buf: bytearray = field(default_factory=bytearray)

    def feed(self, data: bytes) -> list[tuple[float, ...]]:
        buf = self._buf
        buf.extend(data)
        out: list[tuple[float, ...]] = []
        i = 0
        n = len(buf)
        while n - i >= 2:
            if buf[i] != 0x53 or buf[i + 1] != 0x54:
                j = buf.find(HEADER, i + 1)          # 一次跳到下一个可能的帧头（统计按丢弃字节数计）
                j = n - 1 if j < 0 else j
                self.stats.resync_bytes += j - i
                i = j
                continue
            if n - i < FRAME_SIZE:
                break
            frame = bytes(buf[i:i + FRAME_SIZE])
            if crc16_modbus(frame[:26]) != frame[26] | (frame[27] << 8):
                self.stats.crc_errors += 1
                self.stats.resync_bytes += 1
                i += 1
                continue
            i += FRAME_SIZE
            vals = _VALUES.unpack_from(frame, 2)
            if not all(math.isfinite(v) for v in vals):
                self.stats.non_finite_frames += 1
                continue
            self.stats.valid_frames += 1
            out.append(vals)
        del buf[:i]
        return out

    def reset(self) -> None:
        self._buf.clear()
        self.stats = ParserStats()


@dataclass
class SampleStats:
    count: int
    mean: list[float]
    std: list[float]
    p2p: list[float]


class Accumulator:
    """Welford 累积（静态偏置较大时平方差相减不丢微小振动，同旧平台）。"""

    def __init__(self) -> None:
        self.reset()

    def reset(self) -> None:
        self.n = 0
        self._mean = [0.0] * 6
        self._m2 = [0.0] * 6
        self._min = [0.0] * 6
        self._max = [0.0] * 6

    def add(self, values) -> None:
        if not all(math.isfinite(v) for v in values):
            raise ValueError("HKVL 样本必须是有限值")
        if self.n == 0:
            self._min, self._max = list(values), list(values)
        self.n += 1
        for k, v in enumerate(values):
            d = v - self._mean[k]
            self._mean[k] += d / self.n
            self._m2[k] += d * (v - self._mean[k])
            self._min[k] = min(self._min[k], v)
            self._max[k] = max(self._max[k], v)

    def stats(self) -> SampleStats:
        if self.n == 0:
            return SampleStats(0, [0.0] * 6, [0.0] * 6, [0.0] * 6)
        return SampleStats(self.n, list(self._mean), [math.sqrt(max(0.0, m / self.n)) for m in self._m2],
                           [hi - lo for hi, lo in zip(self._max, self._min)])


def stability_blocker(s: SampleStats) -> str:
    if s.count < TARE_MIN_SAMPLES:
        return f"静置窗口只有 {s.count} 帧（至少 {TARE_MIN_SAMPLES}）"
    for k, ch in enumerate(CHANNELS):
        if s.std[k] > MAX_TARE_STD[k]:
            return f"{ch} 标准差 {s.std[k]:.4g} 超过 {MAX_TARE_STD[k]:g}（传感器没静止？）"
        if s.p2p[k] > MAX_TARE_P2P[k]:
            return f"{ch} 峰峰值 {s.p2p[k]:.4g} 超过 {MAX_TARE_P2P[k]:g}（传感器没静止？）"
    return ""


def residual_blocker(s: SampleStats) -> str:
    b = stability_blocker(s)
    if b:
        return "去皮后" + b
    for k, ch in enumerate(CHANNELS):
        if abs(s.mean[k]) > MAX_TARE_RESIDUAL[k]:
            return f"去皮后 {ch} 残差 {abs(s.mean[k]):.4g} 超过 {MAX_TARE_RESIDUAL[k]:g}"
    return ""
