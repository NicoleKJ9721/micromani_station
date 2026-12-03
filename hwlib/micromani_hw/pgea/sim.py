"""PGEA 电爪模拟器（Modbus-RTU 从站）。

模拟要点：初始化过程、按速度运动到目标、遇到“物体宽度”时进入夹住状态并持续出力、
持续堵转时温度上升（用于测试过热保护）、系统失能后不响应运动。
"""
from __future__ import annotations

import struct
import time
from dataclasses import dataclass, field
from typing import Callable

from . import modbus
from .registers import Reg


@dataclass
class PGEASim:
    slave: int = 1
    clock: Callable[[], float] = time.monotonic
    object_width_permille: int | None = None   # 设定后，闭合到该位置即“夹住”
    full_speed_permille_per_s: float = 2000.0
    regs: dict[int, int] = field(default_factory=dict)
    _rx: bytearray = field(default_factory=bytearray)
    _pos: float = 1000.0
    _target: float = 1000.0
    _t_last: float = 0.0
    _init_done_at: float | None = None
    _temp: float = 30.0

    def __post_init__(self) -> None:
        defaults = {Reg.FORCE: 20, Reg.POSITION: 1000, Reg.SPEED: 50, Reg.INIT_STATE: 0,
                    Reg.GRIP_STATE: 0, Reg.ERROR: 0, Reg.SYSTEM_ENABLE: 1, Reg.DEVICE_ID: self.slave,
                    Reg.BAUD: 0, Reg.UNIT: 0, Reg.AUTO_INIT: 0, Reg.BUS_VOLTAGE: 240, Reg.IO_MODE: 0}
        for k, v in defaults.items():
            self.regs.setdefault(int(k), v)
        self._t_last = self.clock()

    # ------------------------------------------------------------ 物理更新
    def _update(self) -> None:
        now = self.clock()
        dt = max(0.0, now - self._t_last)
        self._t_last = now
        if self._init_done_at is not None:
            if now >= self._init_done_at:
                self.regs[Reg.INIT_STATE] = 1
                self._init_done_at = None
            else:
                self.regs[Reg.INIT_STATE] = 2
        enabled = self.regs[Reg.SYSTEM_ENABLE] == 1 and self.regs[Reg.IO_MODE] == 0
        stalled = False
        if self.regs[Reg.INIT_STATE] != 1:
            self.regs[Reg.GRIP_STATE] = 0xFFFF
        if enabled and self.regs[Reg.INIT_STATE] == 1:
            speed = self.full_speed_permille_per_s * self.regs[Reg.SPEED] / 100.0
            limit = self._target
            if self.object_width_permille is not None and self._target < self.object_width_permille <= self._pos + 1e-9:
                limit = float(self.object_width_permille)
            step = speed * dt
            if abs(limit - self._pos) <= step:
                self._pos = limit
            else:
                self._pos += step if limit > self._pos else -step
            at_limit = abs(self._pos - limit) < 1e-6
            if not at_limit:
                self.regs[Reg.GRIP_STATE] = 0
            elif limit != self._target:
                self.regs[Reg.GRIP_STATE] = 2
                stalled = True
            else:
                self.regs[Reg.GRIP_STATE] = 1
        # 温度：堵转出力时按力值升温，否则向 30 ℃ 回落
        force = self.regs[Reg.FORCE]
        if stalled:
            self._temp += dt * 0.5 * force / 20.0
        else:
            self._temp += (30.0 - self._temp) * min(1.0, dt * 0.05)
        if self._temp >= 90.0:
            self.regs[Reg.ERROR] = 4
        self.regs[Reg.POSITION_FB] = int(round(self._pos))
        self.regs[Reg.CURRENT_FB] = int(force * 3) if stalled else (40 if self.regs[Reg.GRIP_STATE] == 0 else 5)
        self.regs[Reg.MOTOR_TEMP] = int(round(self._temp))

    # ------------------------------------------------------------ 字节流
    def feed(self, data: bytes) -> bytes:
        self._rx.extend(data)
        out = bytearray()
        while len(self._rx) >= 8:
            func = self._rx[1]
            if func in (0x03, 0x06):
                n = 8
            elif func == 0x10:
                if len(self._rx) < 7:
                    break
                n = 9 + self._rx[6]
            else:
                del self._rx[0]
                continue
            if len(self._rx) < n:
                break
            frame = bytes(self._rx[:n])
            del self._rx[:n]
            if not modbus.check_crc(frame):
                continue          # 真实从站对 CRC 错误不回包
            if frame[0] != self.slave:
                continue
            out += self._handle(frame)
        return bytes(out)

    def _exc(self, func: int, code: int) -> bytes:
        return modbus.with_crc(bytes([self.slave, func | 0x80, code]))

    def _handle(self, frame: bytes) -> bytes:
        self._update()
        func = frame[1]
        addr = struct.unpack(">H", frame[2:4])[0]
        if func == 0x03:
            count = struct.unpack(">H", frame[4:6])[0]
            values = [self.regs.get(addr + i, 0) & 0xFFFF for i in range(count)]
            body = bytes([self.slave, 0x03, 2 * count]) + b"".join(struct.pack(">H", v) for v in values)
            return modbus.with_crc(body)
        if func == 0x06:
            value = struct.unpack(">H", frame[4:6])[0]
            self._write(addr, value)
            return frame
        if func == 0x10:
            count = struct.unpack(">H", frame[4:6])[0]
            values = struct.unpack(f">{count}H", frame[7:7 + 2 * count])
            for i, v in enumerate(values):
                self._write(addr + i, v)
            return modbus.with_crc(frame[:6])
        return self._exc(func, 1)

    def _write(self, addr: int, value: int) -> None:
        if addr == Reg.INIT:
            if value in (0x01, 0xA5) and self.regs[Reg.SYSTEM_ENABLE] == 1 and self.regs[Reg.IO_MODE] == 0:
                self._init_done_at = self.clock() + 0.3
                self.regs[Reg.INIT_STATE] = 2
                self._pos = self._target = 1000.0
            return
        if addr == Reg.POSITION:
            self.regs[addr] = min(value, 1000)
            if self.regs[Reg.SYSTEM_ENABLE] == 1 and self.regs[Reg.IO_MODE] == 0:
                self._target = float(self.regs[addr])
            return
        if addr == Reg.CLEAR_ERROR and value == 1:
            if self._temp < 80.0:
                self.regs[Reg.ERROR] = 0
            return
        if addr == Reg.BRAKE_STOP and value == 1:
            self._target = self._pos
            return
        self.regs[addr] = value
