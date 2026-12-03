"""MC600 控制器模拟器：用于离线测试协议、探底脚本和上层节点。

不是真实控制器的精确模型。关键未知行为做成可配置项：
  busy_policy = "retarget" | "reject"         运动中收到新目标：直接改目标 / 回 0x01 拒收
  group_layout = "dll84" | "doc60" | "none"   0xF3 群组帧接受哪种数据区布局
  signal_level_repr = "u32" | "float"         参数 7 在固件中的存储表示
  strict_batch_axis = True                    批量查询要求轴号 0xFF（与 DLL 一致）
"""
from __future__ import annotations

import math
import struct
import time
from dataclasses import dataclass, field
from typing import Callable

from . import protocol as p


@dataclass
class SimAxis:
    pos: float = 0.0
    start: float = 0.0
    target: float = 0.0
    vel: float = 0.0
    t0: float = 0.0
    duration: float = 0.0

    def moving(self, now: float) -> bool:
        return now < self.t0 + self.duration

    def update(self, now: float) -> None:
        if self.duration <= 0 or now >= self.t0 + self.duration:
            self.pos = self.target
            return
        frac = (now - self.t0) / self.duration
        self.pos = self.start + (self.target - self.start) * frac

    def start_speed(self, vel: float, limit: float, now: float) -> None:
        """持续速度运动：模拟为以 |vel| 朝软限位方向运动（真机无终点）。"""
        self.start_move(limit, vel, now)

    def start_move(self, target: float, vel: float, now: float) -> None:
        self.update(now)
        self.start = self.pos
        self.target = target
        self.vel = abs(vel) if vel else 1.0
        self.t0 = now
        self.duration = abs(target - self.start) / self.vel

    def stop(self, now: float) -> None:
        self.update(now)
        self.start = self.target = self.pos
        self.duration = 0.0


DEFAULT_SIGNAL_LEVEL = 0x07   # 负限位/正限位/原点极性位（模拟一个非零的现场配置）


def _default_params() -> list[list[float]]:
    rows = []
    for _ in range(p.NUM_AXES):
        row = [0.0] * 16
        row[p.Para.MAN_DIST] = 0.1
        row[p.Para.HIGH_SPD] = 5.0
        row[p.Para.LOW_SPD] = 0.5
        row[p.Para.HOME_SPD] = 1.0
        row[p.Para.ACC] = 50.0
        row[p.Para.PULSE_EQUIV] = 0.0001
        row[p.Para.SIGNAL_LEVEL] = DEFAULT_SIGNAL_LEVEL
        row[p.Para.ENCODER_EQUIV] = 0.0001
        row[p.Para.SOFT_NEG_LIMIT] = -25.0
        row[p.Para.SOFT_POS_LIMIT] = 25.0
        rows.append(row)
    return rows


@dataclass
class MC600Sim:
    codec: str = "m4"                      # "m4" | "legacy"
    busy_policy: str = "retarget"          # "retarget" | "reject"
    group_layout: str = "dll84"            # "dll84" | "doc60" | "none"
    signal_level_repr: str = "u32"         # "u32" | "float"
    strict_batch_axis: bool = True
    _group_mask: int = 0
    clock: Callable[[], float] = time.monotonic
    axes: list[SimAxis] = field(default_factory=lambda: [SimAxis() for _ in range(p.NUM_AXES)])
    params: list[list[float]] = field(default_factory=_default_params)
    cpu_id: tuple[int, int, int] = (0x12345678, 0x9ABCDEF0, 0x0BADF00D)
    _rx: bytearray = field(default_factory=bytearray)
    log: list[str] = field(default_factory=list)

    # ------------------------------------------------------------ 字节流入口
    def feed(self, data: bytes) -> bytes:
        self._rx.extend(data)
        out = bytearray()
        while True:
            frame = self._take_frame()
            if frame is None:
                break
            out += frame
        return bytes(out)

    def _take_frame(self) -> bytes | None:
        while self._rx and self._rx[0] != 0xAA:
            del self._rx[0]
        if self.codec == "m4":
            if len(self._rx) < 8:
                return None
            if self._rx[1] != 0x55:
                del self._rx[0]
                return b""
            length = struct.unpack_from("<H", self._rx, 6)[0]
            total = 8 + length
            if len(self._rx) < total:
                return None
            frame = bytes(self._rx[:total])
            del self._rx[:total]
            zeroed = bytearray(frame)
            zeroed[2] = 0
            if sum(zeroed) & 0xFF != frame[2]:
                return p.build_response(frame[4], frame[5], 0x06)
            return self._handle(frame[4], frame[5], frame[8:], m4=True)
        # legacy
        if len(self._rx) < 4:
            return None
        length = self._rx[1]
        if (~length) & 0xFF != self._rx[3]:
            del self._rx[0]
            return b""
        total = 4 + length
        if len(self._rx) < total:
            return None
        frame = bytes(self._rx[:total])
        del self._rx[:total]
        data = bytearray(frame[4:])
        cs = data[0]
        data[0] = 0
        cmd = frame[5]
        if sum(data) & 0xFF != cs:
            return p.build_response(cmd, 0, 0x06)
        payload = frame[8:]
        sub = payload[0] if cmd in (p.Cmd.MANUAL, p.Cmd.SCOPE, p.Cmd.SINE, p.Cmd.SET_OUTPUT, p.Cmd.RESET_POS) and payload else 0
        return self._handle(cmd, sub, payload, m4=False)

    # ------------------------------------------------------------ 指令处理
    def _now(self) -> float:
        t = self.clock()
        for ax in self.axes:
            ax.update(t)
        return t

    def _resp(self, cmd: int, sub: int, status: int = 0, data: bytes = b"", *, m4: bool) -> bytes:
        return p.build_response(cmd, sub if m4 else 0, status, data)

    def _handle(self, cmd: int, sub: int, payload: bytes, *, m4: bool) -> bytes:
        now = self._now()
        try:
            if cmd == p.Cmd.QUERY:
                axis, idx = payload[0], payload[1]
                return self._resp(cmd, sub, 0, self._query(axis, idx), m4=m4)
            if cmd == p.Cmd.READ_PARA:
                axis, para = payload[0], payload[1]
                if axis >= p.NUM_AXES or para >= 16:
                    return self._resp(cmd, sub, 0x02, m4=m4)
                return self._resp(cmd, sub, 0, self._para_raw(axis, para), m4=m4)
            if cmd == p.Cmd.SET_PARA:
                if len(payload) != 8:          # DLL 与厂家抓包均为 8 字节（float 前 2 字节对齐填充）
                    return self._resp(cmd, sub, 0x02, m4=m4)
                axis, para = payload[0], payload[1]
                if axis >= p.NUM_AXES or para >= 16:
                    return self._resp(cmd, sub, 0x02, m4=m4)
                self._store_para_raw(axis, para, payload[4:8])
                return self._resp(cmd, sub, 0, m4=m4)
            if cmd == p.Cmd.SET_FUNCTION:
                axis, fun, en, _ = struct.unpack("<BBBB", payload)
                bit = {p.FunctionType.HARD_LIMIT: p.SIGNAL_LEVEL_HARD_LIMIT_BIT,
                       p.FunctionType.SOFT_LIMIT: p.SIGNAL_LEVEL_SOFT_LIMIT_BIT,
                       p.FunctionType.CLOSED_LOOP: p.SIGNAL_LEVEL_CLOSED_LOOP_BIT}.get(fun)
                if bit is None or axis >= p.NUM_AXES:
                    return self._resp(cmd, sub, 0x02, m4=m4)
                level = int(self.params[axis][p.Para.SIGNAL_LEVEL])
                self.params[axis][p.Para.SIGNAL_LEVEL] = level | bit if en else level & ~bit
                return self._resp(cmd, sub, 0, m4=m4)
            if cmd == p.Cmd.GCODE:
                return self._group(cmd, sub, payload, now, m4=m4)
            if cmd == p.Cmd.MANUAL:
                return self._manual(cmd, sub, payload, now, m4=m4)
            if cmd == p.Cmd.RESET_POS:
                rsub, axis, _, pos = struct.unpack("<BBHf", payload)
                if rsub not in (p.ResetPosSub.ABS, p.ResetPosSub.REL):
                    return self._resp(cmd, sub, 0x07, m4=m4)
                if rsub == p.ResetPosSub.REL:
                    pos += self.axes[axis].pos
                self.axes[axis].stop(now)
                self.axes[axis].pos = self.axes[axis].start = self.axes[axis].target = pos
                return self._resp(cmd, sub, 0, m4=m4)
            if cmd in (p.Cmd.SAVE_PARA, p.Cmd.SET_OUTPUT, p.Cmd.SET_ENCODER, p.Cmd.SCOPE, p.Cmd.SINE):
                return self._resp(cmd, sub, 0, m4=m4)
            return self._resp(cmd, sub, 0x03, m4=m4)
        except (IndexError, struct.error):
            return self._resp(cmd, sub, 0x02, m4=m4)

    # ------------------------------------------------------------ 参数存储（原始 4 字节语义）
    def _para_raw(self, axis: int, para: int) -> bytes:
        value = self.params[axis][para]
        if para in p.U32_PARAS and self.signal_level_repr == "u32":
            return struct.pack("<I", int(value))
        return struct.pack("<f", value)

    def _store_para_raw(self, axis: int, para: int, raw: bytes) -> None:
        if para in p.U32_PARAS and self.signal_level_repr == "u32":
            self.params[axis][para] = struct.unpack("<I", raw)[0]
        else:
            self.params[axis][para] = struct.unpack("<f", raw)[0]

    # ------------------------------------------------------------ 群组帧
    def _group(self, cmd: int, sub: int, payload: bytes, now: float, *, m4: bool) -> bytes:
        if self.group_layout == "dll84" and len(payload) == 84:
            code, mask, _idx, _mode = payload[:4]
            vals = struct.unpack("<6f6f6f", payload[4:76])
            pos, vel = vals[0:6], vals[6:12]
        elif self.group_layout == "doc60" and len(payload) == 60:
            code, mask = struct.unpack("<HH", payload[:4])
            vals = struct.unpack("<14f", payload[4:60])
            pos, vel = vals[0:4] + (0.0, 0.0), vals[4:8] + (0.0, 0.0)
        else:
            return self._resp(cmd, sub, 0x03, m4=m4)
        busy = any(self.axes[i].moving(now) for i in range(p.NUM_AXES) if mask & (1 << i))
        if busy and self.busy_policy == "reject":
            return self._resp(cmd, sub, 0x01, m4=m4)
        self._group_mask = mask
        for i in range(p.NUM_AXES):
            if not mask & (1 << i):
                continue
            ax = self.axes[i]
            lo, hi = self.params[i][p.Para.SOFT_NEG_LIMIT], self.params[i][p.Para.SOFT_POS_LIMIT]
            if code == p.GroupCode.SPEED:
                ax.start_speed(vel[i], hi if vel[i] >= 0 else lo, now)
                continue
            rel = code & 0x80
            target = (ax.pos + pos[i]) if rel else pos[i]
            ax.start_move(min(max(target, lo), hi), vel[i], now)
        return self._resp(cmd, sub, 0, m4=m4)

    def _manual(self, cmd: int, sub: int, payload: bytes, now: float, *, m4: bool) -> bytes:
        op, axis, _dir, _, pos, vel, _acc = struct.unpack("<BBbBfff", payload)
        if m4 and op != sub:
            return self._resp(cmd, sub, 0x05, m4=m4)
        if axis >= p.NUM_AXES:
            return self._resp(cmd, sub, 0x10, m4=m4)
        ax = self.axes[axis]
        if op in (p.ManualSub.ABS, p.ManualSub.REL):
            target = pos if op == p.ManualSub.ABS else ax.target + pos if ax.moving(now) else ax.pos + pos
            if ax.moving(now) and self.busy_policy == "reject":
                self.log.append(f"reject axis {axis} target {target:.4f}")
                return self._resp(cmd, sub, 0x01, m4=m4)
            lo, hi = self.params[axis][p.Para.SOFT_NEG_LIMIT], self.params[axis][p.Para.SOFT_POS_LIMIT]
            target = min(max(target, lo), hi)
            ax.start_move(target, vel, now)
            return self._resp(cmd, sub, 0, m4=m4)
        if op == p.ManualSub.CHANGE_VEL:
            if ax.moving(now) and vel:
                ax.start_move(ax.target, vel, now)
            return self._resp(cmd, sub, 0, m4=m4)
        if op in (p.ManualSub.SPD_MOVE, p.ManualSub.SPD_MOVE_NO_PARA):
            v = vel if op == p.ManualSub.SPD_MOVE else self.params[axis][p.Para.HIGH_SPD]
            lo, hi = self.params[axis][p.Para.SOFT_NEG_LIMIT], self.params[axis][p.Para.SOFT_POS_LIMIT]
            ax.start_speed(v, hi if v >= 0 else lo, now)
            self.log.append(f"speed-move axis {axis} sub 0x{op:02X}")
            return self._resp(cmd, sub, 0, m4=m4)
        if op in (p.ManualSub.ESTOP, p.ManualSub.SLOW_STOP, p.ManualSub.PAUSE, p.ManualSub.QUIT):
            ax.stop(now)
            return self._resp(cmd, sub, 0, m4=m4)
        if op == p.ManualSub.HOME:
            ax.start_move(0.0, vel or self.params[axis][p.Para.HOME_SPD], now)
            return self._resp(cmd, sub, 0, m4=m4)
        if op in (p.ManualSub.RESUME, p.ManualSub.CANCEL_HOME, p.ManualSub.MOVE_INNER_DIST,
                  p.ManualSub.REL_NO_PARA, p.ManualSub.ABS_NO_PARA):
            return self._resp(cmd, sub, 0, m4=m4)
        return self._resp(cmd, sub, 0x05, m4=m4)

    def _encoder(self, axis: int) -> int:
        equiv = self.params[axis][p.Para.ENCODER_EQUIV] or 1.0
        return int(round(self.axes[axis].pos / equiv))

    def _run_state(self, now: float) -> int:
        st = sum(p.RUN_BIT_RUNNING << (4 * i) for i, ax in enumerate(self.axes) if ax.moving(now))
        if any(self.axes[i].moving(now) for i in range(p.NUM_AXES) if self._group_mask & (1 << i)):
            st |= p.GROUP_RUNNING_BIT | p.GROUP_CONTROL_BIT
        return st

    def _query(self, axis: int, idx: int) -> bytes:
        now = self.clock()
        if idx >= 0x80 and idx < 0xE0 and self.strict_batch_axis and axis != p.ALL_AXES:
            raise IndexError("batch query requires axis 0xFF")
        if idx == p.Query.POS:
            return struct.pack("<f", self.axes[axis].pos)
        if idx == p.Query.SPD:
            return struct.pack("<f", self.axes[axis].vel if self.axes[axis].moving(now) else 0.0)
        if idx == p.Query.ENCODER:
            return struct.pack("<i", self._encoder(axis))
        if idx == p.Query.RUN_STATE:
            return struct.pack("<I", self._run_state(now))
        if idx in (p.Query.INPUT_LO, p.Query.INPUT_HI, p.Query.OUTPUT_LO, p.Query.OUTPUT_HI,
                   p.Query.INT_INPUT_LO, p.Query.INT_INPUT_HI, p.Query.HOME_STATE):
            return struct.pack("<I", 0)
        if idx == p.Query.ALL_POS:
            return struct.pack("<6f", *(ax.pos for ax in self.axes))
        if idx == p.Query.ALL_SPD:
            return struct.pack("<6f", *((ax.vel if ax.moving(now) else 0.0) for ax in self.axes))
        if idx == p.Query.ALL_ENCODER:
            return struct.pack("<6i", *(self._encoder(i) for i in range(p.NUM_AXES)))
        if idx in (p.Query.CPU_ID0, p.Query.CPU_ID1, p.Query.CPU_ID2):
            return struct.pack("<I", self.cpu_id[idx - p.Query.CPU_ID0])
        return struct.pack("<f", math.nan)
