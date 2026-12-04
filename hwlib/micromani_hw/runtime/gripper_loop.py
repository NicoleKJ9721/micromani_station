"""单个夹爪的驱动主循环（不依赖 ROS）。ROS 节点 pgea_node 只是它的薄壳。

一个周期（step）做的事，按顺序：
  1. 断使能抢占：有断使能请求就先锁存再发 0x050F=0（PGEAGripper.disable 先置锁存，通信失败也不再下发运动），
     丢弃待发指令。对应旧平台“无法响应断使能”的问题。
  2. 读状态：每周期读 0x0200–0x0205；温度每 temp_every 个周期读一次。
  3. 过热保护（对应旧平台“夹爪发烫”）：
       温度 ≥ derate_c   → DERATED：之后所有指令的力上限压到 derate_force_pct，并立即以当前目标重发一次；
       温度 ≥ release_c  → PROTECT：拒收指令，并按 overheat_action 处理——
                             "hold"（默认）：保护性保持（见下），不张开，避免微器件掉落（Round 5 评审）；
                             "open"：张开到 release_permille（最小力）；
       温度 < derate_c − hysteresis_c 才回到 NORMAL。阈值都低于夹爪本体 90 ℃ 报警。
       PROTECT 由 safety_supervisor 作为急停源联动双臂急停。
  4. 急停锁存跟随（ESTOP_LATCHED 上升沿）：保护性保持一次，锁存期间拒收指令。
     保护性保持：未初始化 → 不动；运动中 → 0x0502 停止（不用旧位置发目标，避免回退微动）；
                 夹住 → 在当前开口以最小力重发（消除堵转过盈、降电流）；其他 → 不动。
  5. 看门狗：遥操作激活且自上次指令以来超过 watchdog_s → 只置 watchdog_holding。
     夹爪本身就停在上一个目标，不需要发任何指令（边沿语义，无串口流量）。
  6. 执行排队的一次性调用（使能、初始化、清错等）。
  7. 发最新指令（队列深度 1；(开口, 力, 速度) 去重由 PGEAGripper.move_to 完成）。
"""
from __future__ import annotations

import enum
import threading
import time
from concurrent.futures import Future
from dataclasses import dataclass, field
from typing import Callable

from ..pgea.gripper import GripperDisabledError, GripperState, PGEAGripper
from ..pgea.registers import GripState

FAULT_OK = 0
FAULT_COMM = 1
GRIP_NOT_INITIALIZED_MSG = 255   # GripperState.msg 用 uint8；寄存器里是 0xFFFF


class Thermal(enum.IntEnum):
    NORMAL = 0
    DERATED = 1
    PROTECT = 2      # 过热保护：拒收指令（默认原地保持，可配置为张开）


@dataclass
class GripperCommand:
    opening_mm: float
    force_pct: int = 20
    speed_pct: int = 50


@dataclass
class GripperLoopConfig:
    temp_every: int = 5
    derate_c: float = 70.0
    release_c: float = 82.0
    hysteresis_c: float = 5.0
    derate_force_pct: int = 20
    min_force_pct: int = 20
    overheat_action: str = "hold"   # "hold" | "open"
    release_permille: int = 1000    # overheat_action == "open" 时张开到的位置
    hold_speed_pct: int = 20
    watchdog_s: float = 0.2
    max_consecutive_errors: int = 3


@dataclass
class GripperSnapshot:
    stamp: float
    online: bool
    initialized: bool
    enabled: bool
    disable_latched: bool
    watchdog_holding: bool
    opening_mm: float
    position_permille: int
    grip_state: int
    force_pct: int
    current_raw: int
    temperature_c: int | None
    error_code: int
    error_text: str
    thermal: Thermal
    fault_code: int
    fault_text: str
    loop_rate_hz: float
    stats: dict = field(default_factory=dict)


class GripperLoop:
    def __init__(self, gripper: PGEAGripper, config: GripperLoopConfig | None = None,
                 clock: Callable[[], float] = time.monotonic) -> None:
        self.g = gripper
        self.cfg = config or GripperLoopConfig()
        self.clock = clock
        self._lock = threading.Lock()
        self._pending: GripperCommand | None = None
        self._last_cmd: GripperCommand | None = None
        self._disable_req = threading.Event()
        self._teleop_active = False
        self._estop_latched = False
        self._estop_hold_done = False
        self._last_cmd_t = clock()
        self._commanded_since_hold = False
        self._holding = False
        self._thermal = Thermal.NORMAL
        self._temp: int | None = None
        self._state: GripperState | None = None
        self._cycle = 0
        self._errors = 0
        self._fault_code = FAULT_OK
        self._fault_text = ""
        self._prev_step_t: float | None = None
        self._rate = 0.0
        self._calls: list[tuple[Callable[[PGEAGripper], object], Future]] = []
        self.stats = {"commands_accepted": 0, "commands_superseded": 0, "commands_sent": 0,
                      "commands_refused": 0, "disables": 0, "thermal_derates": 0, "thermal_protects": 0,
                      "comm_errors": 0}

    # ------------------------------------------------------------ 任意线程可调用
    def submit(self, cmd: GripperCommand) -> bool:
        with self._lock:
            if self._estop_latched or self.g.disabled_latched or self._thermal == Thermal.PROTECT:
                self.stats["commands_refused"] += 1
                return False
            if self._pending is not None:
                self.stats["commands_superseded"] += 1
            self._pending = cmd
            self._last_cmd_t = self.clock()
            self.stats["commands_accepted"] += 1
            return True

    def manual_submit(self, cmd: GripperCommand) -> str:
        """网页手动开合（B-31）：遥操作 / 录制中夹爪归遥操作所有，拒绝；其余同 submit。返回空串 = 已接受。"""
        with self._lock:
            if self._teleop_active:
                return "遥操作 / 录制中，夹爪由手柄控制"
        return "" if self.submit(cmd) else "急停锁存、断使能或过热保护中，指令被拒"

    def request_disable(self) -> None:
        self._disable_req.set()

    def call_in_loop(self, fn: Callable[[PGEAGripper], object]) -> Future:
        fut: Future = Future()
        with self._lock:
            self._calls.append((fn, fut))
        return fut

    def set_teleop_active(self, active: bool) -> None:
        with self._lock:
            if active and not self._teleop_active:
                self._last_cmd_t = self.clock()
            self._teleop_active = active

    def set_estop_latched(self, latched: bool) -> None:
        with self._lock:
            if latched and not self._estop_latched:
                self._estop_hold_done = False
                self._pending = None
            self._estop_latched = latched

    # ------------------------------------------------------------ 串口线程
    def step(self) -> GripperSnapshot:
        now = self.clock()
        if self._prev_step_t is not None and now > self._prev_step_t:
            inst = 1.0 / (now - self._prev_step_t)
            self._rate = inst if self._rate == 0.0 else 0.8 * self._rate + 0.2 * inst
        self._prev_step_t = now

        if self._disable_req.is_set():
            self._disable_req.clear()
            self._drop_pending()
            self.stats["disables"] += 1
            self._guard(self.g.disable)             # 先锁存后发：通信失败也已锁存

        self._read_state()
        self._thermal_guard()
        self._estop_hold()
        self._watchdog(now)
        self._run_calls()

        cmd = self._take_pending()
        if cmd is not None:
            if self._disable_req.is_set() or self.g.disabled_latched or self._estop_latched \
                    or self._thermal == Thermal.PROTECT:
                self.stats["commands_refused"] += 1
            else:
                self._holding = False
                self._send(cmd)

        self._cycle += 1
        return self._snapshot(now)

    def run(self, period_s: float, stop: threading.Event, on_snapshot: Callable[[GripperSnapshot], None]) -> None:
        next_t = time.monotonic()
        while not stop.is_set():
            on_snapshot(self.step())
            next_t += period_s
            delay = next_t - time.monotonic()
            if delay > 0:
                stop.wait(delay)
            else:
                next_t = time.monotonic()

    # ------------------------------------------------------------ 内部
    def _drop_pending(self) -> None:
        with self._lock:
            self._pending = None

    def _take_pending(self) -> GripperCommand | None:
        with self._lock:
            cmd, self._pending = self._pending, None
            return cmd

    def _guard(self, fn, *args, **kwargs):
        try:
            out = fn(*args, **kwargs)
        except GripperDisabledError:
            self.stats["commands_refused"] += 1
            return None
        except Exception as exc:  # noqa: BLE001
            self._errors += 1
            self.stats["comm_errors"] += 1
            if self._errors >= self.cfg.max_consecutive_errors:
                self._fault_code, self._fault_text = FAULT_COMM, f"连续通信失败 {self._errors} 次：{exc}"
            return None
        if self._errors:
            self._errors = 0
            if self._fault_code == FAULT_COMM:
                self._fault_code, self._fault_text = FAULT_OK, ""
        return out

    def _read_state(self) -> None:
        with_temp = self._cycle % self.cfg.temp_every == 0
        st = self._guard(self.g.read_state, with_temperature=with_temp)
        if st is not None:
            self._state = st
            if st.temperature_raw is not None:
                self._temp = st.temperature_raw

    def _force_cap(self, force: int) -> int:
        force = max(self.cfg.min_force_pct, min(100, int(force)))
        if self._thermal == Thermal.DERATED:
            force = min(force, self.cfg.derate_force_pct)
        return force

    def _thermal_guard(self) -> None:
        if self._temp is None:
            return
        t = self._temp
        if t >= self.cfg.release_c and self._thermal != Thermal.PROTECT:
            self._thermal = Thermal.PROTECT
            self.stats["thermal_protects"] += 1
            self._drop_pending()
            if self.g.disabled_latched:
                pass
            elif self.cfg.overheat_action == "open":
                self._guard(self.g.move_to, self.cfg.release_permille, self.cfg.min_force_pct,
                            self.cfg.hold_speed_pct, force_resend=True)
            else:
                self._protective_hold()
        elif self.cfg.derate_c <= t < self.cfg.release_c and self._thermal == Thermal.NORMAL:
            self._thermal = Thermal.DERATED
            self.stats["thermal_derates"] += 1
            if self._last_cmd is not None and not self.g.disabled_latched:   # 立即以降低后的力重发当前目标
                self._send(self._last_cmd, force_resend=True)
        elif t < self.cfg.derate_c - self.cfg.hysteresis_c and self._thermal != Thermal.NORMAL:
            self._thermal = Thermal.NORMAL

    def _protective_hold(self) -> None:
        st = self._state
        if st is None or not st.initialized or self.g.disabled_latched:
            return
        if st.grip_state == GripState.MOVING:
            self._guard(self.g.stop)                    # 运动中：规划停止，不用旧位置发目标
        elif st.grip_state == GripState.GRASPED:
            self._guard(self.g.move_to, st.position_permille, self.cfg.min_force_pct,
                        self.cfg.hold_speed_pct, force_resend=True)

    def _estop_hold(self) -> None:
        with self._lock:
            need = self._estop_latched and not self._estop_hold_done
        if not need or self._state is None:
            return                                      # 还没读到状态：下周期再处理
        self._protective_hold()
        with self._lock:
            self._estop_hold_done = True

    def _watchdog(self, now: float) -> None:
        with self._lock:
            active, last = self._teleop_active, self._last_cmd_t
        if active and not self._holding and self._commanded_since_hold and now - last > self.cfg.watchdog_s:
            self._holding = True
            self._commanded_since_hold = False

    def _run_calls(self) -> None:
        with self._lock:
            calls, self._calls = self._calls, []
        for fn, fut in calls:
            try:
                fut.set_result(fn(self.g))
            except Exception as exc:  # noqa: BLE001
                fut.set_exception(exc)

    def _send(self, cmd: GripperCommand, *, force_resend: bool = False) -> None:
        sent = self._guard(self._move, cmd, force_resend)
        if sent is not None:
            self._last_cmd = cmd
            self._commanded_since_hold = True
            if sent:
                self.stats["commands_sent"] += 1

    def _move(self, cmd: GripperCommand, force_resend: bool) -> bool:
        permille = round(cmd.opening_mm / self.g.stroke_mm * 1000.0)
        return self.g.move_to(permille, self._force_cap(cmd.force_pct), cmd.speed_pct, force_resend=force_resend)

    def _snapshot(self, now: float) -> GripperSnapshot:
        st = self._state
        protect = "已张开" if self.cfg.overheat_action == "open" else "已原地最小力保持"
        thermal_text = {Thermal.DERATED: f"温度 {self._temp} ℃：已降力至 {self.cfg.derate_force_pct}%",
                        Thermal.PROTECT: f"温度 {self._temp} ℃：过热保护，{protect}并拒收指令，降温后自动恢复"
                        }.get(self._thermal, "")
        fault = "；".join(x for x in (self._fault_text, thermal_text) if x)
        last_force = self._force_cap(self._last_cmd.force_pct) if self._last_cmd else 0
        return GripperSnapshot(
            stamp=now,
            online=self._fault_code != FAULT_COMM and st is not None,
            initialized=bool(st and st.initialized),
            enabled=not self.g.disabled_latched,
            disable_latched=self.g.disabled_latched,
            watchdog_holding=self._holding,
            opening_mm=st.opening_mm if st else float("nan"),
            position_permille=st.position_permille if st else 0,
            grip_state=(GRIP_NOT_INITIALIZED_MSG if not st or not st.initialized else int(st.grip_state) & 0xFF),
            force_pct=last_force,
            current_raw=st.current_raw if st else 0,
            temperature_c=self._temp,
            error_code=st.error_code if st else 0,
            error_text=(st.error_text if st and st.error_code else ""),
            thermal=self._thermal,
            fault_code=self._fault_code,
            fault_text=fault,
            loop_rate_hz=round(self._rate, 2),
            stats=dict(self.stats),
        )
