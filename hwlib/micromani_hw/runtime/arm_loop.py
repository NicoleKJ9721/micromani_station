"""单臂驱动主循环（不依赖 ROS）。ROS 节点 mc600_node 只是它的薄壳。

一个周期（step）做的事，按顺序：
  1. 急停抢占：有急停请求就先对 6 轴逐一急停，丢弃待发目标，本周期不再发任何运动指令
     （包括本周期读状态期间才到达的目标——Round 4 评审指出的同周期重启竞态）。
     安全状态为 ESTOP_LATCHED 时（set_estop_latched），驱动拒收目标、不发运动指令；锁存真源仍是 safety_supervisor。
     另外，任何急停请求之后 estop_gate_s 秒内本地同样拒收目标，且这段时间里迟到的非锁存安全状态不能提前打开闸门
     （Round 5 评审：DDS 不保证急停服务与 /safety/status 话题的先后顺序）。
  2. 读状态：每周期读 ALL_POS + ALL_ENCODER；RUN_STATE 与 INPUT_LO 每 slow_every 个周期读一次。
  3. 看门狗：遥操作激活时，超过 watchdog_s 没收到新目标 → 对正在运动或自上次停止后下发过目标的轴
     缓停一次并保持（边沿触发：没有需要停的轴就什么都不发，保持期间不重复发）。
     驱动层不锁存急停；锁存只归 safety_supervisor（Round 3 约定）。
  4. 执行排队的一次性调用（服务请求：闭环开关、回零等），同样在急停之后。
  5. 发目标：目标槽只保留最新一帧（队列深度 1）；发之前、以及逐轴发送的每两轴之间都检查急停标志。
     只下发相对上次已发目标确有变化的轴（去重），绝对目标。

串口访问全部发生在调用 step() 的那一个线程里；submit / request_estop 等可在任意线程调用。
"""
from __future__ import annotations

import math
import threading
import time
from concurrent.futures import Future
from dataclasses import dataclass, field, replace
from typing import Callable, Sequence

from ..mc600 import protocol as p
from ..mc600.client import AxisState, MC600Client

FAULT_OK = 0
FAULT_COMM = 1          # 连续通信失败
FAULT_ESTOP_PARTIAL = 2  # 急停时有轴失败


@dataclass
class Target:
    seq: int
    position: Sequence[float]                 # 6 轴，控制器单位，物理轴序；未选中的轴忽略
    axis_mask: int = 0x3F
    max_velocity: Sequence[float] | None = None  # 0 或 None = 默认速度


@dataclass
class ArmLoopConfig:
    default_velocity: tuple[float, ...] = (1.0,) * p.NUM_AXES
    encoder_equiv: tuple[float | None, ...] = (None,) * p.NUM_AXES   # 控制器单位 / 编码器计数
    pulse_equiv: tuple[float | None, ...] = (None,) * p.NUM_AXES     # 控制器单位 / 指令脉冲（PULSE_EQUIV 参数）
    stop_acc: tuple[float | None, ...] = (None,) * p.NUM_AXES        # 缓停减速度（控制器 ACC 参数）；None = 发 0，交给控制器
    slow_every: int = 5
    watchdog_s: float = 0.2
    max_consecutive_errors: int = 3
    send_mode: str = "per_axis"               # "per_axis" | "group"（群组帧布局经探底确认后再开）
    group_layout: str = p.GROUP_LAYOUT_DLL84
    dedupe_eps: float = 1e-9
    estop_gate_s: float = 0.5                 # 急停请求后本地拒收目标的时间


@dataclass
class ArmSnapshot:
    stamp: float
    online: bool
    cmd_pos: list[float]
    cmd_pulses: list[float]
    enc_pos: list[float]
    encoder_raw: list[int]
    following_error: list[float]
    axis_running: list[bool]
    group_running: bool
    run_state_raw: int
    inputs_raw: int
    fault_code: int
    fault_text: str
    loop_rate_hz: float
    watchdog_holding: bool
    last_seq: int
    stats: dict = field(default_factory=dict)


class ArmLoop:
    def __init__(self, client: MC600Client, config: ArmLoopConfig | None = None,
                 clock: Callable[[], float] = time.monotonic) -> None:
        self.c = client
        self.cfg = config or ArmLoopConfig()
        self.clock = clock
        self._lock = threading.Lock()
        self._pending: Target | None = None
        self._accepted_seq = -1
        self._estop_req = threading.Event()
        self._slow_stop_req = threading.Event()
        self._teleop_active = False
        self._estop_latched = False
        self._manual_allowed = False
        self._gate_until = float("-inf")
        self._last_target_t = clock()
        self._holding = False
        self._last_sent: list[float | None] = [None] * p.NUM_AXES
        self._cycle = 0
        self._errors = 0
        self._fault_code = FAULT_OK
        self._fault_text = ""
        self._prev_step_t: float | None = None
        self._rate = 0.0
        self._state = AxisState()
        self._inputs = 0
        self._calls: list[tuple[Callable[[MC600Client], object], Future]] = []
        self.stats = {"targets_accepted": 0, "targets_stale": 0, "targets_superseded": 0, "axis_commands": 0,
                      "rejected_by_controller": 0, "estops": 0, "watchdog_trips": 0, "comm_errors": 0,
                      "targets_while_latched": 0, "targets_dropped_after_stop": 0, "manual_moves": 0, "homes": 0}

    # ------------------------------------------------------------ 任意线程可调用
    def submit(self, target: Target) -> bool:
        """放入最新目标槽。seq 不大于已接受值的帧丢弃；未发出的旧帧被覆盖。"""
        with self._lock:
            if self._gate_closed(self.clock()):
                self.stats["targets_while_latched"] += 1
                return False
            if target.seq <= self._accepted_seq:
                self.stats["targets_stale"] += 1
                return False
            if self._pending is not None:
                self.stats["targets_superseded"] += 1
            self._accepted_seq = target.seq
            self._pending = target
            self._last_target_t = self.clock()
            self.stats["targets_accepted"] += 1
            return True

    def request_estop(self) -> None:
        with self._lock:
            self._gate_until = self.clock() + self.cfg.estop_gate_s
            self._pending = None
        self._estop_req.set()

    def _gate_closed(self, now: float) -> bool:
        return self._estop_latched or now < self._gate_until

    def request_slow_stop(self) -> None:
        self._slow_stop_req.set()

    def call_in_loop(self, fn: Callable[[MC600Client], object]) -> Future:
        """把需要串口的一次性操作交给循环线程执行，返回 Future（服务回调里等待结果）。"""
        fut: Future = Future()
        with self._lock:
            self._calls.append((fn, fut))
        return fut

    def set_estop_latched(self, latched: bool) -> None:
        """跟随 safety_supervisor 的 ESTOP_LATCHED：锁存期间拒收目标并清空待发目标。

        上升沿自己也发一次硬急停（Round 7 评审）：即使监督节点的急停服务调用丢失，
        /safety/status 话题这一路也能独立让控制器停下。与服务调用重复时只是多发一轮 0x80，无副作用。
        """
        with self._lock:
            rising = latched and not self._estop_latched
            self._estop_latched = latched
            if latched:
                self._pending = None
            if rising:
                self._gate_until = max(self._gate_until, self.clock() + self.cfg.estop_gate_s)
        if rising:
            self._estop_req.set()

    def set_teleop_active(self, active: bool) -> None:
        with self._lock:
            if active and not self._teleop_active:
                self._last_target_t = self.clock()   # 刚进入遥操作时不立即触发看门狗
            self._teleop_active = active

    # ------------------------------------------------------------ 手动操作（B-30）
    def set_manual_allowed(self, allowed: bool) -> None:
        """跟随 safety_supervisor：只有 ARMED 才允许手动点动 / 回零（遥操作、录制、急停锁存都不行）。"""
        with self._lock:
            self._manual_allowed = allowed

    def _manual_block(self) -> str:
        with self._lock:
            if self._teleop_active:
                return "遥操作 / 录制中，手动操作被拒"
            if self._gate_closed(self.clock()):
                return "急停锁存或刚急停，手动操作被拒"
            if not self._manual_allowed:
                return "只在 ARMED（备战）状态允许手动操作"
        return ""

    def manual_move(self, position: Sequence[float], axis_mask: int, velocity: Sequence[float]) -> Future:
        """绝对移动指定物理轴（控制器单位）。调用前的状态检查在这里做一次，循环线程里执行前再查一次。"""
        return self._manual_call(lambda c: self._do_manual_move(c, position, axis_mask, velocity))

    def home(self, axis_mask: int) -> Future:
        """控制器回零（0xA1），速度取控制器 HOME_SPD 参数（读不到或 ≤0 则拒绝）。"""
        return self._manual_call(lambda c: self._do_home(c, axis_mask))

    def _manual_call(self, fn: Callable[[MC600Client], object]) -> Future:
        bad = self._manual_block()
        if bad:
            fut: Future = Future()
            fut.set_exception(PermissionError(bad))
            return fut

        def guarded(c: MC600Client):
            bad2 = self._manual_block()            # 排队期间状态可能变了
            if bad2:
                raise PermissionError(bad2)
            return fn(c)
        return self.call_in_loop(guarded)

    def _do_manual_move(self, c: MC600Client, position, axis_mask: int, velocity) -> str:
        done = []
        for a in range(p.NUM_AXES):
            if not axis_mask & (1 << a):
                continue
            v = float(velocity[a]) if velocity[a] > 0 else float(self.cfg.default_velocity[a])
            resp = c.move_abs(a, float(position[a]), v, check=False)
            self._last_sent[a] = None                # 手动移动后，下一个遥操作目标该轴必须重发
            if not resp.ok:
                self.stats["rejected_by_controller"] += 1
                raise RuntimeError(f"{p.AXIS_NAMES[a]} 轴被控制器拒收（状态码 0x{resp.status:02X}）")
            done.append(f"{p.AXIS_NAMES[a]}→{float(position[a]):.4f}")
        self.stats["manual_moves"] += 1
        return "，".join(done)

    def _do_home(self, c: MC600Client, axis_mask: int) -> str:
        speeds = {}
        for a in range(p.NUM_AXES):
            if axis_mask & (1 << a):
                v = c.read_para(a, p.Para.HOME_SPD)
                if not v > 0:
                    raise RuntimeError(f"{p.AXIS_NAMES[a]} 轴 HOME_SPD 参数为 {v}，不回零")
                speeds[a] = v
        for a, v in speeds.items():
            c.home(a, v)
            self._last_sent[a] = None
        self.stats["homes"] += 1
        return "回零已下发：" + "，".join(f"{p.AXIS_NAMES[a]}（{v:g}/s）" for a, v in speeds.items())

    def probe(self) -> Future:
        """只读：全部轴参数 + 输入口原始值（同 tools/mc600_probe.py 的只读部分）。遥操作中拒绝（会占串口约百次事务）。"""
        with self._lock:
            if self._teleop_active:
                fut: Future = Future()
                fut.set_exception(PermissionError("遥操作 / 录制中不读参数（会拖慢控制循环）"))
                return fut
        return self.call_in_loop(_probe_params)

    # ------------------------------------------------------------ 控制器参数写入（B-31）
    def write_params(self, writes: Sequence[tuple[int, str, float]], save_rom: bool = False,
                     expert: bool = False) -> Future:
        """写 MC600 轴参数并回读校验。遥操作 / 急停锁存期间拒绝；目标轴运动中拒绝。
        writes：(物理轴, 参数名, 值)。当量 / 信号电平 / 模拟量属“专家”参数（改了会改变单位或限位极性），须 expert=True。
        save_rom=True 且全部校验通过才写 ROM（0xFE），否则断电恢复。"""
        bad = self._param_block()
        try:
            plan = [(int(a), p.Para[name], float(v)) for a, name, v in writes]
        except KeyError as exc:
            bad = bad or f"未知参数 {exc}"
            plan = []
        except (TypeError, ValueError) as exc:
            bad = bad or f"参数值无效：{exc}"
            plan = []
        for a, para, v in plan:
            if not math.isfinite(v):                                     # R-05：NaN / Inf 不下发
                bad = bad or f"{para.name} 值 {v} 不是有限数"
            elif para in POSITIVE_PARAS and v <= 0:                      # 速度 / 加速度 / 当量须 > 0
                bad = bad or f"{para.name} 须大于 0（{v}）"
            elif not 0 <= a < p.NUM_AXES:
                bad = bad or f"物理轴 {a} 不存在"
            elif para in EXPERT_PARAS and not expert:
                bad = bad or f"{para.name} 是专家参数（会改变单位 / 限位极性），需要 expert"
            elif para not in SAFE_PARAS and para not in EXPERT_PARAS:
                bad = bad or f"{para.name} 不允许写"
            elif para == p.Para.SIGNAL_LEVEL and (not float(v).is_integer() or not 0 <= v <= 0xFFFF):
                bad = bad or "SIGNAL_LEVEL 须为 0–65535 的整数位掩码"
        if not plan:
            bad = bad or "没有要写的参数"
        if bad:
            fut: Future = Future()
            fut.set_exception(PermissionError(bad) if "遥操作" in bad or "急停" in bad else ValueError(bad))
            return fut
        def guarded(c: MC600Client) -> dict:
            bad2 = self._param_block()                                   # R-05：排队期间可能进了遥操作 / 急停
            if bad2:
                raise PermissionError(bad2)
            return self._do_write_params(c, plan, save_rom)
        return self.call_in_loop(guarded)

    def _param_block(self) -> str:
        with self._lock:
            if self._teleop_active:
                return "遥操作 / 录制中不写参数"
            if self._gate_closed(self.clock()):
                return "急停锁存或刚急停，不写参数"
        return ""

    def _do_write_params(self, c: MC600Client, plan, save_rom: bool) -> dict:
        moving = sorted({a for a, _, _ in plan if self._state.axis_running(a)})
        if moving:
            raise RuntimeError(f"物理轴 {moving} 正在运动，不写参数")
        results, ok_all = [], True
        for a, para, v in plan:
            try:
                if para == p.Para.SIGNAL_LEVEL:
                    _old, rep = c.read_signal_level(a)
                    c.write_signal_level(a, int(v), rep)
                    back = float(c.read_signal_level(a)[0])
                else:
                    c.set_para(a, para, v)
                    back = c.read_para(a, para)
                ok = abs(back - v) <= 1e-4 * max(1.0, abs(v))       # 控制器存 float32
            except Exception as exc:  # noqa: BLE001
                back, ok = None, False
                results.append({"axis": a, "param": para.name, "value": v, "readback": None, "ok": False,
                                "error": str(exc)})
                ok_all = False
                continue
            ok_all = ok_all and ok
            results.append({"axis": a, "param": para.name, "value": v, "readback": back, "ok": ok})
            if ok and para in CACHED_PARAS:                              # R-05：换算缓存跟着控制器参数走
                field_name = CACHED_PARAS[para]
                cached = list(getattr(self.cfg, field_name))
                cached[a] = float(back)
                self.cfg = replace(self.cfg, **{field_name: tuple(cached)})
        saved = False
        if save_rom and ok_all:
            c.save_params()
            saved = True
        self.stats["param_writes"] = self.stats.get("param_writes", 0) + 1
        return {"results": results, "all_ok": ok_all, "saved_rom": saved}

    # ------------------------------------------------------------ 串口线程
    def step(self) -> ArmSnapshot:
        now = self.clock()
        if self._prev_step_t is not None and now > self._prev_step_t:
            inst = 1.0 / (now - self._prev_step_t)
            self._rate = inst if self._rate == 0.0 else 0.8 * self._rate + 0.2 * inst
        self._prev_step_t = now

        stopped_this_step = False
        if self._take_estop():
            self._do_estop()
            stopped_this_step = True
        elif self._slow_stop_req.is_set():
            self._slow_stop_req.clear()
            self._drop_pending()
            self._slow_stop_axes(range(p.NUM_AXES))
            stopped_this_step = True

        self._read_state()
        self._watchdog(now)
        self._run_calls()

        if self._take_estop(peek=True):
            self._do_estop()
        elif stopped_this_step or self._gate_closed(now):
            if self._take_pending() is not None:       # 本周期刚停过 / 锁存中：在途目标一律丢弃
                self.stats["targets_dropped_after_stop"] += 1
        else:
            tgt = self._take_pending()
            if tgt is not None:
                self._holding = False
                self._send(tgt)

        self._cycle += 1
        return self._snapshot(now)

    def run(self, period_s: float, stop: threading.Event, on_snapshot: Callable[[ArmSnapshot], None]) -> None:
        """按固定周期循环，直到 stop 被置位。"""
        next_t = time.monotonic()
        while not stop.is_set():
            on_snapshot(self.step())
            next_t += period_s
            delay = next_t - time.monotonic()
            if delay > 0:
                stop.wait(delay)
            else:
                next_t = time.monotonic()     # 落后时不追赶，避免连发

    # ------------------------------------------------------------ 内部
    def _take_estop(self, peek: bool = False) -> bool:
        if not self._estop_req.is_set():
            return False
        if not peek:
            self._estop_req.clear()
        return True

    def _do_estop(self) -> None:
        self._estop_req.clear()
        self._drop_pending()
        self.stats["estops"] += 1
        errors = self.c.estop_all()
        self._last_sent = [None] * p.NUM_AXES
        if errors:
            self._fault_code, self._fault_text = FAULT_ESTOP_PARTIAL, "急停部分失败：" + "；".join(errors)

    def _run_calls(self) -> None:
        with self._lock:
            calls, self._calls = self._calls, []
        for fn, fut in calls:
            if self._estop_req.is_set():
                fut.set_exception(RuntimeError("急停请求优先，调用已取消"))
                continue
            try:
                fut.set_result(fn(self.c))
            except Exception as exc:  # noqa: BLE001
                fut.set_exception(exc)

    def _drop_pending(self) -> None:
        with self._lock:
            self._pending = None

    def _take_pending(self) -> Target | None:
        with self._lock:
            tgt, self._pending = self._pending, None
            return tgt

    def _guard(self, fn, *args, **kwargs):
        try:
            out = fn(*args, **kwargs)
        except Exception as exc:  # noqa: BLE001 —— 通信失败只计数，不让循环退出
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
        pos = self._guard(self.c.read_positions)
        if pos is not None:
            self._state.cmd_pos = pos
        enc = self._guard(self.c.read_encoders)
        if enc is not None:
            self._state.encoder = enc
        if self._cycle % self.cfg.slow_every == 0:
            rs = self._guard(self.c.read_run_state)
            if rs is not None:
                self._state.run_state = rs
            ins = self._guard(self.c.read_inputs)
            if ins is not None:
                self._inputs = ins

    def _watchdog(self, now: float) -> None:
        with self._lock:
            active, last = self._teleop_active, self._last_target_t
        if not active or self._holding or now - last <= self.cfg.watchdog_s:
            return
        axes = [a for a in range(p.NUM_AXES) if self._state.axis_running(a) or self._last_sent[a] is not None]
        if not axes:
            return                                  # 没动过：不发任何指令，也不标记保持
        self._holding = True
        self.stats["watchdog_trips"] += 1
        self._drop_pending()
        self._slow_stop_axes(axes)

    def _slow_stop_axes(self, axes) -> None:
        for a in axes:
            self._guard(self.c.slow_stop, a, float(self.cfg.stop_acc[a] or 0.0))
        self._last_sent = [None] * p.NUM_AXES      # 停下后实际位置未知，下一目标全部重发

    def _velocity(self, tgt: Target, axis: int) -> float:
        if tgt.max_velocity is not None and tgt.max_velocity[axis] > 0:
            return float(tgt.max_velocity[axis])
        return float(self.cfg.default_velocity[axis])

    def _changed_axes(self, tgt: Target) -> list[int]:
        out = []
        for a in range(p.NUM_AXES):
            if not tgt.axis_mask & (1 << a):
                continue
            last = self._last_sent[a]
            if last is None or abs(float(tgt.position[a]) - last) > self.cfg.dedupe_eps:
                out.append(a)
        return out

    def _send(self, tgt: Target) -> None:
        axes = self._changed_axes(tgt)
        if not axes:
            return
        if self.cfg.send_mode == "group":
            mask = sum(1 << a for a in axes)
            pos = [float(tgt.position[a]) if mask & (1 << a) else 0.0 for a in range(p.NUM_AXES)]
            vel = [self._velocity(tgt, a) for a in range(p.NUM_AXES)]
            resp = self._guard(self.c.group_move, p.GroupCode.ABS_PTP, mask, pos, vel, [0.0] * p.NUM_AXES,
                               layout=self.cfg.group_layout, check=False)
            self.stats["axis_commands"] += 1
            self._record(resp, axes, tgt)
            return
        for a in axes:
            if self._estop_req.is_set():                # 逐轴之间也让急停抢占（最坏延迟约一帧）
                self._do_estop()
                return
            resp = self._guard(self.c.move_abs, a, float(tgt.position[a]), self._velocity(tgt, a), check=False)
            self.stats["axis_commands"] += 1
            self._record(resp, [a], tgt)

    def _record(self, resp, axes, tgt: Target) -> None:
        if resp is None:
            return
        if resp.ok:
            for a in axes:
                self._last_sent[a] = float(tgt.position[a])
        else:
            self.stats["rejected_by_controller"] += 1   # 未记录为已发，下一个目标会重试该轴

    def _snapshot(self, now: float) -> ArmSnapshot:
        enc_pos = [c * e if e else math.nan for c, e in zip(self._state.encoder, self.cfg.encoder_equiv)]
        return ArmSnapshot(
            stamp=now,
            online=self._fault_code != FAULT_COMM,
            cmd_pos=list(self._state.cmd_pos),
            cmd_pulses=[c / e if e else math.nan for c, e in zip(self._state.cmd_pos, self.cfg.pulse_equiv)],
            enc_pos=enc_pos,
            encoder_raw=list(self._state.encoder),
            following_error=[e - c for e, c in zip(enc_pos, self._state.cmd_pos)],
            axis_running=[self._state.axis_running(a) for a in range(p.NUM_AXES)],
            group_running=self._state.group_running,
            run_state_raw=self._state.run_state,
            inputs_raw=self._inputs,
            fault_code=self._fault_code,
            fault_text=self._fault_text,
            loop_rate_hz=round(self._rate, 2),
            watchdog_holding=self._holding,
            last_seq=self._accepted_seq,
            stats=dict(self.stats),
        )


def _probe_params(c: MC600Client) -> dict:
    axes = {}
    for a, name in enumerate(p.AXIS_NAMES):
        row = {}
        for para in p.Para:
            if para == p.Para.RESERVED:
                continue
            try:
                row[para.name] = c.read_para_u32(a, para) if para == p.Para.SIGNAL_LEVEL else round(c.read_para(a, para), 6)
            except Exception as exc:  # noqa: BLE001
                row[para.name] = f"读取失败：{exc}"
        axes[name] = row
    out: dict = {"axes": axes}
    try:
        out["inputs_raw"] = c.read_inputs()
    except Exception as exc:  # noqa: BLE001
        out["inputs_raw"] = f"读取失败：{exc}"
    return out


SAFE_PARAS = frozenset({p.Para.MAN_DIST, p.Para.HIGH_SPD, p.Para.LOW_SPD, p.Para.HOME_SPD, p.Para.ACC,
                        p.Para.BACKLASH, p.Para.COMP_SPEED, p.Para.COMP_ZERO, p.Para.SOFT_NEG_LIMIT,
                        p.Para.SOFT_POS_LIMIT})
EXPERT_PARAS = frozenset({p.Para.PULSE_EQUIV, p.Para.ENCODER_EQUIV, p.Para.SIGNAL_LEVEL, p.Para.ANALOG_EN,
                          p.Para.ANALOG_ZERO})
POSITIVE_PARAS = frozenset({p.Para.HIGH_SPD, p.Para.LOW_SPD, p.Para.HOME_SPD, p.Para.ACC, p.Para.COMP_SPEED,
                            p.Para.PULSE_EQUIV, p.Para.ENCODER_EQUIV})
CACHED_PARAS = {p.Para.ENCODER_EQUIV: "encoder_equiv", p.Para.PULSE_EQUIV: "pulse_equiv", p.Para.ACC: "stop_acc"}
