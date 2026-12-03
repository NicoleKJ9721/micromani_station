"""安全监督状态机（不依赖 ROS）。ROS 节点 safety_supervisor_node 只是它的薄壳。

状态（与 micromani_msgs/SafetyStatus 常量一致）：
    OFFLINE ──必需设备全部在线──▶ READY ──arm──▶ ARMED ──start_teleop──▶ TELEOP ──start_recording──▶ RECORDING
       ▲                         │  ▲            │  ▲                    │  ▲                          │
       └──任一必需设备掉线───────┘  └──disarm────┘  └──stop_teleop───────┘  └──stop_recording──────────┘
    任意状态 ──急停源──▶ ESTOP_LATCHED ──ack（满足条件）──▶ READY（设备不全则 OFFLINE）

急停源（Round 6 评审的三条边界都已体现）：
  · 外部急停（界面按钮、PICO 组合键、命令行）：任何状态都锁存。
  · 必需设备心跳超时 / online=false：只在激活态（ARMED / TELEOP / RECORDING）锁存；
    READY 下掉线只平顺退回 OFFLINE，避免日常开关电源刷出锁存。
  · 跟随误差超限：只在激活态判定（碰撞急停后误差会静态保持，若在 READY / ACK 前判定会死锁无法解锁）；
    连续 following_error_ticks 个心跳超限才算（指令位置与编码器不是同一时刻读的，单帧会有抖动）。
  · 夹爪过热保护（THERMAL_PROTECT）：只在激活态锁存；READY 下只列入 active_faults。
ACK 条件：锁存已满 min_latch_dwell_s、所有在线的轴都已停稳、没有夹爪处于过热保护。不检查跟随误差
（否则碰撞后的静态误差会让系统永远解不了锁）；跟随误差改在 arm 时拦截，回到 READY 后先处理再备战。

进入 ESTOP_LATCHED 时返回 Effects.estop_arms：节点必须**先发布**锁存状态，再调用这些臂的急停服务。
夹爪不需要单独调用：驱动在 ESTOP_LATCHED 上升沿自行保护性保持。
"""
from __future__ import annotations

import enum
import math
import time
from dataclasses import dataclass, field
from typing import Callable

THERMAL_PROTECT = 2


class State(enum.IntEnum):
    OFFLINE = 0
    READY = 1
    ARMED = 2
    TELEOP = 3
    RECORDING = 4
    ESTOP_LATCHED = 5


ACTIVE = (State.ARMED, State.TELEOP, State.RECORDING)


@dataclass
class ArmStatus:
    stamp: float                         # 收到时刻（监督节点的单调时钟）
    online: bool
    following_error: list[float]         # NaN = 编码器当量未知，不判定
    axis_running: list[bool]


@dataclass
class GripperStatus:
    stamp: float
    online: bool
    thermal_state: int


@dataclass
class SafetyConfig:
    arms: tuple[str, ...] = ("hw_left", "hw_right")
    grippers: tuple[str, ...] = ("hw_left", "hw_right")
    heartbeat_timeout_s: float = 0.5
    # 控制器单位（直线 mm / 旋转 deg）。默认值偏保守的占位，真机按机械精度与编码器噪声标定（B-16 待办）
    following_error_limit: tuple[float, ...] = (0.1, 0.1, 0.1, 1.0, 1.0, 1.0)
    following_error_ticks: int = 3       # 连续超限的状态帧数
    min_latch_dwell_s: float = 0.5       # 与驱动 estop_gate_s 对齐：锁存未满此时间不接受 ACK


@dataclass
class Effects:
    changed: bool = False
    estop_arms: list[str] = field(default_factory=list)


@dataclass
class Reply:
    ok: bool
    message: str
    effects: Effects = field(default_factory=Effects)


class SafetySupervisor:
    def __init__(self, config: SafetyConfig | None = None, clock: Callable[[], float] = time.monotonic) -> None:
        self.cfg = config or SafetyConfig()
        self.clock = clock
        self.state = State.OFFLINE
        self.arms: dict[str, ArmStatus] = {}
        self.grippers: dict[str, GripperStatus] = {}
        self.last_estop_source = ""
        self.last_estop_time: float | None = None
        self.active_faults: list[str] = []
        self._fe_count: dict[tuple[str, int], int] = {}
        self._fe_seen: dict[str, float] = {}     # 每臂最后计入的状态时间戳（只按新帧计数）

    # ------------------------------------------------------------ 输入
    def update_arm(self, side: str, status: ArmStatus) -> None:
        self.arms[side] = status

    def update_gripper(self, side: str, status: GripperStatus) -> None:
        self.grippers[side] = status

    # ------------------------------------------------------------ 周期检查
    def tick(self) -> Effects:
        now = self.clock()
        device_faults = self._device_faults(now)
        motion_faults = self._motion_faults()
        thermal = self._thermal_faults()
        self.active_faults = device_faults + motion_faults + thermal

        if self.state == State.OFFLINE:
            if not device_faults:
                return self._goto(State.READY)
        elif self.state == State.READY:
            if device_faults:
                return self._goto(State.OFFLINE)
        elif self.state in ACTIVE:
            reasons = device_faults + motion_faults + thermal
            if reasons:
                return self._latch("；".join(reasons))
        return Effects()

    # ------------------------------------------------------------ 请求（服务）
    def estop(self, source: str = "外部急停") -> Reply:
        if self.state == State.ESTOP_LATCHED:
            return Reply(True, f"已处于急停锁存（{self.last_estop_source}）")
        eff = self._latch(source)
        return Reply(True, f"急停已锁存：{source}", eff)

    def ack(self) -> Reply:
        if self.state != State.ESTOP_LATCHED:
            return Reply(False, f"当前不在急停锁存（{self.state.name}）")
        now = self.clock()
        if self.last_estop_time is not None and now - self.last_estop_time < self.cfg.min_latch_dwell_s:
            return Reply(False, f"锁存不足 {self.cfg.min_latch_dwell_s} s，请稍后再确认")
        running = [f"{side} 轴{i}" for side, a in self._fresh_arms(now).items()
                   for i, r in enumerate(a.axis_running) if r]
        if running:
            return Reply(False, "仍有轴在运动：" + "、".join(running))
        hot = self._thermal_faults()
        if hot:
            return Reply(False, "；".join(hot))
        target = State.OFFLINE if self._device_faults(now) else State.READY
        return Reply(True, f"已确认，进入 {target.name}", self._goto(target))

    def arm(self) -> Reply:
        return self._transition(State.READY, State.ARMED, require_devices=True)

    def disarm(self) -> Reply:
        if self.state not in ACTIVE:
            return Reply(False, f"当前状态 {self.state.name} 不能 disarm")
        return Reply(True, "已退出备战", self._goto(State.READY))

    def start_teleop(self) -> Reply:
        return self._transition(State.ARMED, State.TELEOP, require_devices=True)

    def stop_teleop(self) -> Reply:
        if self.state not in (State.TELEOP, State.RECORDING):
            return Reply(False, f"当前状态 {self.state.name} 不在遥操作")
        return Reply(True, "已停止遥操作", self._goto(State.ARMED))

    def start_recording(self) -> Reply:
        return self._transition(State.TELEOP, State.RECORDING, require_devices=True)

    def stop_recording(self) -> Reply:
        return self._transition(State.RECORDING, State.TELEOP)

    # ------------------------------------------------------------ 内部
    def _transition(self, frm: State, to: State, *, require_devices: bool = False) -> Reply:
        if self.state != frm:
            return Reply(False, f"当前状态 {self.state.name}，只能从 {frm.name} 进入 {to.name}")
        if require_devices:
            # 跟随误差也拦在 arm 前：碰撞后的静态误差不会让 ACK 死锁，但也不允许带着它重新备战
            faults = self._device_faults(self.clock()) + self._motion_faults() + self._thermal_faults()
            if faults:
                return Reply(False, "设备未就绪：" + "；".join(faults))
        return Reply(True, f"进入 {to.name}", self._goto(to))

    def _goto(self, state: State) -> Effects:
        changed = state != self.state
        self.state = state
        return Effects(changed=changed)

    def _latch(self, source: str) -> Effects:
        self.state = State.ESTOP_LATCHED
        self.last_estop_source = source
        self.last_estop_time = self.clock()
        self._fe_count.clear()
        # 对所有必需臂都发急停：离线臂的服务调用只会超时，不会有副作用；宁多勿漏
        return Effects(changed=True, estop_arms=list(self.cfg.arms))

    def _fresh_arms(self, now: float) -> dict[str, ArmStatus]:
        return {s: a for s, a in self.arms.items() if now - a.stamp <= self.cfg.heartbeat_timeout_s}

    def _device_faults(self, now: float) -> list[str]:
        out = []
        for kind, required, table in (("臂", self.cfg.arms, self.arms), ("夹爪", self.cfg.grippers, self.grippers)):
            for side in required:
                st = table.get(side)
                if st is None:
                    out.append(f"{side} {kind}无状态")
                elif now - st.stamp > self.cfg.heartbeat_timeout_s:
                    out.append(f"{side} {kind}心跳超时（{now - st.stamp:.2f} s）")
                elif not st.online:
                    out.append(f"{side} {kind}离线")
        return out

    def _motion_faults(self) -> list[str]:
        out = []
        for side in self.cfg.arms:
            st = self.arms.get(side)
            if st is None:
                continue
            fresh = self._fe_seen.get(side) != st.stamp
            self._fe_seen[side] = st.stamp
            for i, (err, lim) in enumerate(zip(st.following_error, self.cfg.following_error_limit)):
                key = (side, i)
                if math.isnan(err) or abs(err) <= lim:
                    self._fe_count[key] = 0
                    continue
                if fresh:
                    self._fe_count[key] = self._fe_count.get(key, 0) + 1
                if self._fe_count.get(key, 0) >= self.cfg.following_error_ticks:
                    out.append(f"{side} 轴{i} 跟随误差 {err:+.4f} 超限（{lim}）")
        return out

    def _thermal_faults(self) -> list[str]:
        return [f"{side} 夹爪过热保护" for side in self.cfg.grippers
                if side in self.grippers and self.grippers[side].thermal_state == THERMAL_PROTECT]
