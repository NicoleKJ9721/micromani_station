"""手动点动 / 回零的规划与校验（纯逻辑；ROS 薄壳在 manual_node）。

规则（B-30）：
  - 只在 ARMED（备战、非遥操作、非录制、非急停）时允许；
  - 点动以语义轴给出（x y z mm，roll pitch yaw deg），按 sides.yaml 的 axis_map / axis_sign 换成物理轴目标；
  - 单步不超过 max_step；目标越出软限位直接拒绝（不截断，避免“点了没反应”和“点到边界”混在一起）；
  - 连续点动的基准：上一次点动的目标（2 s 内）——避免运动途中连点时以中途位置为基准而少走；超时后改用实际指令位置；
  - 回零调控制器自带的 HOME（0xA1），只允许指定轴，且同样只在 ARMED 时。
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

from micromani_hw.config import AXES, ArmConfig, StationConfig

SEMANTIC_NAMES = ("x", "y", "z", "roll", "pitch", "yaw")
SEMANTIC_UNITS = ("mm", "mm", "mm", "°", "°", "°")
ARMED = 2                                         # SafetyStatus.ARMED


@dataclass
class ManualConfig:
    max_step: tuple[float, ...] = (1.0, 1.0, 1.0, 10.0, 10.0, 1.0)      # 单次点动上限（mm / deg）；绝对定位不受此限
    default_speed: tuple[float, ...] = (0.5, 0.5, 0.5, 2.0, 2.0, 1.0)   # 默认点动速度（mm/s / deg/s）
    max_speed: tuple[float, ...] = (5.0, 5.0, 5.0, 10.0, 10.0, 5.0)
    ref_timeout_s: float = 2.0
    arm_state_timeout_s: float = 0.5


def manual_config(cfg: StationConfig) -> ManualConfig:
    """sides.yaml 的 nodes.manual 段（可缺省）。"""
    d, m = ManualConfig(), cfg.nodes.get("manual", {}) or {}

    def vec(key: str) -> tuple[float, ...]:
        v = m.get(key)
        if v is None:
            return getattr(d, key)
        if len(v) != AXES or any(float(x) <= 0 for x in v):
            raise ValueError(f"nodes.manual.{key} 须为 6 个正数：{v}")
        return tuple(float(x) for x in v)
    return ManualConfig(max_step=vec("max_step"), default_speed=vec("default_speed"), max_speed=vec("max_speed"),
                        ref_timeout_s=float(m.get("ref_timeout_s", d.ref_timeout_s)))


@dataclass
class JogPlan:
    ok: bool
    message: str
    position: list[float] = field(default_factory=lambda: [0.0] * AXES)   # 物理轴序，控制器单位
    axis_mask: int = 0
    velocity: list[float] = field(default_factory=lambda: [0.0] * AXES)
    semantic_target: float = 0.0


class ManualCore:
    def __init__(self, arms: dict[str, ArmConfig], cfg: ManualConfig | None = None) -> None:
        self.arms, self.cfg = arms, cfg or ManualConfig()
        self._ref: dict[tuple[str, int], tuple[float, float]] = {}      # (臂, 语义轴) → (时刻, 目标)

    def forget(self, arm: str | None = None, axis: int | None = None) -> None:
        """遥操作 / 回零 / 急停 / 被拒之后，下一次点动以实际位置为基准。"""
        self._ref = {k: v for k, v in self._ref.items()
                     if arm is not None and (k[0] != arm or (axis is not None and k[1] != axis))}

    def semantic_position(self, arm: str, physical: list[float]) -> list[float]:
        a = self.arms[arm]
        return [self._semantic(a, physical, i) for i in range(AXES)]

    def _semantic(self, a: ArmConfig, physical: list[float], i: int) -> float:
        return physical[a.axis_map[i]] * a.axis_sign[i]

    @staticmethod
    def _finite(**vals: float) -> str:
        """R-02：NaN / Inf 会绕过区间比较（NaN < 0 为假），一律先拒。"""
        bad = [k for k, v in vals.items() if not isinstance(v, (int, float)) or isinstance(v, bool) or not math.isfinite(v)]
        return f"{'、'.join(bad)} 不是有限数" if bad else ""

    def gate(self, arm: str, state: int) -> str:
        if arm not in self.arms:
            return f"没有臂 {arm}"
        if state != ARMED:
            return "只在“备战”（ARMED）状态下可手动操作：先使能并备战，且不在遥操作 / 录制中"
        return ""

    def plan_jog(self, arm: str, axis: int, delta: float, speed: float, state: int,
                 cmd_pos: list[float] | None, state_age_s: float, now: float) -> JogPlan:
        bad = self.gate(arm, state)
        if bad:
            self.forget(arm)                          # 离开 ARMED（遥操作、急停……）后，下次以实际位置为基准
            return JogPlan(False, bad)
        if not 0 <= axis < AXES:
            return JogPlan(False, f"语义轴 {axis} 不存在（0..5）")
        if bad := self._finite(delta=delta, speed=speed):
            return JogPlan(False, bad)
        a, name, unit = self.arms[arm], SEMANTIC_NAMES[axis], SEMANTIC_UNITS[axis]
        if not a.enabled_axes[axis]:
            return JogPlan(False, f"{arm} 的 {name} 轴未启用（sides.yaml enabled_axes）")
        if cmd_pos is None or len(cmd_pos) != AXES or state_age_s > self.cfg.arm_state_timeout_s:
            return JogPlan(False, f"{arm} 滑台状态不新鲜（{state_age_s:.1f} s），不点动")
        if delta == 0 or abs(delta) > self.cfg.max_step[axis] + 1e-12:
            return JogPlan(False, f"{name} 单步须在 (0, {self.cfg.max_step[axis]:g}] {unit}")
        if speed < 0 or speed > self.cfg.max_speed[axis]:
            return JogPlan(False, f"{name} 速度须在 [0, {self.cfg.max_speed[axis]:g}] {unit}/s")
        ref = self._ref.get((arm, axis))
        base = ref[1] if ref is not None and now - ref[0] <= self.cfg.ref_timeout_s else self._semantic(a, cmd_pos, axis)
        target = base + delta
        if not a.soft_min[axis] - 1e-9 <= target <= a.soft_max[axis] + 1e-9:
            return JogPlan(False, f"{name} 目标 {target:.4f} {unit} 超出软限位 [{a.soft_min[axis]:g}, {a.soft_max[axis]:g}]，已拒绝")
        phys = a.axis_map[axis]
        pos, vel = [0.0] * AXES, [0.0] * AXES
        pos[phys] = target * a.axis_sign[axis]
        vel[phys] = speed or self.cfg.default_speed[axis]
        self._ref[(arm, axis)] = (now, target)
        return JogPlan(True, f"{name} → {target:.4f} {unit}", pos, 1 << phys, vel, target)

    def plan_goto(self, arm: str, axis: int, target: float, speed: float, state: int,
                  cmd_pos: list[float] | None, state_age_s: float, now: float) -> JogPlan:
        """绝对定位：目标须在软限位内（不截断）；不受单步上限约束（大行程由界面二次确认）。"""
        bad = self.gate(arm, state)
        if bad:
            self.forget(arm)
            return JogPlan(False, bad)
        if not 0 <= axis < AXES:
            return JogPlan(False, f"语义轴 {axis} 不存在（0..5）")
        if bad := self._finite(target=target, speed=speed):
            return JogPlan(False, bad)
        a, name, unit = self.arms[arm], SEMANTIC_NAMES[axis], SEMANTIC_UNITS[axis]
        if not a.enabled_axes[axis]:
            return JogPlan(False, f"{arm} 的 {name} 轴未启用（sides.yaml enabled_axes）")
        if cmd_pos is None or len(cmd_pos) != AXES or state_age_s > self.cfg.arm_state_timeout_s:
            return JogPlan(False, f"{arm} 滑台状态不新鲜（{state_age_s:.1f} s），不移动")
        if speed < 0 or speed > self.cfg.max_speed[axis]:
            return JogPlan(False, f"{name} 速度须在 [0, {self.cfg.max_speed[axis]:g}] {unit}/s")
        if not a.soft_min[axis] - 1e-9 <= target <= a.soft_max[axis] + 1e-9:
            return JogPlan(False, f"{name} 目标 {target:.4f} {unit} 超出软限位 [{a.soft_min[axis]:g}, {a.soft_max[axis]:g}]，已拒绝")
        phys = a.axis_map[axis]
        pos, vel = [0.0] * AXES, [0.0] * AXES
        pos[phys] = target * a.axis_sign[axis]
        vel[phys] = speed or self.cfg.default_speed[axis]
        self._ref[(arm, axis)] = (now, target)
        return JogPlan(True, f"{name} 移动到 {target:.4f} {unit}", pos, 1 << phys, vel, target)

    def plan_move_all(self, arm: str, targets: list[float | None], speed_scale: float, state: int,
                      cmd_pos: list[float] | None, state_age_s: float, now: float) -> JogPlan:
        """多轴同时绝对定位（回工作原点）：None 的轴不动；每轴用默认速度 × speed_scale；任一轴越软限位整体拒绝。"""
        bad = self.gate(arm, state)
        if bad:
            self.forget(arm)
            return JogPlan(False, bad)
        if cmd_pos is None or len(cmd_pos) != AXES or state_age_s > self.cfg.arm_state_timeout_s:
            return JogPlan(False, f"{arm} 滑台状态不新鲜（{state_age_s:.1f} s），不移动")
        if self._finite(speed_scale=speed_scale) or not 0 < speed_scale <= 1:
            return JogPlan(False, "速度比例须在 (0, 1]")
        if len(targets) != AXES:
            return JogPlan(False, f"目标须为 {AXES} 个（None 表示不动）")
        a = self.arms[arm]
        pos, vel, mask, names = [0.0] * AXES, [0.0] * AXES, 0, []
        accepted: list[tuple[int, float]] = []
        for i, t in enumerate(targets):
            if t is None or not a.enabled_axes[i]:
                continue
            if bad := self._finite(**{SEMANTIC_NAMES[i]: t}):
                return JogPlan(False, bad)
            if not a.soft_min[i] - 1e-9 <= t <= a.soft_max[i] + 1e-9:
                return JogPlan(False, f"{SEMANTIC_NAMES[i]} 目标 {t:.4f} {SEMANTIC_UNITS[i]} 超出软限位，已拒绝")
            phys = a.axis_map[i]
            pos[phys], vel[phys] = t * a.axis_sign[i], self.cfg.default_speed[i] * speed_scale
            mask |= 1 << phys
            names.append(SEMANTIC_NAMES[i])
            accepted.append((i, t))
        if not mask:
            return JogPlan(False, "没有可移动的轴")
        # R-02：全部轴校验通过后才写点动基准；中途拒单不能留下“未执行的目标”
        for i, t in accepted:
            self._ref[(arm, i)] = (now, t)
        return JogPlan(True, "移动：" + "、".join(names), pos, mask, vel)

    def plan_home(self, arm: str, semantic_mask: int, state: int) -> tuple[bool, str, int]:
        bad = self.gate(arm, state)
        if bad:
            return False, bad, 0
        if not 0 < semantic_mask < (1 << AXES):
            return False, "至少选一个轴", 0
        a = self.arms[arm]
        mask, names = 0, []
        for i in range(AXES):
            if semantic_mask & (1 << i):
                if not a.enabled_axes[i]:
                    return False, f"{SEMANTIC_NAMES[i]} 轴未启用", 0
                mask |= 1 << a.axis_map[i]
                names.append(SEMANTIC_NAMES[i])
        self.forget(arm)
        return True, "回零：" + "、".join(names), mask
