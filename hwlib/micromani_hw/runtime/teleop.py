"""遥操作映射核心（不依赖 ROS）。ROS 节点 teleop_mapper_node 只是它的薄壳。

一个周期（COLLAB 0.5 (2)，KJ 已定稿）：
  1. 握持键 = 离合。上升沿把“手柄当前位姿”和“该臂当前指令位置”记为参考；松开即冻结（不再输出）。
  2. 位姿增量 = One Euro 滤波后位姿 − 参考位姿；按档位缩放（粗/中/精，A/X 键循环）；小死区 + 回差。
  3. 平移经“PICO 坐标系 → 该臂语义坐标系”的固定旋转矩阵映射；旋转只在按住 B/Y 时生效
     （按下沿重新取旋转参考，松开后旋转轴保持）。
  4. 摇杆：对选定语义轴做极低速点动（叠加到参考目标上，不受跟踪噪声影响）。
  5. 目标 = 参考目标 + 增量 → 软限位裁剪（同时把超出量从参考目标里扣掉，手往回拉立即响应、不走空程）
     → 单周期步长限幅 → 语义轴 → MC600 物理轴（轴号 + 方向符号）。
     离合接合期间每周期都输出目标（手不动就是保持目标），给驱动看门狗保活（Round 8 评审 ③）。
  6. 扳机 0–1 → 夹爪开口（默认全开，扳到底 = 最小开口），目标变化超过死区且满足最小间隔才下发。
     对位接管：进入遥操作（或任何门控恢复）后，先不动夹爪；直到扳机对应的开口与夹爪当前实际开口相差
     ≤ gripper_pickup_mm 才开始跟随，避免进入遥操作瞬间把正夹着的零件弹开（Round 9 评审 B-23）。
  7. 手柄位姿单帧跳变（PICO 视觉遮挡恢复 / 重定位）超过 max_raw_jump_m / max_raw_jump_deg：立即松离合，
     且必须先松开握持键再重新捏才能接合（Round 9 评审 B-24）。

离合上升沿的臂侧参考一律取当前新鲜的 ArmState.cmd_pos，并重置该侧滤波器（Round 8 评审 ①）。
左右：操作者左手 → 硬件右臂，操作者右手 → 硬件左臂（docs/坐标与轴序契约.md §2）。
单位：语义轴平移 mm、旋转 deg（与 MC600 控制器单位一致）；PICO 位姿平移 m。
只有 safety 状态为 TELEOP / RECORDING 时才输出；任何门控失败都清离合，重新捏握持键才会再取参考。
"""
from __future__ import annotations

import math
from dataclasses import replace, dataclass, field
from typing import Sequence

AXES = 6
GEARS = ("COARSE", "MEDIUM", "FINE")

Vec3 = tuple[float, float, float]
Quat = tuple[float, float, float, float]          # (x, y, z, w)
Mat3 = tuple[Vec3, Vec3, Vec3]
IDENTITY: Mat3 = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))


# ------------------------------------------------------------------ 小工具：四元数 / 矩阵
def q_norm(q: Sequence[float]) -> Quat:
    """单位化；模长过小（全零 / 未初始化）回退为单位四元数（Round 9 评审 B-25）。"""
    n = math.sqrt(sum(v * v for v in q))
    if n < 1e-9:
        return (0.0, 0.0, 0.0, 1.0)
    return (q[0] / n, q[1] / n, q[2] / n, q[3] / n)


def q_angle_deg(a: Quat, b: Quat) -> float:
    """两个单位四元数之间的转角（度）。"""
    d = abs(sum(x * y for x, y in zip(a, b)))
    return math.degrees(2.0 * math.acos(min(1.0, d)))


def q_conj(q: Quat) -> Quat:
    return (-q[0], -q[1], -q[2], q[3])


def q_mul(a: Quat, b: Quat) -> Quat:
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz)


def q_to_rotvec_deg(q: Quat) -> Vec3:
    """单位四元数 → 旋转向量（度），取最短路径。"""
    x, y, z, w = q
    if w < 0:
        x, y, z, w = -x, -y, -z, -w
    s = math.sqrt(x * x + y * y + z * z)
    if s < 1e-12:
        return (0.0, 0.0, 0.0)
    angle = 2.0 * math.atan2(s, w)
    k = math.degrees(angle) / s
    return (x * k, y * k, z * k)


def mat_vec(m: Mat3, v: Sequence[float]) -> Vec3:
    return tuple(sum(m[r][c] * v[c] for c in range(3)) for r in range(3))  # type: ignore[return-value]


# ------------------------------------------------------------------ One Euro 滤波
class OneEuro:
    """One Euro 滤波（Casiez 2012），逐分量。静止时强平滑，快速运动时低延迟。"""

    def __init__(self, min_cutoff: float, beta: float, d_cutoff: float = 1.0) -> None:
        self.min_cutoff, self.beta, self.d_cutoff = min_cutoff, beta, d_cutoff
        self._x: list[float] | None = None
        self._dx: list[float] | None = None
        self._t: float | None = None

    @staticmethod
    def _alpha(cutoff: float, dt: float) -> float:
        tau = 1.0 / (2.0 * math.pi * cutoff)
        return 1.0 / (1.0 + tau / dt)

    def reset(self) -> None:
        self._x = self._dx = self._t = None

    def __call__(self, x: Sequence[float], t: float) -> list[float]:
        if self.min_cutoff <= 0:                   # min_cutoff ≤ 0：关闭滤波（直通）
            self._x, self._t = list(x), t
            return list(x)
        if self._x is None or self._t is None or t <= self._t:
            self._x, self._dx, self._t = list(x), [0.0] * len(x), t
            return list(x)
        dt = t - self._t
        self._t = t
        a_d = self._alpha(self.d_cutoff, dt)
        out = []
        for i, xi in enumerate(x):
            dx = (xi - self._x[i]) / dt
            self._dx[i] = a_d * dx + (1 - a_d) * self._dx[i]
            a = self._alpha(self.min_cutoff + self.beta * abs(self._dx[i]), dt)
            self._x[i] = a * xi + (1 - a) * self._x[i]
            out.append(self._x[i])
        return out


# ------------------------------------------------------------------ 输入 / 输出 / 配置
@dataclass
class ControllerInput:
    """一个 PICO 手柄的一帧（对应 micromani_msgs/XrController）。"""
    position: Vec3 = (0.0, 0.0, 0.0)               # m，头显世界坐标
    orientation: Quat = (0.0, 0.0, 0.0, 1.0)
    tracked: bool = False
    trigger: float = 0.0
    grip: float = 0.0
    joystick: tuple[float, float] = (0.0, 0.0)
    primary: bool = False                           # A / X：档位循环
    secondary: bool = False                         # B / Y：按住旋转生效


@dataclass
class ArmCommand:
    position: list[float]                           # MC600 物理轴序，控制器单位
    axis_mask: int
    max_velocity: list[float]


@dataclass
class GripperCmd:
    opening_mm: float
    force_pct: int
    speed_pct: int


@dataclass
class SideConfig:
    """一个“操作者手 → 硬件臂”通道。"""
    hw_side: str
    # PICO 世界系 → 该臂语义 XYZ 的旋转矩阵（平移与旋转共用）；待真机标定
    frame: Mat3 = IDENTITY
    axis_map: tuple[int, ...] = (0, 1, 2, 3, 4, 5)        # 语义轴 i → MC600 物理轴号
    axis_sign: tuple[float, ...] = (1, 1, 1, 1, 1, 1)
    enabled_axes: tuple[bool, ...] = (True,) * AXES
    soft_min: tuple[float, ...] = (-25.0, -37.5, -37.5, -180.0, -70.0, -7.5)   # 语义轴，mm / deg
    soft_max: tuple[float, ...] = (25.0, 37.5, 37.5, 180.0, 70.0, 7.5)


@dataclass
class TeleopConfig:
    # 操作者侧：index 0 = 左手，1 = 右手
    sides: tuple[SideConfig, SideConfig] = (SideConfig("hw_right"), SideConfig("hw_left"))
    # 档位增益（臂位移 / 手位移）。平移：mm/mm；旋转：deg/deg。占位值，真机标定
    translation_gain: tuple[float, float, float] = (0.5, 0.15, 0.03)
    rotation_gain: tuple[float, float, float] = (0.5, 0.2, 0.05)
    clutch_on: float = 0.6                          # 握持键滞回
    clutch_off: float = 0.4
    deadband_mm: float = 0.02                       # 手部平移死区（手坐标，mm）
    deadband_deg: float = 0.3                       # 手部旋转死区（deg）
    hysteresis: tuple[float, ...] = (0.0005, 0.0005, 0.0005, 0.005, 0.005, 0.005)   # 输出回差（mm / deg）
    max_step: tuple[float, ...] = (0.2, 0.2, 0.2, 0.5, 0.5, 0.2)                    # 单周期步长上限
    max_velocity: tuple[float, ...] = (8.0, 8.0, 8.0, 12.0, 12.0, 5.0)              # 下发给驱动的速度上限
    one_euro_min_cutoff: float = 1.0                # Hz；≤ 0 关闭滤波
    one_euro_beta: float = 5.0
    joystick_axis: int = 2                          # 摇杆 y 点动的语义轴（默认 Z）
    joystick_deadzone: float = 0.2
    joystick_speed: tuple[float, float, float] = (0.2, 0.05, 0.01)                  # mm/s（按档位）
    input_timeout_s: float = 0.15                   # PICO 数据超过此时间未更新：保持不动并清离合
    max_raw_jump_m: float = 0.08                    # 相邻两帧手柄位置跳变超过此值：视为跟踪跳变，松离合
    max_raw_jump_deg: float = 15.0                  # 相邻两帧手柄姿态跳变超过此值：同上
    # 夹爪
    gripper_open_mm: float = 10.0                   # 扳机松开
    gripper_closed_mm: float = 0.0                  # 扳机到底
    gripper_deadband_mm: float = 0.05
    gripper_min_interval_s: float = 0.02
    # R-03：扳机不动时也按此周期重发当前指令（≈3 Hz；GripperLoop 有 0.01 mm 去重，不增加串口流量），
    # 让录制器的 grip_cmd 始终新鲜，长时夹持（>1 s）时 action 不会回退成实测开口。0 = 关闭保活。
    gripper_keepalive_s: float = 0.3
    gripper_force_pct: int = 20
    gripper_speed_pct: int = 50
    gripper_pickup_mm: float = 0.5                  # 对位接管容差：扳机开口与夹爪实际开口相差不超过此值才开始跟随


@dataclass
class SideStatus:
    clutch: bool = False
    rotation: bool = False
    gripper_synced: bool = False
    blocker: str = "idle"


@dataclass
class TeleopOutput:
    arms: dict[str, ArmCommand] = field(default_factory=dict)
    grippers: dict[str, GripperCmd] = field(default_factory=dict)
    gear: int = 0
    sides: tuple[SideStatus, SideStatus] = field(default_factory=lambda: (SideStatus(), SideStatus()))


# ------------------------------------------------------------------ 每侧状态
@dataclass
class _Side:
    clutch: bool = False
    rot_active: bool = False
    ref_pos: list[float] | None = None              # 滤波后手位置（m）
    ref_quat: Quat | None = None
    ref_target: list[float] | None = None           # 语义轴参考目标
    last_out: list[float] | None = None             # 上次下发的语义目标
    jog_offset: float = 0.0
    last_t: float | None = None
    prev_primary: bool = False
    need_regrip: bool = False                       # 跳变松离合后，必须先松开握持键
    prev_raw_pos: Vec3 | None = None
    prev_raw_quat: Quat | None = None
    gripper_synced: bool = False
    gripper_last: float | None = None
    gripper_t: float = -1e9
    filt_pos: OneEuro | None = None
    filt_rot: OneEuro | None = None


class TeleopMapper:
    def __init__(self, config: TeleopConfig | None = None) -> None:
        self.cfg = config or TeleopConfig()
        self.gear = 0
        self._s = [_Side(), _Side()]
        for s in self._s:
            s.filt_pos = OneEuro(self.cfg.one_euro_min_cutoff, self.cfg.one_euro_beta)
            s.filt_rot = OneEuro(self.cfg.one_euro_min_cutoff, self.cfg.one_euro_beta)

    def update(self, **changes) -> None:
        """在线改参数（B-31）。只允许改 TeleopConfig 的顶层字段；改完所有离合释放——握持键仍按着时下一周期
        以当前位置重新取参考，不会因增益变化而跳变。滤波参数变了就重建滤波器。须与 step() 在同一线程调用。"""
        bad = [k for k in changes if k not in TeleopConfig.__dataclass_fields__ or k == "sides"]
        if bad:
            raise KeyError(f"不能在线修改：{bad}")
        conv = {k: (tuple(v) if isinstance(v, (list, tuple)) else v) for k, v in changes.items()}
        self.cfg = replace(self.cfg, **conv)
        for s in self._s:
            if s.clutch:
                self._release(s)
            if "one_euro_min_cutoff" in changes or "one_euro_beta" in changes:
                s.filt_pos = OneEuro(self.cfg.one_euro_min_cutoff, self.cfg.one_euro_beta)
                s.filt_rot = OneEuro(self.cfg.one_euro_min_cutoff, self.cfg.one_euro_beta)
            if any(k.startswith("gripper_") for k in changes):
                s.gripper_synced = False                 # 开合映射变了：重新对位接管
                s.gripper_last = None

    # -------------------------------------------------------------- 主入口
    def step(self, now: float, active: bool, controllers: Sequence[ControllerInput], input_stamp: float | None,
             arm_cmd_pos: dict[str, Sequence[float] | None],
             gripper_opening: dict[str, float | None] | None = None) -> TeleopOutput:
        """controllers：[左手, 右手]；arm_cmd_pos：硬件侧 → 当前指令位置（MC600 物理轴序），None = 无状态；
        gripper_opening：硬件侧 → 夹爪当前实际开口 mm（未初始化 / 离线 / 过期为 None）。未知时不接管夹爪。"""
        gripper_opening = gripper_opening or {}
        controllers = [ControllerInput(c.position, q_norm(c.orientation), c.tracked, c.trigger, c.grip, c.joystick,
                                       c.primary, c.secondary) for c in controllers]
        out = TeleopOutput(gear=self.gear)
        statuses = []
        fresh = input_stamp is not None and now - input_stamp <= self.cfg.input_timeout_s
        # 档位：任一手的 primary 上升沿循环（两手同时按只算一次）
        edges = [c.primary and not s.prev_primary for c, s in zip(controllers, self._s)]
        for c, s in zip(controllers, self._s):
            s.prev_primary = c.primary
        if active and fresh and any(edges):
            self.gear = (self.gear + 1) % len(GEARS)
            out.gear = self.gear
            for s in self._s:                       # 换档重新取参考，避免增益突变导致跳动
                if s.clutch:
                    self._rebase(s)
        for i, (c, s) in enumerate(zip(controllers, self._s)):
            sc = self.cfg.sides[i]
            st = SideStatus()
            if not sc.hw_side:
                reason = "未映射到硬件臂"
            elif not active:
                reason = "safety 未处于遥操作"
            elif not fresh:
                reason = "PICO 数据超时"
            elif not c.tracked:
                reason = "手柄未跟踪"
            elif arm_cmd_pos.get(sc.hw_side) is None:
                reason = f"{sc.hw_side} 无臂状态"
            else:
                reason = ""
            if reason:
                self._release(s)
                s.gripper_synced, s.gripper_last = False, None      # 门控恢复后夹爪要重新对位接管
                s.prev_raw_pos = s.prev_raw_quat = None
                st.blocker = reason
                statuses.append(st)
                continue
            self._gripper(now, c, s, sc, out, gripper_opening.get(sc.hw_side))
            st.gripper_synced = s.gripper_synced
            cmd = self._arm(now, c, s, sc, arm_cmd_pos[sc.hw_side], st)
            if cmd is not None:
                out.arms[sc.hw_side] = cmd
            statuses.append(st)
        out.sides = (statuses[0], statuses[1])
        return out

    # -------------------------------------------------------------- 臂
    def _arm(self, now: float, c: ControllerInput, s: _Side, sc: SideConfig,
             cmd_pos: Sequence[float], st: SideStatus) -> ArmCommand | None:
        cfg = self.cfg
        # 跟踪跳变保护：离合接合期间，与上一帧原始位姿比较（不经滤波）；未接合时跳变无害，不拦
        jump = ""
        if s.clutch and s.prev_raw_pos is not None and s.prev_raw_quat is not None:
            dp = math.dist(c.position, s.prev_raw_pos)
            da = q_angle_deg(c.orientation, s.prev_raw_quat)
            if dp > cfg.max_raw_jump_m or da > cfg.max_raw_jump_deg:
                jump = f"手柄位姿跳变（{dp * 1000:.0f} mm / {da:.1f}°），请松开后重捏离合"
        s.prev_raw_pos, s.prev_raw_quat = tuple(c.position), c.orientation
        if jump:
            self._release(s)
            s.need_regrip = True
            st.blocker = jump
            return None
        if s.need_regrip:
            if c.grip <= cfg.clutch_off:
                s.need_regrip = False
            st.blocker = "跟踪跳变后需先松开握持键"
            return None
        if not s.clutch:
            if c.grip < cfg.clutch_on:
                st.blocker = "离合未按下"
                return None
            # 上升沿：滤波器清零、臂侧锚点取新鲜指令位置；这一周期不输出
            s.clutch = True
            s.filt_pos.reset()
            pos = s.filt_pos(c.position, now)
            s.ref_pos, s.ref_quat = list(pos), c.orientation
            s.ref_target = self._to_semantic(sc, cmd_pos)
            s.last_out = list(s.ref_target)
            s.rot_active, s.jog_offset, s.last_t = False, 0.0, now
            s.filt_rot.reset()
            st.clutch, st.blocker = True, "已取参考"
            return None
        if c.grip <= cfg.clutch_off:
            self._release(s)
            st.blocker = "离合松开"
            return None
        st.clutch = True
        pos = s.filt_pos(c.position, now)
        gear = self.gear
        target = list(s.ref_target)

        # 平移：手坐标增量（mm）→ 死区 → 映射到臂语义系 → 档位增益
        d = [(pos[k] - s.ref_pos[k]) * 1000.0 for k in range(3)]
        d = _radial_deadband(d, cfg.deadband_mm)
        d = mat_vec(sc.frame, d)
        for k in range(3):
            target[k] += d[k] * cfg.translation_gain[gear]

        # 旋转：按住 B/Y 才生效；按下沿重新取旋转参考
        if c.secondary and not s.rot_active:
            s.rot_active = True
            s.ref_quat = c.orientation
            for k in range(3, AXES):
                s.ref_target[k] = s.last_out[k]
            target[3:] = s.ref_target[3:]
            s.filt_rot.reset()
        elif not c.secondary and s.rot_active:
            s.rot_active = False
            for k in range(3, AXES):                # 松开：旋转轴冻结在最后输出
                s.ref_target[k] = s.last_out[k]
            target[3:] = s.ref_target[3:]
        if s.rot_active:
            rv = q_to_rotvec_deg(q_mul(q_conj(s.ref_quat), c.orientation))
            rv = mat_vec(_rot_body_to_world(s.ref_quat), rv)        # 机体系增量 → PICO 世界系
            rv = s.filt_rot(rv, now)
            rv = _radial_deadband(rv, cfg.deadband_deg)
            rv = mat_vec(sc.frame, rv)
            for k in range(3):
                target[3 + k] += rv[k] * cfg.rotation_gain[gear]
        st.rotation = s.rot_active

        # 摇杆点动：叠加到参考目标（与离合参考一起冻结/重取）
        jy = c.joystick[1]
        dt = min(max(now - s.last_t, 0.0), 0.1) if s.last_t is not None else 0.0
        s.last_t = now
        if abs(jy) > cfg.joystick_deadzone:
            s.jog_offset += jy * cfg.joystick_speed[gear] * dt
        target[cfg.joystick_axis] += s.jog_offset

        # 软限位（抗饱和）→ 回差 → 单周期步长限幅
        out = list(s.last_out)
        for k in range(AXES):
            if not sc.enabled_axes[k]:
                continue
            t = min(max(target[k], sc.soft_min[k]), sc.soft_max[k])
            if t != target[k]:
                s.ref_target[k] += t - target[k]      # 超出量从参考里扣掉：手回拉立即生效
            if abs(t - out[k]) < cfg.hysteresis[k]:
                continue
            step = max(-cfg.max_step[k], min(cfg.max_step[k], t - out[k]))
            out[k] += step
        st.blocker = "" if out != s.last_out else "保持"
        s.last_out = out
        return self._to_command(sc, out)                # 静止时也发（保持目标），驱动看门狗保活

    def _rebase(self, s: _Side) -> None:
        """以最后输出为新的参考目标、以当前滤波位姿为新的手参考（换档时调用）。"""
        if s.last_out is None or s.filt_pos is None or s.filt_pos._x is None:
            return
        s.ref_target = list(s.last_out)
        s.ref_pos = list(s.filt_pos._x)
        s.jog_offset = 0.0
        s.rot_active = False
        s.filt_rot.reset()

    def _release(self, s: _Side) -> None:
        s.clutch = False
        s.rot_active = False
        s.ref_pos = s.ref_quat = s.ref_target = s.last_out = None
        s.jog_offset = 0.0
        s.filt_pos.reset()
        s.filt_rot.reset()

    # -------------------------------------------------------------- 夹爪
    def _gripper(self, now: float, c: ControllerInput, s: _Side, sc: SideConfig, out: TeleopOutput,
                 current: float | None) -> None:
        cfg = self.cfg
        trig = min(max(c.trigger, 0.0), 1.0)
        opening = cfg.gripper_open_mm + (cfg.gripper_closed_mm - cfg.gripper_open_mm) * trig
        if s.gripper_synced and (current is None or math.isnan(current)):
            # R-10：运行中夹爪离线 / 重初始化 / 断使能：放弃接管，恢复后须重新对位（防止按旧对位猛跳）
            s.gripper_synced, s.gripper_last = False, None
            return
        if not s.gripper_synced:
            # 对位接管：扳机开口要先“对上”夹爪实际开口，才开始跟随（实际开口未知时不接管）
            if current is None or math.isnan(current) or abs(opening - current) > cfg.gripper_pickup_mm:
                return
            s.gripper_synced, s.gripper_last = True, None
        if s.gripper_last is not None:
            keepalive = cfg.gripper_keepalive_s > 0 and now - s.gripper_t >= cfg.gripper_keepalive_s
            if abs(opening - s.gripper_last) < cfg.gripper_deadband_mm:
                if not keepalive:
                    return
                opening = s.gripper_last                 # 保活重发上次指令（不引入死区内的小抖动）
            if now - s.gripper_t < cfg.gripper_min_interval_s:
                return
        s.gripper_last, s.gripper_t = opening, now
        out.grippers[sc.hw_side] = GripperCmd(round(opening, 3), cfg.gripper_force_pct, cfg.gripper_speed_pct)

    # -------------------------------------------------------------- 轴序换算
    @staticmethod
    def _to_semantic(sc: SideConfig, physical: Sequence[float]) -> list[float]:
        return [physical[sc.axis_map[i]] * sc.axis_sign[i] for i in range(AXES)]

    def _to_command(self, sc: SideConfig, semantic: Sequence[float]) -> ArmCommand:
        pos = [0.0] * AXES
        vel = [0.0] * AXES
        mask = 0
        for i in range(AXES):
            if not sc.enabled_axes[i]:
                continue
            a = sc.axis_map[i]
            pos[a] = semantic[i] * sc.axis_sign[i]
            vel[a] = self.cfg.max_velocity[i]
            mask |= 1 << a
        return ArmCommand(pos, mask, vel)


def _radial_deadband(v: Sequence[float], db: float) -> list[float]:
    """向量死区：模长小于 db 输出 0；超过部分连续输出（不跳变）。"""
    n = math.sqrt(sum(x * x for x in v))
    if n <= db:
        return [0.0] * len(v)
    k = (n - db) / n
    return [x * k for x in v]


def _rot_body_to_world(q: Quat) -> Mat3:
    x, y, z, w = q
    return ((1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)),
            (2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)),
            (2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)))
