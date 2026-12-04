"""遥操作映射节点（薄壳，逻辑在 micromani_hw.runtime.teleop）。

话题：
  订阅  /pico/state                 micromani_msgs/XrState（72–90 Hz，只取最新一帧）
  订阅  /safety/status              micromani_msgs/SafetyStatus（TELEOP / RECORDING 才输出）
  订阅  /<hw>/arm/state             micromani_msgs/ArmState（离合锚点取新鲜的 cmd_pos）
  订阅  /<hw>/gripper/state         micromani_msgs/GripperState（夹爪对位接管：扳机开口先对上实际开口才跟随）
  发布  /<hw>/arm/target            micromani_msgs/ArmTarget（rate_hz 定时器；离合接合期间每周期发，含静止保持）
  发布  /<hw>/gripper/command       micromani_msgs/GripperCommand（扳机变化才发）
  发布  /teleop/status              micromani_msgs/TeleopStatus（档位、离合、旋转开关、实际频率）

参数：left_hand_arm / right_hand_arm（默认 hw_right / hw_left，空串 = 该手不用）、档位增益、
各手坐标旋转矩阵（9 个数，行优先）、轴映射与方向、软限位、步长限幅等，见 declare 部分。

ArmTarget.seq 以单调时钟毫秒起步、每帧 +1：节点重启后不会小于驱动已执行的 seq（驱动丢弃不递增的帧）。
"""
from __future__ import annotations

import signal
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

from micromani_hw.runtime.teleop import ControllerInput, SideConfig, TeleopConfig, TeleopMapper
from micromani_drivers.live_params import attach_live_params
from micromani_msgs.msg import ArmState, ArmTarget, GripperCommand, GripperState, SafetyStatus, TeleopStatus, XrState

ACTIVE_STATES = (SafetyStatus.TELEOP, SafetyStatus.RECORDING)


def _controller(m) -> ControllerInput:
    p, q = m.pose.position, m.pose.orientation
    return ControllerInput(position=(p.x, p.y, p.z), orientation=(q.x, q.y, q.z, q.w), tracked=m.tracked,
                           trigger=float(m.trigger), grip=float(m.grip), joystick=(float(m.joystick[0]),
                           float(m.joystick[1])), primary=m.primary_button, secondary=m.secondary_button)


# 网页“硬件设置”可在线改的参数（settings.py 白名单的 teleop 组）
LIVE = ("translation_gain", "rotation_gain", "deadband_mm", "deadband_deg", "max_step", "max_velocity", "hysteresis",
        "one_euro_min_cutoff", "one_euro_beta", "joystick_speed", "gripper_open_mm", "gripper_closed_mm",
        "gripper_force_pct", "gripper_speed_pct")


class TeleopMapperNode(Node):
    def __init__(self) -> None:
        super().__init__("teleop_mapper")
        d = TeleopConfig()
        dp = self.declare_parameter

        def side(prefix: str, default_hw: str) -> SideConfig:
            ds = SideConfig(default_hw)
            frame = list(dp(f"{prefix}_frame", [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]).value)
            return SideConfig(
                hw_side=dp(f"{prefix}_hand_arm", default_hw).value,
                frame=(tuple(frame[0:3]), tuple(frame[3:6]), tuple(frame[6:9])),
                axis_map=tuple(int(v) for v in dp(f"{prefix}_axis_map", list(ds.axis_map)).value),
                axis_sign=tuple(float(v) for v in dp(f"{prefix}_axis_sign", [float(v) for v in ds.axis_sign]).value),
                enabled_axes=tuple(dp(f"{prefix}_enabled_axes", list(ds.enabled_axes)).value),
                soft_min=tuple(dp(f"{prefix}_soft_min", list(ds.soft_min)).value),
                soft_max=tuple(dp(f"{prefix}_soft_max", list(ds.soft_max)).value),
            )

        cfg = TeleopConfig(
            sides=(side("left", "hw_right"), side("right", "hw_left")),
            translation_gain=tuple(dp("translation_gain", list(d.translation_gain)).value),
            rotation_gain=tuple(dp("rotation_gain", list(d.rotation_gain)).value),
            deadband_mm=float(dp("deadband_mm", d.deadband_mm).value),
            deadband_deg=float(dp("deadband_deg", d.deadband_deg).value),
            hysteresis=tuple(dp("hysteresis", list(d.hysteresis)).value),
            max_step=tuple(dp("max_step", list(d.max_step)).value),
            max_velocity=tuple(dp("max_velocity", list(d.max_velocity)).value),
            one_euro_min_cutoff=float(dp("one_euro_min_cutoff", d.one_euro_min_cutoff).value),
            one_euro_beta=float(dp("one_euro_beta", d.one_euro_beta).value),
            joystick_axis=int(dp("joystick_axis", d.joystick_axis).value),
            joystick_speed=tuple(dp("joystick_speed", list(d.joystick_speed)).value),
            input_timeout_s=float(dp("input_timeout_s", d.input_timeout_s).value),
            gripper_open_mm=float(dp("gripper_open_mm", d.gripper_open_mm).value),
            gripper_closed_mm=float(dp("gripper_closed_mm", d.gripper_closed_mm).value),
            gripper_force_pct=int(dp("gripper_force_pct", d.gripper_force_pct).value),
            gripper_speed_pct=int(dp("gripper_speed_pct", d.gripper_speed_pct).value),
        )
        self.rate_hz = float(dp("rate_hz", 50.0).value)
        self.arm_state_timeout_s = float(dp("arm_state_timeout_s", 0.2).value)
        self.mapper = TeleopMapper(cfg)
        self._lock = threading.Lock()
        self._xr: XrState | None = None
        self._xr_t: float | None = None
        self._active = False
        self._arm: dict[str, tuple[float, list[float]]] = {}
        self._grip: dict[str, tuple[float, float | None]] = {}
        self._seq = int(time.monotonic() * 1000) & 0x7FFFFFFF
        self._ticks: list[float] = []

        hw_sides = sorted({s.hw_side for s in cfg.sides if s.hw_side})
        latest = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(XrState, "/pico/state", self._on_xr, latest)
        self.create_subscription(SafetyStatus, "/safety/status", self._on_safety, 10)
        self._arm_pub, self._grip_pub = {}, {}
        for hw in hw_sides:
            self.create_subscription(ArmState, f"/{hw}/arm/state", lambda m, h=hw: self._on_arm(h, m), latest)
            self.create_subscription(GripperState, f"/{hw}/gripper/state", lambda m, h=hw: self._on_gripper(h, m), latest)
            self._arm_pub[hw] = self.create_publisher(ArmTarget, f"/{hw}/arm/target", latest)
            self._grip_pub[hw] = self.create_publisher(GripperCommand, f"/{hw}/gripper/command", 10)
        self._status_pub = self.create_publisher(TeleopStatus, "/teleop/status", 10)
        self.create_timer(1.0 / self.rate_hz, self._on_timer)
        self._pending: dict = {}
        attach_live_params(self, {name: (lambda v, n=name: self._queue(n, v)) for name in LIVE})
        self.get_logger().info(f"左手 → {cfg.sides[0].hw_side or '（不用）'}，右手 → {cfg.sides[1].hw_side or '（不用）'}，"
                               f"{self.rate_hz} Hz，平移增益 {list(cfg.translation_gain)}，旋转增益 {list(cfg.rotation_gain)}")

    def _queue(self, name: str, value) -> None:
        with self._lock:
            self._pending[name] = list(value) if isinstance(value, (list, tuple)) else value

    # ------------------------------------------------------------ 输入
    def _on_xr(self, m: XrState) -> None:
        with self._lock:
            self._xr, self._xr_t = m, time.monotonic()

    def _on_safety(self, m: SafetyStatus) -> None:
        with self._lock:
            self._active = m.state in ACTIVE_STATES

    def _on_arm(self, hw: str, m: ArmState) -> None:
        with self._lock:
            self._arm[hw] = (time.monotonic(), list(m.cmd_pos)) if m.online else (0.0, [])

    def _on_gripper(self, hw: str, m: GripperState) -> None:
        usable = m.online and m.initialized and m.enabled and not m.disable_latched
        with self._lock:
            self._grip[hw] = (time.monotonic(), float(m.opening_mm) if usable else None)

    # ------------------------------------------------------------ 周期
    def _on_timer(self) -> None:
        now = time.monotonic()
        with self._lock:
            xr, xr_t, active = self._xr, self._xr_t, self._active
            arm_pos = {hw: (pos if now - t <= self.arm_state_timeout_s and pos else None)
                       for hw, (t, pos) in self._arm.items()}
            grip = {hw: (v if now - t <= self.arm_state_timeout_s else None) for hw, (t, v) in self._grip.items()}
            pending, self._pending = self._pending, {}
        if pending:
            self.mapper.update(**pending)                   # 与 step 同线程：离合释放后以当前位置重新取参考
        if xr is not None and not xr.connected:
            xr_t = None                                     # 头显报未连接：当作无数据
        ctrls = [_controller(xr.left), _controller(xr.right)] if xr is not None else [ControllerInput(), ControllerInput()]
        out = self.mapper.step(now, active, ctrls, xr_t, arm_pos, grip)

        stamp = self.get_clock().now().to_msg()
        for hw, cmd in out.arms.items():
            self._seq = (self._seq + 1) & 0xFFFFFFFF
            msg = ArmTarget(seq=self._seq, mode=ArmTarget.MODE_ABSOLUTE, axis_mask=cmd.axis_mask)
            msg.header.stamp = stamp
            msg.position = [float(v) for v in cmd.position]
            msg.max_velocity = [float(v) for v in cmd.max_velocity]
            self._arm_pub[hw].publish(msg)
        for hw, g in out.grippers.items():
            msg = GripperCommand(opening_mm=float(g.opening_mm), force_percent=g.force_pct, speed_percent=g.speed_pct)
            msg.header.stamp = stamp
            self._grip_pub[hw].publish(msg)

        self._ticks = [t for t in self._ticks if now - t < 1.0] + [now]
        st = TeleopStatus(gear=out.gear)
        st.header.stamp = stamp
        st.clutch_engaged = [out.sides[0].clutch, out.sides[1].clutch]
        st.rotation_enabled = [out.sides[0].rotation, out.sides[1].rotation]
        st.gripper_synced = [out.sides[0].gripper_synced, out.sides[1].gripper_synced]
        st.blocker = [out.sides[0].blocker, out.sides[1].blocker]
        st.rate_hz = float(len(self._ticks))
        self._status_pub.publish(st)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = TeleopMapperNode()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)     # 清理期间不再被第二次 Ctrl-C 打断（launch 会转发一次）
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
