"""安全监督节点（薄壳，状态机在 micromani_hw.runtime.safety）。

话题 / 服务：
  订阅  /<arm>/arm/state               micromani_msgs/ArmState（arms 参数里的每一侧）
  订阅  /<gripper>/gripper/state       micromani_msgs/GripperState（grippers 参数里的每一侧）
  订阅  /pico/state                    micromani_msgs/XrState（require_xr=true 时作为 TELEOP / RECORDING 的心跳）
  发布  /safety/status                 micromani_msgs/SafetyStatus（rate_hz 周期发布；状态变化时立即补发）
  服务  /safety/estop                  std_srvs/Trigger（任何状态都锁存）
  服务  /safety/ack                    std_srvs/Trigger（解除锁存，满足条件才成功）
  服务  /safety/arm、/safety/disarm、/safety/start_teleop、/safety/stop_teleop、
        /safety/start_recording、/safety/stop_recording   std_srvs/Trigger

急停顺序：先发布 ESTOP_LATCHED（所有驱动随即拒收目标、夹爪保护性保持），再并行异步调用 /<arm>/arm/estop。
服务回调不等待驱动的急停回包，避免一侧驱动卡死拖住另一侧。

参数 arms / grippers 为必需设备集合；不需要夹爪时传 grippers:="['']"（空串会被忽略）。
"""
from __future__ import annotations

import signal
import threading
from dataclasses import replace
import time

import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from std_srvs.srv import Trigger

from micromani_hw.runtime.safety import ArmStatus, GripperStatus, SafetyConfig, SafetySupervisor, XrStatus
from micromani_drivers.live_params import attach_live_params, positive6
from micromani_msgs.msg import ArmState, GripperState, SafetyStatus, XrState


class SafetySupervisorNode(Node):
    def __init__(self) -> None:
        super().__init__("safety_supervisor")
        arms = [s for s in self.declare_parameter("arms", ["hw_left", "hw_right"]).value if s]
        grippers = [s for s in self.declare_parameter("grippers", ["hw_left", "hw_right"]).value if s]
        defaults = SafetyConfig()
        cfg = SafetyConfig(
            arms=tuple(arms),
            grippers=tuple(grippers),
            heartbeat_timeout_s=float(self.declare_parameter("heartbeat_timeout_s", defaults.heartbeat_timeout_s).value),
            following_error_limit=tuple(self.declare_parameter(
                "following_error_limit", list(defaults.following_error_limit)).value),
            following_error_ticks=int(self.declare_parameter("following_error_ticks", defaults.following_error_ticks).value),
            min_latch_dwell_s=float(self.declare_parameter("min_latch_dwell_s", defaults.min_latch_dwell_s).value),
            xr_required=bool(self.declare_parameter("require_xr", True).value),
            xr_timeout_s=float(self.declare_parameter("xr_timeout_s", defaults.xr_timeout_s).value),
        )
        self.rate_hz = float(self.declare_parameter("rate_hz", 20.0).value)
        self.sup = SafetySupervisor(cfg)
        self._lock = threading.Lock()          # 多线程执行器下，状态机只在锁内读写
        live = {"following_error_limit": lambda v: self._set_cfg(following_error_limit=tuple(float(x) for x in v)),
                "following_error_ticks": lambda v: self._set_cfg(following_error_ticks=int(v)),
                "heartbeat_timeout_s": lambda v: self._set_cfg(heartbeat_timeout_s=float(v)),
                "require_xr": lambda v: self._set_cfg(xr_required=bool(v)),
                "xr_timeout_s": lambda v: self._set_cfg(xr_timeout_s=float(v))}
        attach_live_params(self, live, {"following_error_limit": positive6})

        self.pub = self.create_publisher(SafetyStatus, "/safety/status", 10)
        for side in cfg.arms:
            self.create_subscription(ArmState, f"/{side}/arm/state", lambda m, s=side: self._on_arm(s, m), 10)
        for side in cfg.grippers:
            self.create_subscription(GripperState, f"/{side}/gripper/state",
                                     lambda m, s=side: self._on_gripper(s, m), 10)
        if cfg.xr_required:
            self.create_subscription(XrState, "/pico/state", self._on_xr, 10)
        # 驱动急停客户端单独一组（可重入），异步调用，回包只记日志
        self._estop_group = ReentrantCallbackGroup()
        self._estop_clients = {side: self.create_client(Trigger, f"/{side}/arm/estop",
                                                        callback_group=self._estop_group)
                               for side in cfg.arms}

        svc_group = MutuallyExclusiveCallbackGroup()
        handlers = {
            "estop": lambda: self.sup.estop("外部急停（/safety/estop）"),
            "ack": self.sup.ack,
            "arm": self.sup.arm,
            "disarm": self.sup.disarm,
            "start_teleop": self.sup.start_teleop,
            "stop_teleop": self.sup.stop_teleop,
            "start_recording": self.sup.start_recording,
            "stop_recording": self.sup.stop_recording,
        }
        for name, fn in handlers.items():
            self.create_service(Trigger, f"/safety/{name}", lambda req, resp, f=fn, n=name: self._srv(n, f, resp),
                                callback_group=svc_group)
        self.create_timer(1.0 / self.rate_hz, self._on_timer)
        self.get_logger().info(f"必需臂 {list(cfg.arms)}，必需夹爪 {list(cfg.grippers)}，心跳超时 {cfg.heartbeat_timeout_s} s，"
                               f"跟随误差阈值 {list(cfg.following_error_limit)} × {cfg.following_error_ticks} 帧")

    # ------------------------------------------------------------ 输入
    def _set_cfg(self, **changes) -> None:
        with self._lock:
            self.sup.cfg = replace(self.sup.cfg, **changes)

    def _on_arm(self, side: str, m: ArmState) -> None:
        st = ArmStatus(time.monotonic(), m.online, list(m.following_error), list(m.axis_running))
        with self._lock:
            eff = self.sup.update_arm(side, st)     # 跟随误差逐帧计数，到阈值当场锁存，不等定时器
            self._apply(eff, always_publish=False)

    def _on_gripper(self, side: str, m: GripperState) -> None:
        st = GripperStatus(time.monotonic(), m.online, m.thermal_state)
        with self._lock:
            self.sup.update_gripper(side, st)

    def _on_xr(self, m: XrState) -> None:
        st = XrStatus(time.monotonic(), m.connected)
        with self._lock:
            self.sup.update_xr(st)

    # ------------------------------------------------------------ 周期与服务
    def _on_timer(self) -> None:
        with self._lock:
            eff = self.sup.tick()
            self._apply(eff, always_publish=True)

    def _srv(self, name: str, fn, resp):
        with self._lock:
            r = fn()
            self._apply(r.effects, always_publish=r.effects.changed)
        resp.success, resp.message = r.ok, r.message
        text = f"/safety/{name}：{r.message}"
        if name == "estop" or not r.ok:          # rclpy 要求同一调用点的日志级别固定，分两行写
            self.get_logger().warn(text)
        else:
            self.get_logger().info(text)
        return resp

    def _apply(self, eff, *, always_publish: bool) -> None:
        if eff.changed:
            self.get_logger().warn(f"状态 → {self.sup.state.name}"
                                   + (f"（{self.sup.last_estop_source}）" if eff.estop_arms else ""))
        if always_publish or eff.changed:
            self._publish()                       # 先发布锁存状态……
        for side in eff.estop_arms:               # ……再并行调用各臂急停
            cli = self._estop_clients[side]
            if not cli.service_is_ready():
                self.get_logger().error(f"{side} 急停服务不可用（驱动可能已掉线；驱动侧仍会按 ESTOP_LATCHED 拒收目标）")
                continue
            fut = cli.call_async(Trigger.Request())
            fut.add_done_callback(lambda f, s=side: self._estop_done(s, f))

    def _estop_done(self, side: str, fut) -> None:
        try:
            r = fut.result()
            self.get_logger().info(f"{side} 急停回包：{r.success} {r.message}")
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f"{side} 急停调用失败：{exc}")

    def _publish(self) -> None:
        msg = SafetyStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.state = int(self.sup.state)
        msg.active_faults = list(self.sup.active_faults)
        msg.last_estop_source = self.sup.last_estop_source
        if self.sup.last_estop_time is not None:
            # 状态机用单调时钟；换算成墙钟时间戳发布
            wall = time.time() - (time.monotonic() - self.sup.last_estop_time)
            msg.last_estop_time.sec = int(wall)
            msg.last_estop_time.nanosec = int((wall - int(wall)) * 1e9)
        self.pub.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SafetySupervisorNode()
    executor = MultiThreadedExecutor(num_threads=3)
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