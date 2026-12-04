"""PGEA 夹爪驱动节点（薄壳）。每个夹爪一个进程（各用一个 USB-485）。

话题 / 服务（side 参数决定前缀，例如 hw_left）：
  发布  /<side>/gripper/state        micromani_msgs/GripperState
  订阅  /<side>/gripper/command      micromani_msgs/GripperCommand（只执行最新一帧，三元组去重）
  订阅  /safety/status               micromani_msgs/SafetyStatus（TELEOP / RECORDING 启用看门狗标记；
                                     ESTOP_LATCHED 上升沿以最小力保持当前位置并拒收指令）
  服务  /<side>/gripper/disable      std_srvs/Trigger（不排队，下一周期先锁存再断使能）
  服务  /<side>/gripper/enable       std_srvs/Trigger
  服务  /<side>/gripper/initialize   std_srvs/Trigger（预检 + 下发后立即返回循环，状态照常发布；服务线程等完成）
  服务  /<side>/gripper/clear_error  std_srvs/Trigger
  服务  /<side>/gripper/move         micromani_msgs/GripperMove（网页手动开合；遥操作中 / 未初始化时拒绝）

执行器为多线程：会阻塞等待的服务（enable / initialize / clear_error）放在单独回调组，
不会拖住 disable 与安全状态回调（Round 5 评审）。启动时读 0x050F 同步断使能锁存。
"""
from __future__ import annotations

import math
import signal
import threading
import time

import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_srvs.srv import Trigger

from micromani_hw.pgea import PGEAGripper
from micromani_hw.runtime import GripperCommand as Cmd
from micromani_hw.runtime import GripperLoop, GripperLoopConfig, GripperSnapshot
from micromani_hw.transport import SerialTransport
from micromani_msgs.msg import GripperCommand, GripperState, SafetyStatus
from micromani_msgs.srv import GripperMove

TELEOP_STATES = (SafetyStatus.TELEOP, SafetyStatus.RECORDING)
MAX_OPENING_MM = 10.0                      # PGEA-5-1 单边 5 mm → 开口 0–10 mm（同 web gripper_max_mm）


class PGEANode(Node):
    def __init__(self) -> None:
        super().__init__("pgea_node")
        self.side = self.declare_parameter("side", "hw_left").value
        port = self.declare_parameter("port", f"/dev/micromani/pgea_{self.side}").value
        baud = self.declare_parameter("baud", 115200).value
        slave = self.declare_parameter("slave", 1).value
        self.rate_hz = float(self.declare_parameter("rate_hz", 30.0).value)
        cfg = GripperLoopConfig(
            temp_every=int(self.declare_parameter("temp_every", 5).value),
            derate_c=float(self.declare_parameter("derate_c", 70.0).value),
            release_c=float(self.declare_parameter("release_c", 82.0).value),
            derate_force_pct=int(self.declare_parameter("derate_force_pct", 20).value),
            overheat_action=self.declare_parameter("overheat_action", "hold").value,
            watchdog_s=float(self.declare_parameter("watchdog_s", 0.2).value),
        )
        self._transport = SerialTransport(port, baud, parity="N")
        gripper = PGEAGripper(self._transport, slave=slave)
        try:
            if not gripper.sync_enable_state():
                self.get_logger().warn("夹爪当前处于断使能状态（0x050F=0），已同步为本端锁存；需 enable 服务解除")
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(f"读取使能状态失败：{exc}")
        self.loop = GripperLoop(gripper, cfg)
        self._last_snap: GripperSnapshot | None = None
        self.get_logger().info(f"{self.side}: {port} @ {baud}，从站 {slave}，{self.rate_hz} Hz；"
                               f"降力 {cfg.derate_c} ℃ / 过热保护 {cfg.release_c} ℃（{cfg.overheat_action}）")

        ns = f"/{self.side}/gripper"
        self.pub = self.create_publisher(GripperState, f"{ns}/state", 10)
        latest = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(GripperCommand, f"{ns}/command", self._on_command, latest)
        self.create_subscription(SafetyStatus, "/safety/status", self._on_safety, 10)
        self.create_service(Trigger, f"{ns}/disable", self._srv_disable)
        self.create_service(GripperMove, f"{ns}/move", self._srv_move)
        slow = MutuallyExclusiveCallbackGroup()                 # 阻塞服务单独成组
        self.create_service(Trigger, f"{ns}/enable", self._call_srv(lambda g: g.enable(), "已使能"),
                            callback_group=slow)
        self.create_service(Trigger, f"{ns}/initialize", self._srv_initialize, callback_group=slow)
        self.create_service(Trigger, f"{ns}/clear_error", self._call_srv(lambda g: g.clear_error(), "已清错"),
                            callback_group=slow)

        self._stop = threading.Event()
        self._thread = threading.Thread(target=self.loop.run, args=(1.0 / self.rate_hz, self._stop, self._publish),
                                        name=f"pgea_{self.side}", daemon=True)
        self._thread.start()

    # ------------------------------------------------------------ 回调
    def _on_command(self, msg: GripperCommand) -> None:
        self.loop.submit(Cmd(float(msg.opening_mm), int(msg.force_percent), int(msg.speed_percent)))

    def _on_safety(self, msg: SafetyStatus) -> None:
        self.loop.set_teleop_active(msg.state in TELEOP_STATES)
        self.loop.set_estop_latched(msg.state == SafetyStatus.ESTOP_LATCHED)

    def _srv_move(self, req, resp):
        s = self._last_snap
        o, f, v = float(req.opening_mm), int(req.force_percent), int(req.speed_percent)
        bad = ("夹爪离线" if s is None or not s.online else "夹爪未初始化" if not s.initialized
               else "夹爪未使能" if not s.enabled else "")
        if not bad and not (0.0 <= o <= MAX_OPENING_MM and 20 <= f <= 100 and 1 <= v <= 100):
            bad = f"参数越界：开口 0–{MAX_OPENING_MM:g} mm、力 20–100 %、速度 1–100 %"
        bad = bad or self.loop.manual_submit(Cmd(o, f, v))
        resp.success, resp.message = not bad, bad or f"开口 → {o:.3f} mm（力 {f} %，速度 {v} %）"
        return resp

    def _srv_disable(self, _req, resp):
        self.loop.request_disable()
        resp.success, resp.message = True, "断使能已提交（下一周期先锁存再写 0x050F=0）"
        return resp

    def _srv_initialize(self, _req, resp):
        """循环里只做预检 + 下发（立即返回），这里在服务线程等快照显示初始化完成。"""
        fut = self.loop.call_in_loop(lambda g: g.start_initialize())
        try:
            fut.result(timeout=2.0)
        except Exception as exc:  # noqa: BLE001
            resp.success, resp.message = False, f"初始化未下发：{exc}"
            return resp
        t0 = time.monotonic()
        while time.monotonic() - t0 < 8.0:
            s = self._last_snap
            if s is not None and s.stamp > t0:
                if s.initialized:
                    resp.success, resp.message = True, "初始化完成"
                    return resp
                # B-18：这两种情况不会自己好转，提前失败，不等满 8 s。行程标定异常在下发前的 preflight 已拦截；
                # 夹爪错误码不在这里判（初始化本身可能清掉旧错误，误判比多等几秒更糟）
                reason = "初始化期间被断使能" if s.disable_latched else ("通信中断" if not s.online else "")
                if reason:
                    resp.success, resp.message = False, f"初始化失败：{reason}"
                    return resp
            time.sleep(0.05)
        resp.success, resp.message = False, "初始化超时（8 s）"
        return resp

    def _call_srv(self, fn, ok_text: str, timeout: float = 2.0):
        def handler(_req, resp):
            fut = self.loop.call_in_loop(fn)
            try:
                out = fut.result(timeout=timeout)
                resp.success = out is not False
                resp.message = ok_text if resp.success else f"{ok_text}失败（超时）"
            except Exception as exc:  # noqa: BLE001
                resp.success, resp.message = False, str(exc)
            return resp
        return handler

    # ------------------------------------------------------------ 发布（循环线程调用）
    def _publish(self, s: GripperSnapshot) -> None:
        self._last_snap = s
        msg = GripperState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.side
        msg.side = self.side
        msg.online = s.online
        msg.initialized = s.initialized
        msg.enabled = s.enabled
        msg.disable_latched = s.disable_latched
        msg.watchdog_holding = s.watchdog_holding
        msg.opening_mm = float(s.opening_mm) if not math.isnan(s.opening_mm) else math.nan
        msg.position_permille = int(s.position_permille)
        msg.grip_state = int(s.grip_state)
        msg.force_percent = int(s.force_pct)
        msg.current_raw = int(s.current_raw)
        msg.temperature_c = int(s.temperature_c) if s.temperature_c is not None else -1
        msg.thermal_state = int(s.thermal)
        msg.error_code = int(s.error_code)
        msg.error_text = s.error_text
        msg.fault_text = s.fault_text
        msg.loop_rate_hz = float(s.loop_rate_hz)
        if not self.context.ok():                         # Ctrl-C：上下文先于循环线程停下，最后一帧不发
            return
        try:
            self.pub.publish(msg)
        except Exception:  # noqa: BLE001  （关停竞态：上下文在检查之后失效）
            if self.context.ok():
                raise

    def destroy_node(self) -> bool:
        self._stop.set()
        self._thread.join(timeout=1.0)
        self._transport.close()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PGEANode()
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
