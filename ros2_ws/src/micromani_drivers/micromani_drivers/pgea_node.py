"""PGEA 夹爪驱动节点（薄壳）。每个夹爪一个进程（各用一个 USB-485）。

话题 / 服务（side 参数决定前缀，例如 hw_left）：
  发布  /<side>/gripper/state        micromani_msgs/GripperState
  订阅  /<side>/gripper/command      micromani_msgs/GripperCommand（只执行最新一帧，三元组去重）
  订阅  /safety/status               micromani_msgs/SafetyStatus（TELEOP / RECORDING 启用看门狗标记；
                                     ESTOP_LATCHED 上升沿以最小力保持当前位置并拒收指令）
  服务  /<side>/gripper/disable      std_srvs/Trigger（不排队，下一周期先锁存再断使能）
  服务  /<side>/gripper/enable       std_srvs/Trigger
  服务  /<side>/gripper/initialize   std_srvs/Trigger（会先做 IO 模式 / 行程标定预检）
  服务  /<side>/gripper/clear_error  std_srvs/Trigger
"""
from __future__ import annotations

import math
import threading

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_srvs.srv import Trigger

from micromani_hw.pgea import PGEAGripper
from micromani_hw.runtime import GripperCommand as Cmd
from micromani_hw.runtime import GripperLoop, GripperLoopConfig, GripperSnapshot
from micromani_hw.transport import SerialTransport
from micromani_msgs.msg import GripperCommand, GripperState, SafetyStatus

TELEOP_STATES = (SafetyStatus.TELEOP, SafetyStatus.RECORDING)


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
            watchdog_s=float(self.declare_parameter("watchdog_s", 0.2).value),
        )
        self._transport = SerialTransport(port, baud, parity="N")
        self.loop = GripperLoop(PGEAGripper(self._transport, slave=slave), cfg)
        self.get_logger().info(f"{self.side}: {port} @ {baud}，从站 {slave}，{self.rate_hz} Hz；"
                               f"降力 {cfg.derate_c} ℃ / 松开 {cfg.release_c} ℃")

        ns = f"/{self.side}/gripper"
        self.pub = self.create_publisher(GripperState, f"{ns}/state", 10)
        latest = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(GripperCommand, f"{ns}/command", self._on_command, latest)
        self.create_subscription(SafetyStatus, "/safety/status", self._on_safety, 10)
        self.create_service(Trigger, f"{ns}/disable", self._srv_disable)
        self.create_service(Trigger, f"{ns}/enable", self._call_srv(lambda g: g.enable(), "已使能"))
        self.create_service(Trigger, f"{ns}/initialize",
                            self._call_srv(lambda g: g.initialize(wait_s=5.0), "初始化完成", timeout=8.0))
        self.create_service(Trigger, f"{ns}/clear_error", self._call_srv(lambda g: g.clear_error(), "已清错"))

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

    def _srv_disable(self, _req, resp):
        self.loop.request_disable()
        resp.success, resp.message = True, "断使能已提交（下一周期先锁存再写 0x050F=0）"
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
        self.pub.publish(msg)

    def destroy_node(self) -> bool:
        self._stop.set()
        self._thread.join(timeout=1.0)
        self._transport.close()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PGEANode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
