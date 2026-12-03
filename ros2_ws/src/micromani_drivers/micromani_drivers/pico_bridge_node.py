"""PICO 4 桥接节点（薄壳，逻辑在 micromani_hw.runtime.xr_bridge）。

数据通路（现成方案，不自造）：PICO 上的 XRoboToolkit App → 本机 XRoboToolkit-PC-Service → xrobotoolkit_sdk。
  发布  /pico/state   micromani_msgs/XrState（只在 SDK 时间戳前进时发布，频率跟随头显，约 72–90 Hz）

参数：
  rate_hz        轮询 SDK 的频率（默认 120，高于头显帧率，避免漏帧）
  stale_s        超过此时间没有新帧，connected=false（默认 0.5）
  sdk_module     SDK 模块名（默认 xrobotoolkit_sdk；测试 / 无头显演示用 micromani_hw.xr_sim）
"""
from __future__ import annotations

import importlib
import signal
import sys

import rclpy
from geometry_msgs.msg import Pose
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node

from micromani_hw.runtime.xr_bridge import ControllerFrame, XrBridge
from micromani_msgs.msg import XrController, XrState

INSTALL_HINT = ("找不到 XRoboToolkit 的 Python SDK。安装：在项目 venv 里 pip install xrobotoolkit-sdk；"
                "另需本机安装并运行 XRoboToolkit-PC-Service，头显上运行 XRoboToolkit App（见 docs/PICO4_XRoboToolkit.md）")


def _pose(p) -> Pose:
    m = Pose()
    m.position.x, m.position.y, m.position.z = p[0], p[1], p[2]
    m.orientation.x, m.orientation.y, m.orientation.z, m.orientation.w = p[3], p[4], p[5], p[6]
    return m


def _controller(c: ControllerFrame) -> XrController:
    m = XrController(tracked=c.tracked, trigger=float(c.trigger), grip=float(c.grip),
                     primary_button=c.primary, secondary_button=c.secondary, menu_button=c.menu,
                     joystick_click=c.joystick_click)
    m.pose = _pose(c.pose)
    m.joystick = [float(c.joystick[0]), float(c.joystick[1])]
    return m


class PicoBridgeNode(Node):
    def __init__(self) -> None:
        super().__init__("pico_bridge")
        rate_hz = float(self.declare_parameter("rate_hz", 120.0).value)
        stale_s = float(self.declare_parameter("stale_s", 0.5).value)
        module = self.declare_parameter("sdk_module", "xrobotoolkit_sdk").value
        try:
            self.sdk = importlib.import_module(module)
        except ImportError as exc:
            self.get_logger().fatal(f"{INSTALL_HINT}（{exc}）")
            raise
        self.sdk.init()
        self.bridge = XrBridge(self.sdk, stale_s=stale_s)
        self.pub = self.create_publisher(XrState, "/pico/state", 10)
        self._was_connected = False
        self.create_timer(1.0 / rate_hz, self._on_timer)
        self.get_logger().info(f"PICO 桥接：SDK {module}，轮询 {rate_hz} Hz，{stale_s} s 无新帧视为断开")

    def _on_timer(self) -> None:
        frame = self.bridge.poll()
        connected = self.bridge.connected
        if connected != self._was_connected:
            if connected:                       # rclpy 要求同一调用点日志级别固定，分开写
                self.get_logger().info("PICO 数据已连上")
            else:
                self.get_logger().warn("PICO 数据中断（时间戳不再前进）")
            self._was_connected = connected
        if frame is None:
            return
        msg = XrState(connected=connected, battery_percent=-1)
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "xr_world"
        msg.left, msg.right = _controller(frame.left), _controller(frame.right)
        msg.headset = _pose(frame.headset)
        self.pub.publish(msg)

    def destroy_node(self) -> bool:
        try:
            self.sdk.close()
        except Exception:  # noqa: BLE001
            pass
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    try:
        node = PicoBridgeNode()
    except ImportError:
        rclpy.shutdown()
        sys.exit(2)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
