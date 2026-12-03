"""六维力模拟节点（无硬件演示用；真机由 HKVL-36A 节点发布同名话题，B-29）。

  发布  /<hw>/force/wrench   geometry_msgs/WrenchStamped（N、N·m），rate_hz（默认 100）
参数：
  sides            硬件侧列表（默认 hw_left、hw_right）
  rate_hz          发布频率
  spike_side       周期性出现 Fz 尖峰的一侧（演示力超限提醒；空串 = 不出现）
  spike_period_s   尖峰周期（默认 15 s），每次约 0.4 s、峰值 −3.6 N（超过旧平台 fzWarnN = 3 N）
"""
from __future__ import annotations

import math
import random
import signal
import time

import rclpy
from geometry_msgs.msg import WrenchStamped
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data


class ForceSimNode(Node):
    def __init__(self) -> None:
        super().__init__("force_sim")
        self.sides = list(self.declare_parameter("sides", ["hw_left", "hw_right"]).value)
        rate = float(self.declare_parameter("rate_hz", 100.0).value)
        self.spike_side = self.declare_parameter("spike_side", "hw_right").value
        self.period = float(self.declare_parameter("spike_period_s", 15.0).value)
        self.pubs = {s: self.create_publisher(WrenchStamped, f"/{s}/force/wrench", qos_profile_sensor_data) for s in self.sides}
        self.t0 = time.monotonic()
        self.create_timer(1.0 / rate, self._tick)
        self.get_logger().info(f"六维力模拟：{self.sides}，{rate} Hz，尖峰侧 {self.spike_side or '无'}")

    def _tick(self) -> None:
        t = time.monotonic() - self.t0
        stamp = self.get_clock().now().to_msg()
        for k, side in enumerate(self.sides):
            ph = k * 1.7
            m = WrenchStamped()
            m.header.stamp, m.header.frame_id = stamp, f"{side}_hkvl"
            f, q = m.wrench.force, m.wrench.torque
            f.x = 0.30 * math.sin(0.9 * t + ph) + random.gauss(0, 0.01)
            f.y = -0.20 + 0.15 * math.sin(0.6 * t + ph) + random.gauss(0, 0.01)
            f.z = -0.40 + 0.12 * math.sin(1.3 * t + ph) + random.gauss(0, 0.015)
            if side == self.spike_side and self.period > 0:
                d = (t % self.period) - self.period * 0.8
                f.z -= 3.2 * math.exp(-(d * d) / (2 * 0.12 ** 2))
            q.x = 0.004 * math.sin(1.1 * t + ph) + random.gauss(0, 0.0002)
            q.y = -0.002 + 0.003 * math.sin(0.7 * t + ph)
            q.z = 0.0015 * math.sin(1.9 * t + ph)
            self.pubs[side].publish(m)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ForceSimNode()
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
