"""相机节点（薄壳；采集与帧环在 micromani_hw.camera）。一个节点管 sides.yaml 里所有已接入的相机，每路一个采集线程。

  写    /dev/shm/micromani_cam_<key>      共享内存帧环（RGB，主机单调时钟时刻），录制与网页预览直接读
  发布  /camera/<key>/status              micromani_msgs/CameraStatus（2 Hz）
参数：
  config        config/sides.yaml（必填；cameras 段）
  only          只起这些相机（空 = 全部已接入的）
退出时删除帧环文件。
"""
from __future__ import annotations

import math
import signal
from pathlib import Path

import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node

from micromani_hw.config import CAMERA_KEYS, load, overrides_path
from micromani_hw.camera.source import CameraWorker
from micromani_hw.camera.v4l2ctl import CameraControlStore, set_controls
from micromani_msgs.msg import CameraStatus


class CameraNode(Node):
    def __init__(self) -> None:
        super().__init__("camera_node")
        cfg_path = Path(self.declare_parameter("config", "").value).expanduser()
        only = [k for k in self.declare_parameter("only", [""]).value if k]
        if not cfg_path.is_file():
            raise RuntimeError(f"camera_node：找不到配置文件 {cfg_path}（参数 config）")
        cams = load(cfg_path).cameras
        self._controls_path = overrides_path(cfg_path).with_name("camera_controls.json")
        self.workers: dict[str, CameraWorker] = {}
        for i, key in enumerate(CAMERA_KEYS):
            c = cams.get(key)
            if c is None or not c.connected or (only and key not in only):
                continue
            self.workers[key] = CameraWorker(c, seed=i, on_open=self._apply_controls).start()
            self.get_logger().info(f"相机 {key}：{c.device}，{c.width}×{c.height} @ {c.fps:g} Hz，帧环 {c.slots()} 槽")
        if not self.workers:
            self.get_logger().warning("没有已接入的相机（sides.yaml cameras.*.device 全为空）")
        self.pubs = {k: self.create_publisher(CameraStatus, f"/camera/{k}/status", 10) for k in self.workers}
        self._prev_online: dict[str, bool] = {}
        self.create_timer(0.5, self._publish)

    def _apply_controls(self, c) -> None:
        """相机（重新）打开后，下发网页保存的控件值（camera_controls.json，每次现读）。"""
        values = CameraControlStore(self._controls_path).get(c.key)
        if not values:
            return
        errors = set_controls(c.device, values)
        if errors:
            self.get_logger().warning(f"相机 {c.key} 控件下发部分失败：{'；'.join(errors)}")
        else:
            self.get_logger().info(f"相机 {c.key} 已下发保存的控件：{values}")

    def _publish(self) -> None:
        stamp = self.get_clock().now().to_msg()
        for key, w in self.workers.items():
            s = w.stats()
            m = CameraStatus()
            m.header.stamp = stamp
            m.key, m.device, m.online, m.record = key, s["device"], bool(s["online"]), bool(s["record"])
            m.width, m.height, m.fps_target, m.fps = s["width"], s["height"], float(s["fps_target"]), float(s["fps"])
            m.frame_age_s = float(s["frame_age_s"]) if math.isfinite(s["frame_age_s"]) else -1.0
            m.frames, m.reconnects, m.error, m.ring_path = int(s["frames"]), int(s["reconnects"]), s["error"], s["ring"]
            self.pubs[key].publish(m)
            if self._prev_online.get(key) != m.online:
                if m.online:
                    self.get_logger().info(f"相机 {key} 已出图")
                elif key in self._prev_online:
                    self.get_logger().warning(f"相机 {key} 断流：{m.error or '无新帧'}")
                self._prev_online[key] = m.online

    def destroy_node(self) -> bool:
        for w in self.workers.values():
            w.stop()
        return super().destroy_node()


def _sigterm(*_a) -> None:
    raise KeyboardInterrupt                      # launch 升级到 SIGTERM 时也走正常收尾（删除帧环文件，4K 环约 600 MB）


def main(args=None) -> None:
    rclpy.init(args=args)
    signal.signal(signal.SIGTERM, _sigterm)
    node = CameraNode()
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
