"""HKVL-36A 六维力节点（一侧一个；薄壳，协议 / 去皮 / 低通在 micromani_hw.hkvl）。

  发布  /<side>/force/wrench     geometry_msgs/WrenchStamped（N、N·m；去皮 + 方向校准 + 10 Hz 低通），publish_hz
        /<side>/force/status     micromani_msgs/ForceStatus（2 Hz；帧率、CRC 错误、零点、最新未滤波值、去皮结果）
  服务  /<side>/force/tare       std_srvs/Trigger（两段式去皮，约 0.5 s；传感器须静止、不受力）
参数：side、port、baud（1000000）、axis_sign（6 × ±1）、lowpass_cutoff_hz（10）、publish_hz（200）、
      tare_samples（200..1000，默认 200）、reconnect_s（2）
读线程持续读串口（传感器 1 kHz 主动上传），断开自动重连；/force/wrench 只在有新帧时发布，断流时不发（界面变灰）。
"""
from __future__ import annotations

import signal
import threading
import time

import rclpy
from geometry_msgs.msg import WrenchStamped
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_srvs.srv import Trigger

from micromani_hw.hkvl.sensor import HkvlSensor
from micromani_drivers.live_params import attach_live_params, in_range, sign6
from micromani_msgs.msg import ForceStatus


class HkvlNode(Node):
    def __init__(self) -> None:
        super().__init__("hkvl_node")
        p = lambda name, default: self.declare_parameter(name, default).value      # noqa: E731
        self.side = p("side", "hw_left")
        self.port = p("port", "")
        self.baud = int(p("baud", 1_000_000))
        sign = [float(x) for x in p("axis_sign", [1.0] * 6)]
        cutoff = float(p("lowpass_cutoff_hz", 10.0))
        publish_hz = float(p("publish_hz", 200.0))
        self.tare_samples = int(p("tare_samples", 200))
        self.reconnect_s = float(p("reconnect_s", 2.0))
        self.sensor = HkvlSensor(sign, cutoff)
        self.connected = False
        self.error = ""
        self.tare_message = ""
        self._last_pub_t = 0.0
        self._stop = threading.Event()
        frame = f"{self.side}_hkvl"
        self.frame_id = frame
        self.pub = self.create_publisher(WrenchStamped, f"/{self.side}/force/wrench", qos_profile_sensor_data)
        self.status_pub = self.create_publisher(ForceStatus, f"/{self.side}/force/status", 10)
        self.create_service(Trigger, f"/{self.side}/force/tare", self._srv_tare, callback_group=ReentrantCallbackGroup())
        self.create_timer(1.0 / publish_hz, self._publish, callback_group=MutuallyExclusiveCallbackGroup())
        self.create_timer(0.5, self._status, callback_group=MutuallyExclusiveCallbackGroup())
        attach_live_params(self, {"lowpass_cutoff_hz": self._set_cutoff, "axis_sign": self._set_sign},
                           {"lowpass_cutoff_hz": in_range(0.0, 500.0), "axis_sign": sign6})
        self._reader = threading.Thread(target=self._read_loop, name=f"hkvl_{self.side}", daemon=True)
        self._reader.start()
        self.get_logger().info(f"HKVL {self.side}：{self.port} @ {self.baud}，方向 {sign}，低通 {cutoff:g} Hz，"
                               f"发布 {publish_hz:g} Hz")

    def _set_cutoff(self, v) -> None:
        self.sensor.set_lowpass(float(v))

    def _set_sign(self, v) -> None:
        self.sensor.set_axis_sign([float(x) for x in v])

    # ------------------------------------------------------------ 读线程
    def _read_loop(self) -> None:
        import serial                                       # noqa: PLC0415
        ser = None
        while not self._stop.is_set():
            if ser is None:
                try:
                    ser = serial.Serial(self.port, self.baud, timeout=0.02)
                    ser.reset_input_buffer()
                    self.sensor.parser.reset()
                    self.error = ""
                    self.get_logger().info(f"HKVL {self.side} 串口已打开")
                except (serial.SerialException, OSError, ValueError) as exc:
                    if self.error != str(exc):
                        self.get_logger().warning(f"HKVL {self.side} 打不开 {self.port}：{exc}（{self.reconnect_s:g} s 后重试）")
                    self.error, self.connected = str(exc), False
                    self._stop.wait(self.reconnect_s)
                    continue
            try:
                data = ser.read(max(28, ser.in_waiting or 0))
            except (serial.SerialException, OSError) as exc:
                self.error, self.connected = f"读串口失败：{exc}", False
                self.sensor.cancel_tare("去皮中断：串口断开")
                self.get_logger().error(f"HKVL {self.side} {self.error}")
                try:
                    ser.close()
                except Exception:  # noqa: BLE001
                    pass
                ser = None
                self._stop.wait(self.reconnect_s)
                continue
            now = time.monotonic()
            if data:
                self.sensor.feed(data, now)
            else:
                self.sensor.check_timeout(now)
        if ser is not None:
            ser.close()

    # ------------------------------------------------------------ 发布
    def _publish(self) -> None:
        s = self.sensor.latest
        if s is None or s.t == self._last_pub_t:
            return
        self._last_pub_t = s.t
        m = WrenchStamped()
        m.header.stamp, m.header.frame_id = self.get_clock().now().to_msg(), self.frame_id
        f = s.filtered
        m.wrench.force.x, m.wrench.force.y, m.wrench.force.z = f[0], f[1], f[2]
        m.wrench.torque.x, m.wrench.torque.y, m.wrench.torque.z = f[3], f[4], f[5]
        self.pub.publish(m)

    def _status(self) -> None:
        now = time.monotonic()
        s = self.sensor.latest
        age = now - s.t if s is not None else -1.0
        was = self.connected
        self.connected = not self.error and s is not None and age < 0.5
        if was and not self.connected:
            self.get_logger().warning(f"HKVL {self.side} 断流（{age:.1f} s 无有效帧）")
        st = self.sensor.parser.stats
        job = self.sensor.tare_job
        m = ForceStatus()
        m.header.stamp = self.get_clock().now().to_msg()
        m.side, m.port, m.connected = self.side, self.port, self.connected
        m.sample_hz, m.sample_age_s = float(self.sensor.sample_hz(now)), float(age)
        m.valid_frames, m.crc_errors = st.valid_frames, st.crc_errors
        m.non_finite_frames, m.resync_bytes = st.non_finite_frames, st.resync_bytes
        m.tare_bias = [float(v) for v in self.sensor.bias]
        m.tared = [float(v) for v in (s.tared if s is not None else [0.0] * 6)]
        m.tare_active = job is not None and not job.done.is_set()
        m.tare_message, m.error = self.tare_message, self.error
        self.status_pub.publish(m)

    def _srv_tare(self, _req, resp):
        if not self.connected:
            resp.success, resp.message = False, f"传感器未连接（{self.error or '无数据'}）"
            return resp
        try:
            job = self.sensor.start_tare(self.tare_samples, time.monotonic())
        except (RuntimeError, ValueError) as exc:
            resp.success, resp.message = False, str(exc)
            return resp
        if not job.done.wait(5.0):
            self.sensor.cancel_tare("去皮超时")
        resp.success, resp.message = job.ok, job.message or "去皮超时"
        self.tare_message = resp.message
        (self.get_logger().info if job.ok else self.get_logger().warning)(f"HKVL {self.side} {resp.message}")
        return resp

    def destroy_node(self) -> bool:
        self._stop.set()
        self._reader.join(timeout=2.0)
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = HkvlNode()
    executor = MultiThreadedExecutor(num_threads=3)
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