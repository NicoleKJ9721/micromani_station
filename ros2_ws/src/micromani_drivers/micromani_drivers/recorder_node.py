"""录制节点（M4，薄壳；对齐 / 组帧 / episode 状态机在 micromani_hw.recording.core）。

录制的开始 / 停止跟随安全监督：/safety/status 进入 RECORDING 即开始一条，离开（停止录制、停止遥操作、急停）即收尾，
片段进入 PENDING，等操作者保存或丢弃（同旧平台：手动开始、手动停止、停止后决定保存与否）。
LeRobot 写盘在独立进程（.venv-lerobot 的 Python 3.12，tools/lerobot_writer.py），本节点只负责对齐组帧并经管道送帧。

  订阅  /safety/status、/<hw>/arm/state、/<hw>/gripper/state、/<hw>/arm/target、/<hw>/gripper/command、
        /<hw>/force/wrench（geometry_msgs/WrenchStamped，N / N·m）
  发布  /recorder/status                micromani_msgs/RecorderStatus（status_hz，默认 10）
  服务  /recorder/set_dataset           micromani_msgs/SetDataset（打开 / 新建数据集，或只改任务描述）
        /recorder/save_episode          std_srvs/Trigger
        /recorder/discard_episode       std_srvs/Trigger

参数：
  config           config/sides.yaml（必填；左右映射、轴映射、力提醒阈值）
  dataset_root     数据集根目录（默认 ~/micromani_datasets）
  dataset / task   启动时自动打开的数据集与任务（dataset 为空则等界面设置）
  writer_python    LeRobot 环境的 Python（默认 <仓库>/.venv-lerobot/bin/python）
  writer_script    写入进程脚本（默认 <仓库>/tools/lerobot_writer.py）
  fps              30（同旧平台）
  record_force     true（false 时力特征填 0，并在 appstation_info 注明）
  video_codec      h264（同旧平台默认；4K 显微实时编码吃力时改 h264_nvenc，用 RTX 4070 硬件编码）
相机：sides.yaml cameras 里已接入且 record 为真的相机进数据集（observation.images.<key>，尺寸即配置尺寸），
      图像从 camera_node 的共享内存帧环按帧时刻挑选，开始录制时任一路 1 s 内无新帧则拒绝本条。
  status_hz        10
质检（B-32）：保存时按旧平台规则给出 接受 / 复核 / 重录 建议（micromani_hw.recording.quality），整条记录追加到
      数据集 meta/episodes.jsonl；“起点偏离工作原点”用录制开始时网关记录的工作原点（work_origin.json）。
"""
from __future__ import annotations

import signal
import threading
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import WrenchStamped
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_srvs.srv import Trigger

from micromani_hw.config import load, overrides_path
from micromani_hw.runtime.origin import OriginStore
from micromani_hw.recording.core import ERROR, IDLE, PENDING, RECORDING, RecorderConfig, RecorderCore
from micromani_hw.recording.writer_client import SubprocessWriter
from micromani_msgs.msg import ArmState, ArmTarget, GripperCommand, GripperState, RecorderStatus, SafetyStatus
from micromani_msgs.srv import SetDataset

STATE_CODE = {IDLE: RecorderStatus.IDLE, RECORDING: RecorderStatus.RECORDING, PENDING: RecorderStatus.PENDING,
              ERROR: RecorderStatus.ERROR}


class RecorderNode(Node):
    def __init__(self) -> None:
        super().__init__("recorder")
        cfg_path = Path(self.declare_parameter("config", "").value).expanduser()
        if not cfg_path.is_file():
            raise RuntimeError(f"recorder：找不到配置文件 {cfg_path}（参数 config）")
        repo = cfg_path.resolve().parent.parent
        self.root = str(Path(self.declare_parameter("dataset_root", "~/micromani_datasets").value).expanduser())
        dataset = self.declare_parameter("dataset", "").value
        task = self.declare_parameter("task", "").value
        py = self.declare_parameter("writer_python", str(repo / ".venv-lerobot" / "bin" / "python")).value
        script = self.declare_parameter("writer_script", str(repo / "tools" / "lerobot_writer.py")).value
        fps = int(self.declare_parameter("fps", 30).value)
        record_force = bool(self.declare_parameter("record_force", True).value)
        status_hz = float(self.declare_parameter("status_hz", 10.0).value)
        vcodec = str(self.declare_parameter("video_codec", "h264").value)

        station = load(cfg_path)
        safety = station.nodes.get("safety_supervisor", {})
        warn = tuple(float(v) for v in [*safety.get("force_warn_n", [2.0, 2.0, 3.0]),
                                        *safety.get("moment_warn_nm", [0.02, 0.02, 0.02])])
        log_dir = Path(self.root) / ".logs"

        def factory() -> SubprocessWriter:
            return SubprocessWriter(py, script, str(log_dir / f"lerobot_writer_{time.strftime('%Y%m%d')}.log"))

        cams = tuple((c.key, c.width, c.height) for c in station.recorded_cameras())
        origin_file = overrides_path(cfg_path).with_name("work_origin.json")     # 网关“工作原点”写的同一个文件

        def origins() -> dict:
            st = OriginStore(origin_file)
            return {hw: st.get(hw)["current"] for hw in station.arms}

        self.core = RecorderCore(station, RecorderConfig(fps=fps, record_force=record_force, force_warn_n=warn,
                                                         cameras=cams, video_codec=vcodec), factory,
                                 origin_provider=origins)
        self.core.root = self.root           # 未打开数据集时界面也显示实际根目录
        self._op = threading.Lock()          # 状态机 / 写入进程操作串行化；数据回调只进线程安全的缓冲，不拿这把锁
        self._prev_rec: bool | None = None

        data = ReentrantCallbackGroup()
        mono = time.monotonic
        c = self.core
        self.create_subscription(SafetyStatus, "/safety/status", self._on_safety, 10,
                                 callback_group=MutuallyExclusiveCallbackGroup())
        for hw in station.arms:
            self.create_subscription(ArmState, f"/{hw}/arm/state", lambda m, h=hw: c.on_arm(h, mono(), {
                "cmd_pos": list(m.cmd_pos), "cmd_pulses": list(m.cmd_pulses), "enc_pos": list(m.enc_pos),
                "encoder_raw": list(m.encoder_raw), "following_error": list(m.following_error), "online": m.online}),
                10, callback_group=data)
            self.create_subscription(GripperState, f"/{hw}/gripper/state", lambda m, h=hw: c.on_gripper(h, mono(), {
                "opening_mm": m.opening_mm, "position_permille": m.position_permille, "current_raw": m.current_raw,
                "temperature_c": m.temperature_c, "grip_state": m.grip_state, "thermal_state": m.thermal_state,
                "usable": bool(m.online and m.initialized and m.grip_state != GripperState.GRIP_NOT_INITIALIZED)}),
                10, callback_group=data)
            self.create_subscription(ArmTarget, f"/{hw}/arm/target",
                                     lambda m, h=hw: c.on_arm_target(h, mono(), list(m.position))
                                     if m.mode == ArmTarget.MODE_ABSOLUTE else None, 10, callback_group=data)
            self.create_subscription(GripperCommand, f"/{hw}/gripper/command",
                                     lambda m, h=hw: c.on_gripper_cmd(h, mono(), m.opening_mm), 10, callback_group=data)
            self.create_subscription(WrenchStamped, f"/{hw}/force/wrench", lambda m, h=hw: c.on_force(h, mono(), [
                m.wrench.force.x, m.wrench.force.y, m.wrench.force.z,
                m.wrench.torque.x, m.wrench.torque.y, m.wrench.torque.z]), qos_profile_sensor_data, callback_group=data)

        self.pub = self.create_publisher(RecorderStatus, "/recorder/status", 10)
        svc = ReentrantCallbackGroup()
        self.create_service(SetDataset, "/recorder/set_dataset", self._srv_set_dataset, callback_group=svc)
        self.create_service(Trigger, "/recorder/save_episode", lambda q, r: self._trigger(r, c.save), callback_group=svc)
        self.create_service(Trigger, "/recorder/discard_episode", lambda q, r: self._trigger(r, c.discard),
                            callback_group=svc)
        self.create_timer(1.0 / fps, self._tick, callback_group=MutuallyExclusiveCallbackGroup())
        self.create_timer(1.0 / status_hz, self._publish, callback_group=MutuallyExclusiveCallbackGroup())
        self.get_logger().info(f"录制节点：数据集根目录 {self.root}，{fps} Hz，相机 {[c[0] for c in cams] or '无'}"
                               f"（{vcodec}），写入进程 {py}")
        if dataset:
            threading.Thread(target=self._open_initial, args=(dataset, task), daemon=True).start()

    def _open_initial(self, dataset: str, task: str) -> None:
        with self._op:
            ok, msg = self.core.set_dataset(self.root, dataset, task)
        (self.get_logger().info if ok else self.get_logger().error)(msg)

    # ------------------------------------------------------------ 回调
    def _on_safety(self, msg: SafetyStatus) -> None:
        rec = int(msg.state) == SafetyStatus.RECORDING
        if rec == self._prev_rec:
            return
        self._prev_rec = rec
        now = time.monotonic()
        with self._op:
            before = self.core.state
            self.core.on_recording_state(rec, now)
            after, text = self.core.state, self.core.message
        if before != after or (rec and after != RECORDING):
            (self.get_logger().info if after != ERROR else self.get_logger().error)(f"录制：{text}")

    def _tick(self) -> None:
        if self.core.state != RECORDING:
            return
        with self._op:
            self.core.tick(time.monotonic())
            if self.core.state == ERROR:
                self.get_logger().error(self.core.message)

    def _trigger(self, resp, fn):
        with self._op:
            ok, msg = fn()
        resp.success, resp.message = bool(ok), msg
        self.get_logger().info(f"录制：{msg}")
        return resp

    def _srv_set_dataset(self, req: SetDataset.Request, resp: SetDataset.Response):
        root = str(Path(req.root).expanduser()) if req.root else self.root
        with self._op:
            ok, msg = self.core.set_dataset(root, req.name, req.task)
        resp.success, resp.message = bool(ok), msg
        (self.get_logger().info if ok else self.get_logger().warning)(f"录制：{msg}")
        return resp

    def _publish(self) -> None:
        s = self.core.status()
        m = RecorderStatus()
        m.header.stamp = self.get_clock().now().to_msg()
        m.state = STATE_CODE[s["state"]]
        m.message, m.writer_ready = s["message"], bool(s["writer_ready"])
        m.dataset_root, m.dataset, m.task = s["root"], s["dataset"], s["task"]
        m.frames, m.elapsed_s = int(s["frames"]), float(s["elapsed_s"])
        span = s["elapsed_s"] - (self.core.cfg.alignment_delay_s if s["state"] == RECORDING else 0.0)   # 组帧滞后对齐延迟
        m.measured_fps = float(s["frames"] / span) if span > 0.3 else 0.0
        m.alignment_exceptions, m.force_alarm_frames = int(s["alignment_exceptions"]), int(s["force_alarm_frames"])
        m.saved_episodes, m.total_frames = int(s["saved_episodes"]), int(s["total_frames"])
        self.pub.publish(m)

    def destroy_node(self) -> bool:
        with self._op:
            self.core.close()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RecorderNode()
    executor = MultiThreadedExecutor(num_threads=6)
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
