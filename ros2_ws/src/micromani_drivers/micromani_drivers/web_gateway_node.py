"""Web 网关节点（薄壳，HTTP / WebSocket 逻辑在 micromani_hw.web.gateway）。

  订阅  /safety/status、/teleop/status、/pico/state、/<hw>/arm/state、/<hw>/gripper/state、
        /<hw>/gripper/command（曲线的指令虚线）、/<hw>/force/wrench（geometry_msgs/WrenchStamped，N / N·m）、
        /recorder/status、/camera/<key>/status
  读    /dev/shm/micromani_cam_<key>（相机帧环，网页预览 /api/camera/<key>/mjpeg）
  调用  /safety/*、/<hw>/gripper/*、/<hw>/arm/stop、/recorder/save_episode|discard_episode（std_srvs/Trigger，白名单见 gateway.py）
        /recorder/set_dataset（micromani_msgs/SetDataset）
        /<hw>/arm/move（MoveAxes）、/<hw>/arm/home（Home）、/<hw>/arm/probe（Trigger）——手动面板（B-30）
  服务  http://<host>:<port>/        Web 界面（web/dist）
        ws://<host>:<port>/ws        状态快照（push_hz，默认 10 Hz）

参数：
  config         config/sides.yaml 路径（必填；左右映射、轴名、软限位都从这里来）
  static_dir     前端构建产物目录（默认 <config 所在仓库>/web/dist）
  host / port    默认 0.0.0.0 / 8080（实验室内网访问；无鉴权，不要暴露到公网）
  compat_port    旧前端兼容层端口（默认 18082 = 旧前端默认连的端口；0 = 不开），见 web/compat.py
  push_hz        WebSocket 推送频率（默认 20；前端据此画 10 s 曲线）
  recording_available  录制节点（M4）是否已接入，界面据此启用“开始录制”
"""
from __future__ import annotations

import json
import signal
import threading
import time
from collections import deque
from pathlib import Path
from typing import Any

import rclpy
import uvicorn
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from geometry_msgs.msg import WrenchStamped
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rosidl_runtime_py.convert import message_to_ordereddict
from std_srvs.srv import Trigger

from micromani_hw.config import load
from micromani_hw.runtime.manual import ManualCore, manual_config
from micromani_hw.camera.v4l2ctl import CameraControls, CameraControlStore
from micromani_hw.runtime.memory import MemoryStore
from micromani_hw.runtime.origin import OriginStore
from micromani_hw.web.compat import create_compat_app
from micromani_hw.web.datasets import DatasetStore
from micromani_hw.settings import SettingsStore
from micromani_hw.web.gateway import (ARM_ACTIONS, FORCE_ACTIONS, GRIPPER_ACTIONS, RECORDER_ACTIONS, SAFETY_ACTIONS, EventLog,
                                      Previewer, create_app, web_config)
from micromani_msgs.msg import (ArmState, CameraStatus, ForceStatus, GripperCommand, GripperState, RecorderStatus, SafetyStatus,
                                TeleopStatus, XrState)
from micromani_msgs.srv import GripperMove, Home, JsonCall, MoveAxes, SetDataset
from rcl_interfaces.srv import SetParameters
from rclpy.parameter import Parameter

STATE_NAME = {SafetyStatus.OFFLINE: "OFFLINE", SafetyStatus.READY: "READY", SafetyStatus.ARMED: "ARMED",
              SafetyStatus.TELEOP: "TELEOP", SafetyStatus.RECORDING: "RECORDING",
              SafetyStatus.ESTOP_LATCHED: "ESTOP_LATCHED"}
STATE_CN = {0: "设备未就绪", 1: "就绪", 2: "已使能", 3: "遥操作中", 4: "录制中", 5: "急停锁存"}
HW_CN = {"hw_left": "硬件左臂", "hw_right": "硬件右臂"}
REC_NAME = {RecorderStatus.IDLE: "IDLE", RecorderStatus.RECORDING: "RECORDING", RecorderStatus.PENDING: "PENDING",
            RecorderStatus.ERROR: "ERROR"}


def _plain(msg, drop: tuple[str, ...] = ()) -> dict[str, Any]:
    d = dict(message_to_ordereddict(msg))
    for k in ("header", *drop):
        d.pop(k, None)
    return d


def _wrench(msg: WrenchStamped) -> dict[str, Any]:
    f, m = msg.wrench.force, msg.wrench.torque           # N、N·m → 界面单位 mN、mN·m（同旧平台 formatForceReadout）
    return {"values": [f.x * 1e3, f.y * 1e3, f.z * 1e3, m.x * 1e3, m.y * 1e3, m.z * 1e3]}


def _xr(msg: XrState) -> dict[str, Any]:
    hand = lambda c: {"tracked": c.tracked, "trigger": c.trigger, "grip": c.grip,  # noqa: E731
                      "joystick": [float(v) for v in c.joystick], "primary_button": c.primary_button,
                      "secondary_button": c.secondary_button}
    return {"connected": msg.connected, "battery_percent": msg.battery_percent,
            "left": hand(msg.left), "right": hand(msg.right)}


FORCE_BUF_LEN = 200 * 125                        # 200 Hz × 约 2 分钟（/api/force/*/stats|export 最多 120 s）


class WebGatewayNode(Node):
    def __init__(self) -> None:
        super().__init__("web_gateway")
        cfg_path = Path(self.declare_parameter("config", "").value).expanduser()
        static = self.declare_parameter("static_dir", "").value
        self.host = self.declare_parameter("host", "0.0.0.0").value
        self.port = int(self.declare_parameter("port", 8080).value)
        self.compat_port = int(self.declare_parameter("compat_port", 18082).value)   # 旧前端兼容层（B-35）；0 = 不开
        push_hz = float(self.declare_parameter("push_hz", 20.0).value)
        preview_fps = float(self.declare_parameter("preview_fps", 15.0).value)
        recording = bool(self.declare_parameter("recording_available", False).value)
        if not cfg_path.is_file():
            raise RuntimeError(f"web_gateway：找不到配置文件 {cfg_path}（参数 config）")
        cfg = load(cfg_path)
        static_dir = Path(static).expanduser() if static else cfg_path.resolve().parent.parent / "web" / "dist"
        self.hw_sides = list(cfg.arms)

        self._lock = threading.Lock()
        self._force_lock = threading.Lock()
        self._force_buf: dict[str, deque] = {}
        self._latest: dict[str, tuple[float, Any]] = {}
        self._prev_state: int | None = None
        self._prev_faults: set[str] = set()
        self._prev_online: dict[str, bool] = {}
        self._prev_rec: tuple[int, str] | None = None
        self.events = EventLog()

        latest = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.RELIABLE)
        sub = lambda typ, topic, key: self.create_subscription(  # noqa: E731
            typ, topic, lambda m, k=key: self._store(k, m), latest)
        self.create_subscription(SafetyStatus, "/safety/status", self._on_safety, 10)
        sub(TeleopStatus, "/teleop/status", "teleop")
        sub(XrState, "/pico/state", "xr")
        self.create_subscription(RecorderStatus, "/recorder/status", self._on_recorder, latest)
        self.cam_keys = [k for k, c in cfg.cameras.items() if c.connected]
        for k in self.cam_keys:
            sub(CameraStatus, f"/camera/{k}/status", f"camera/{k}")
        for hw in self.hw_sides:
            sub(ArmState, f"/{hw}/arm/state", f"arm/{hw}")
            sub(GripperState, f"/{hw}/gripper/state", f"gripper/{hw}")
            sub(GripperCommand, f"/{hw}/gripper/command", f"grip_cmd/{hw}")
            self.create_subscription(WrenchStamped, f"/{hw}/force/wrench",
                                     lambda m, h=hw: self._on_wrench(h, m), qos_profile_sensor_data)
            sub(ForceStatus, f"/{hw}/force/status", f"force_status/{hw}")

        # 所有白名单服务的客户端在启动时建好（HTTP 线程里只调用、不创建，避免与执行器并发建实体）
        group = ReentrantCallbackGroup()
        names = [f"/safety/{n}" for n in SAFETY_ACTIONS]
        names += [f"/{hw}/gripper/{n}" for hw in self.hw_sides for n in GRIPPER_ACTIONS]
        names += [f"/{hw}/arm/{n}" for hw in self.hw_sides for n in (*ARM_ACTIONS, "probe")]
        names += [f"/{hw}/force/{n}" for hw in self.hw_sides for n in FORCE_ACTIONS]
        names += [f"/recorder/{n}" for n in RECORDER_ACTIONS.values()]
        self._trigger_clients = {n: self.create_client(Trigger, n, callback_group=group) for n in names}
        self._dataset_client = self.create_client(SetDataset, "/recorder/set_dataset", callback_group=group)
        self._move_clients = {hw: self.create_client(MoveAxes, f"/{hw}/arm/move", callback_group=group) for hw in self.hw_sides}
        self._home_clients = {hw: self.create_client(Home, f"/{hw}/arm/home", callback_group=group) for hw in self.hw_sides}
        manual = ManualCore(cfg.arms, manual_config(cfg))
        self._group = group
        self._param_clients: dict[str, object] = {}
        self._json_clients: dict[str, object] = {}
        settings = SettingsStore(cfg_path)
        origins = OriginStore(settings.path.with_name("work_origin.json"))
        camera_ctl = CameraControls(CameraControlStore(settings.path.with_name("camera_controls.json")),
                                    {k: c.device for k, c in cfg.cameras.items()})
        self._grip_move = {hw: self.create_client(GripperMove, f"/{hw}/gripper/move", callback_group=group)
                           for hw in self.hw_sides}

        try:
            previewer = Previewer()
        except ImportError:                                   # 没有 OpenCV：只是没有预览
            previewer = None
            self.get_logger().warning("没有 OpenCV，相机预览不可用")
        wcfg = web_config(cfg, recording, manual)
        app = create_app(self, wcfg, self.events, static_dir, push_hz, previewer, preview_fps,
                         manual=manual, settings=settings, origins=origins,
                         camera_ctl=camera_ctl, memory=MemoryStore(settings.path.with_name("action_memory.json")),
                         datasets=DatasetStore(cfg.nodes.get("recorder", {}).get("dataset_root", "~/micromani_datasets"),
                                               self._active_dataset))
        ucfg = dict(host=self.host, port=self.port, log_level="warning", lifespan="off")
        try:                                                  # 预览是长连接：退出时最多等 1 s
            server_cfg = uvicorn.Config(app, timeout_graceful_shutdown=1, **ucfg)
        except TypeError:
            server_cfg = uvicorn.Config(app, **ucfg)
        self._server = uvicorn.Server(server_cfg)
        self._http = threading.Thread(target=self._server.run, name="web_gateway_http", daemon=True)
        self._http.start()
        ui = "界面已就绪" if (static_dir / "index.html").is_file() else f"未找到前端 {static_dir}，只提供 /api"
        self.get_logger().info(f"Web 网关：http://{self.host}:{self.port}/（{ui}）")
        self._compat_server = self._compat_http = None
        if self.compat_port > 0:
            compat = create_compat_app(self, cfg, wcfg, self.events, f"http://127.0.0.1:{self.port}", static_dir,
                                       push_hz, on_browser_lost=lambda why: self.events.add("warn", f"旧界面：{why}"))
            ccfg = dict(host=self.host, port=self.compat_port, log_level="warning", lifespan="off")
            try:
                ccfg_obj = uvicorn.Config(compat, timeout_graceful_shutdown=1, **ccfg)
            except TypeError:
                ccfg_obj = uvicorn.Config(compat, **ccfg)
            self._compat_server = uvicorn.Server(ccfg_obj)
            self._compat_http = threading.Thread(target=self._compat_server.run, name="web_gateway_compat",
                                                 daemon=True)
            self._compat_http.start()
            self.get_logger().info(f"旧前端兼容层：http://{self.host}:{self.compat_port}/")
        self.events.add("info", "Web 网关已启动")

    # ------------------------------------------------------------ 订阅
    def _on_wrench(self, hw: str, m: WrenchStamped) -> None:
        self._store(f"force/{hw}", m)
        f, q = m.wrench.force, m.wrench.torque
        with self._force_lock:
            self._force_buf.setdefault(hw, deque(maxlen=FORCE_BUF_LEN)).append(
                (time.monotonic(), [f.x, f.y, f.z, q.x, q.y, q.z]))

    def force_samples(self, hw, seconds):
        cut = time.monotonic() - seconds
        with self._force_lock:
            buf = list(self._force_buf.get(hw, ()))
        return [s for s in buf if s[0] >= cut]

    def _store(self, key: str, msg) -> None:
        now = time.monotonic()
        with self._lock:
            self._latest[key] = (now, msg)
        if key.startswith("camera/"):
            online, prev = bool(msg.online), self._prev_online.get(key)
            if prev is not None and prev != online:
                cam = key.split("/")[1]
                self.events.add("info" if online else "warn", f"相机 {cam}{'已出图' if online else '断流：' + (msg.error or '无新帧')}")
            self._prev_online[key] = online
        if key.startswith(("arm/", "gripper/")):
            online = bool(msg.online)
            prev = self._prev_online.get(key)
            if prev is not None and prev != online:
                kind, hw = key.split("/")
                what = f"{HW_CN.get(hw, hw)}{'滑台' if kind == 'arm' else '夹爪'}"
                self.events.add("info" if online else "warn", f"{what}{'已上线' if online else '离线'}")
            self._prev_online[key] = online

    def _on_safety(self, msg: SafetyStatus) -> None:
        self._store("safety", msg)
        state = int(msg.state)
        if state != self._prev_state:
            text = f"安全状态：{STATE_CN.get(self._prev_state, '—')} → {STATE_CN.get(state, state)}"
            if state == SafetyStatus.ESTOP_LATCHED and msg.last_estop_source:
                text += f"（来源：{msg.last_estop_source}）"
            self.events.add("error" if state == SafetyStatus.ESTOP_LATCHED else "info", text)
            self._prev_state = state
        faults = set(msg.active_faults)
        for f in sorted(faults - self._prev_faults):
            self.events.add("warn", f"故障：{f}")
        for f in sorted(self._prev_faults - faults):
            self.events.add("info", f"故障解除：{f}")
        self._prev_faults = faults

    def _active_dataset(self) -> str:
        with self._lock:
            rec = self._latest.get("recorder")
        return str(rec[1].dataset) if rec is not None else ""

    def _on_recorder(self, msg: RecorderStatus) -> None:
        self._store("recorder", msg)
        key = (int(msg.state), msg.message)
        if self._prev_rec is not None and key[0] != self._prev_rec[0]:
            level = "error" if msg.state == RecorderStatus.ERROR else ("warn" if msg.state == RecorderStatus.PENDING else "info")
            self.events.add(level, f"录制：{msg.message}")
        self._prev_rec = key

    # ------------------------------------------------------------ Backend（gateway 调用，HTTP 线程）
    def snapshot(self) -> dict[str, Any]:
        now = time.monotonic()
        with self._lock:
            latest = dict(self._latest)

        def get(key: str, conv):
            if key not in latest:
                return None
            t, msg = latest[key]
            d = conv(msg)
            d["age_s"] = round(now - t, 3)
            return d

        safety = get("safety", lambda m: {**_plain(m, ("last_estop_time",)), "state_name": STATE_NAME.get(m.state, "?")})
        return {
            "t": time.time(),
            "safety": safety,
            "teleop": get("teleop", _plain),
            "xr": get("xr", _xr),
            "arms": {hw: get(f"arm/{hw}", lambda m: _plain(m, ("cmd_pulses", "encoder_raw"))) for hw in self.hw_sides},
            "grippers": {hw: get(f"gripper/{hw}", _plain) for hw in self.hw_sides},
            "grip_cmd": {hw: get(f"grip_cmd/{hw}", lambda m: {"opening_mm": m.opening_mm}) for hw in self.hw_sides},
            "force": {hw: get(f"force/{hw}", _wrench) for hw in self.hw_sides},
            "force_status": {hw: get(f"force_status/{hw}", _plain) for hw in self.hw_sides},
            "recorder": get("recorder", lambda m: {**_plain(m), "state_name": REC_NAME.get(m.state, "?")}),
            "cameras": {k: get(f"camera/{k}", _plain) for k in self.cam_keys},
            "events": self.events.items(),
        }

    def call_trigger(self, service: str, timeout_s: float) -> tuple[bool, str]:
        cli = self._trigger_clients.get(service)
        if cli is None:
            return False, f"未开放的服务 {service}"
        return self._call(cli, Trigger.Request(), service, timeout_s)

    @staticmethod
    def _call(cli, req, service: str, timeout_s: float) -> tuple[bool, str]:
        if not cli.wait_for_service(timeout_sec=min(0.5, timeout_s)):
            return False, f"服务 {service} 不可用（对应节点未启动？）"
        done = threading.Event()
        fut = cli.call_async(req)
        fut.add_done_callback(lambda _f: done.set())
        if not done.wait(timeout_s):
            cli.remove_pending_request(fut)
            return False, f"{service} 超时（{timeout_s:.0f} s）"
        res = fut.result()
        return bool(res.success), str(res.message)

    def call_move(self, hw, position, axis_mask, velocity, timeout_s):
        cli = self._move_clients.get(hw)
        if cli is None:
            return False, f"没有臂 {hw}"
        req = MoveAxes.Request(axis_mask=int(axis_mask))
        req.position = [float(v) for v in position]
        req.velocity = [float(v) for v in velocity]
        return self._call(cli, req, f"/{hw}/arm/move", timeout_s)

    def call_home(self, hw, axis_mask, timeout_s):
        cli = self._home_clients.get(hw)
        if cli is None:
            return False, f"没有臂 {hw}"
        return self._call(cli, Home.Request(axis_mask=int(axis_mask)), f"/{hw}/arm/home", timeout_s)

    def call_set_params(self, node, params, timeout_s):
        cli = self._param_clients.get(node)
        if cli is None:
            cli = self._param_clients[node] = self.create_client(SetParameters, f"/{node}/set_parameters",
                                                                 callback_group=self._group)
        req = SetParameters.Request()
        req.parameters = [Parameter(name, value=v).to_parameter_msg() for name, v in params.items()]
        if not cli.wait_for_service(timeout_sec=min(0.5, timeout_s)):
            return False, "节点未运行"
        done = threading.Event()
        fut = cli.call_async(req)
        fut.add_done_callback(lambda _f: done.set())
        if not done.wait(timeout_s):
            cli.remove_pending_request(fut)
            return False, f"超时（{timeout_s:.0f} s）"
        bad = [f"{name}：{r.reason}" for name, r in zip(params, fut.result().results) if not r.successful]
        return (False, "；".join(bad)) if bad else (True, "已生效")

    def call_json(self, service, request, timeout_s):
        cli = self._json_clients.get(service)
        if cli is None:
            cli = self._json_clients[service] = self.create_client(JsonCall, service, callback_group=self._group)
        if not cli.wait_for_service(timeout_sec=min(0.5, timeout_s)):
            return False, f"服务 {service} 不可用（对应节点未启动？）", None
        done = threading.Event()
        fut = cli.call_async(JsonCall.Request(request=json.dumps(request, ensure_ascii=False)))
        fut.add_done_callback(lambda _f: done.set())
        if not done.wait(timeout_s):
            cli.remove_pending_request(fut)
            return False, f"{service} 超时（{timeout_s:.0f} s）", None
        res = fut.result()
        try:
            data = json.loads(res.data) if res.data else None
        except ValueError:
            data = res.data
        return bool(res.success), str(res.message), data

    def call_gripper_move(self, hw, opening_mm, force_pct, speed_pct, timeout_s):
        cli = self._grip_move.get(hw)
        if cli is None:
            return False, f"没有臂 {hw}"
        req = GripperMove.Request(opening_mm=float(opening_mm), force_percent=int(force_pct), speed_percent=int(speed_pct))
        return self._call(cli, req, f"/{hw}/gripper/move", timeout_s)

    def call_probe(self, hw, timeout_s):
        return self.call_trigger(f"/{hw}/arm/probe", timeout_s)

    def motion_status(self, hw):
        now = time.monotonic()
        with self._lock:
            arm, grip = self._latest.get(f"arm/{hw}"), self._latest.get(f"gripper/{hw}")
        arm_run = (bool(arm[1].group_running or any(arm[1].axis_running))
                   if arm is not None and arm[1].online and now - arm[0] < 0.5 else None)
        grip_state = (int(grip[1].grip_state)
                      if grip is not None and grip[1].online and now - grip[0] < 0.5 else None)
        return arm_run, grip_state

    def arm_feedback(self, hw):
        now = time.monotonic()
        with self._lock:
            arm, safety = self._latest.get(f"arm/{hw}"), self._latest.get("safety")
        state = int(safety[1].state) if safety is not None and now - safety[0] < 1.0 else None
        if arm is None or not arm[1].online:
            return None, float("inf"), state
        return [float(v) for v in arm[1].cmd_pos], now - arm[0], state

    def call_set_dataset(self, name: str, task: str, timeout_s: float) -> tuple[bool, str]:
        cli = self._dataset_client
        if not cli.wait_for_service(timeout_sec=0.5):
            return False, "录制节点未启动（/recorder/set_dataset 不可用）"
        done = threading.Event()
        fut = cli.call_async(SetDataset.Request(root="", name=name, task=task))
        fut.add_done_callback(lambda _f: done.set())
        if not done.wait(timeout_s):
            cli.remove_pending_request(fut)
            return False, f"打开数据集超时（{timeout_s:.0f} s）"
        res = fut.result()
        return bool(res.success), str(res.message)

    def destroy_node(self) -> bool:
        self._server.should_exit = True
        if self._compat_server is not None:
            self._compat_server.should_exit = True
        self._http.join(timeout=3.0)
        if self._compat_http is not None:
            self._compat_http.join(timeout=3.0)
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = WebGatewayNode()
    executor = MultiThreadedExecutor(num_threads=4)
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
