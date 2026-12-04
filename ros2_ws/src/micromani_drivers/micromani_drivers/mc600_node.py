"""MC600 单臂驱动节点（薄壳）。

话题 / 服务（side 参数决定前缀，例如 hw_left）：
  发布  /<side>/arm/state            micromani_msgs/ArmState
  订阅  /<side>/arm/target           micromani_msgs/ArmTarget（只执行最新一帧）
  订阅  /safety/status               micromani_msgs/SafetyStatus（TELEOP / RECORDING 时启用本地看门狗；
                                     ESTOP_LATCHED 时拒收目标——锁存真源在 safety_supervisor）
  服务  /<side>/arm/estop            std_srvs/Trigger（不排队，下一次串口事务前抢占）
  服务  /<side>/arm/stop             std_srvs/Trigger（6 轴缓停）
  服务  /<side>/arm/set_closed_loop  std_srvs/SetBool（6 轴闭环补偿开关，走 0xFB）
  服务  /<side>/arm/move             micromani_msgs/MoveAxes（手动绝对移动，物理轴；只在 ARMED）
  服务  /<side>/arm/home             micromani_msgs/Home（控制器回零 0xA1，HOME_SPD 参数速度；只在 ARMED）
  服务  /<side>/arm/probe            std_srvs/Trigger（只读：全部轴参数 + 输入口，message 为 JSON；遥操作中拒绝）
  服务  /<side>/arm/write_params     micromani_msgs/JsonCall（写轴参数并回读校验；{"writes":[[轴,参数名,值]],
                                     "save_rom":bool,"expert":bool}；遥操作 / 急停 / 轴运动中拒绝）

所有串口访问都在 ArmLoop 的循环线程里；回调只放请求、等结果。
执行器为多线程：会阻塞等待的服务（set_closed_loop）放在单独回调组，不会拖住急停 / 安全状态回调（Round 5 评审）。
"""
from __future__ import annotations

import json
import signal
import threading
from dataclasses import replace

import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_srvs.srv import SetBool, Trigger

from micromani_hw.mc600 import MC600Client, detect_codec
from micromani_hw.mc600 import protocol as p
from micromani_hw.runtime import ArmLoop, ArmLoopConfig, ArmSnapshot, Target
from micromani_hw.transport import SerialTransport
from micromani_drivers.live_params import attach_live_params, positive6
from micromani_msgs.msg import ArmState, ArmTarget, SafetyStatus
from micromani_msgs.srv import Home, JsonCall, MoveAxes

TELEOP_STATES = (SafetyStatus.TELEOP, SafetyStatus.RECORDING)


class MC600Node(Node):
    def __init__(self) -> None:
        super().__init__("mc600_node")
        self.side = self.declare_parameter("side", "hw_left").value
        port = self.declare_parameter("port", f"/dev/micromani/mc600_{self.side}").value
        baud = self.declare_parameter("baud", 115200).value
        codec_name = self.declare_parameter("codec", "auto").value
        self.rate_hz = float(self.declare_parameter("rate_hz", 50.0).value)
        overrides = {   # 非零即覆盖控制器参数；0 = 启动时从控制器读
            p.Para.PULSE_EQUIV: list(self.declare_parameter("pulse_equiv", [0.0] * p.NUM_AXES).value),
            p.Para.ENCODER_EQUIV: list(self.declare_parameter("encoder_equiv", [0.0] * p.NUM_AXES).value),
            p.Para.ACC: list(self.declare_parameter("stop_acc", [0.0] * p.NUM_AXES).value),
        }
        cfg = ArmLoopConfig(
            default_velocity=tuple(self.declare_parameter("default_velocity", [1.0] * p.NUM_AXES).value),
            slow_every=int(self.declare_parameter("slow_every", 5).value),
            watchdog_s=float(self.declare_parameter("watchdog_s", 0.2).value),
            send_mode=self.declare_parameter("send_mode", "per_axis").value,
            group_layout=self.declare_parameter("group_layout", p.GROUP_LAYOUT_DLL84).value,
        )

        self._transport = SerialTransport(port, baud)
        try:
            if codec_name == "auto":
                codec = detect_codec(self._transport)
                if codec is None:
                    raise RuntimeError(f"{port}: 两种帧格式都没有回包")
            else:
                codec = p.M4Codec() if codec_name == "m4" else p.LegacyCodec()
            client = MC600Client(self._transport, codec)
            cfg.pulse_equiv = tuple(self._axis_param(client, p.Para.PULSE_EQUIV, overrides))
            cfg.encoder_equiv = tuple(self._axis_param(client, p.Para.ENCODER_EQUIV, overrides))
            cfg.stop_acc = tuple(self._axis_param(client, p.Para.ACC, overrides))
        except Exception:
            self._transport.close()
            raise
        self.get_logger().info(f"{self.side}: {port} @ {baud}，帧格式 {codec.name}，{self.rate_hz} Hz；"
                               f"脉冲当量 {cfg.pulse_equiv}，编码器当量 {cfg.encoder_equiv}，缓停减速度 {cfg.stop_acc}")
        if None in cfg.stop_acc:
            self.get_logger().warn("部分轴未取得 ACC 参数，缓停将发 acc=0（交给控制器处理，真机首次探底时核实）")
        self.loop = ArmLoop(client, cfg)
        attach_live_params(self, {"default_velocity": lambda v: setattr(
            self.loop, "cfg", replace(self.loop.cfg, default_velocity=tuple(float(x) for x in v)))},
            {"default_velocity": positive6})

        ns = f"/{self.side}/arm"
        self.pub = self.create_publisher(ArmState, f"{ns}/state", 10)
        latest = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(ArmTarget, f"{ns}/target", self._on_target, latest)
        self.create_subscription(SafetyStatus, "/safety/status", self._on_safety, 10)
        self.create_service(Trigger, f"{ns}/estop", self._srv_estop)
        self.create_service(Trigger, f"{ns}/stop", self._srv_stop)
        slow = MutuallyExclusiveCallbackGroup()                                 # 阻塞服务单独成组
        self.create_service(SetBool, f"{ns}/set_closed_loop", self._srv_closed_loop, callback_group=slow)
        self.create_service(MoveAxes, f"{ns}/move", self._srv_move, callback_group=slow)
        self.create_service(Home, f"{ns}/home", self._srv_home, callback_group=slow)
        self.create_service(Trigger, f"{ns}/probe", self._srv_probe, callback_group=slow)
        self.create_service(JsonCall, f"{ns}/write_params", self._srv_write_params, callback_group=slow)

        self._stop = threading.Event()
        self._thread = threading.Thread(target=self.loop.run, args=(1.0 / self.rate_hz, self._stop, self._publish),
                                        name=f"mc600_{self.side}", daemon=True)
        self._thread.start()

    def _axis_param(self, client: MC600Client, para: p.Para, overrides: dict) -> list[float | None]:
        """参数非零则用参数，否则在循环线程启动前从控制器读；读不到或 ≤0 记为 None。"""
        out: list[float | None] = []
        for a in range(p.NUM_AXES):
            if overrides[para][a]:
                out.append(float(overrides[para][a]))
                continue
            try:
                v = client.read_para(a, para)
                out.append(v if v > 0 else None)
            except Exception as exc:  # noqa: BLE001
                self.get_logger().warn(f"读取 {p.AXIS_NAMES[a]} 参数 {para.name} 失败：{exc}")
                out.append(None)
        return out

    # ------------------------------------------------------------ 回调
    def _on_target(self, msg: ArmTarget) -> None:
        if msg.mode != ArmTarget.MODE_ABSOLUTE:
            self.get_logger().warn("只支持绝对目标（MODE_ABSOLUTE），已丢弃", throttle_duration_sec=2.0)
            return
        vel = list(msg.max_velocity) if any(v > 0 for v in msg.max_velocity) else None
        self.loop.submit(Target(seq=msg.seq, position=list(msg.position), axis_mask=msg.axis_mask, max_velocity=vel))

    def _on_safety(self, msg: SafetyStatus) -> None:
        self.loop.set_teleop_active(msg.state in TELEOP_STATES)
        self.loop.set_estop_latched(msg.state == SafetyStatus.ESTOP_LATCHED)
        self.loop.set_manual_allowed(msg.state == SafetyStatus.ARMED)

    def _srv_estop(self, _req, resp):
        self.loop.request_estop()
        resp.success, resp.message = True, "急停已提交（下一次串口事务前执行）"
        return resp

    def _srv_stop(self, _req, resp):
        self.loop.request_slow_stop()
        resp.success, resp.message = True, "缓停已提交"
        return resp

    def _srv_closed_loop(self, req, resp):
        fut = self.loop.call_in_loop(lambda c: [c.set_closed_loop(a, req.data) for a in range(p.NUM_AXES)])
        try:
            values = fut.result(timeout=2.0)
            resp.success, resp.message = True, "SIGNAL_LEVEL 回读：" + ", ".join(hex(v) for v in values)
        except Exception as exc:  # noqa: BLE001
            resp.success, resp.message = False, str(exc)
        return resp

    @staticmethod
    def _wait(fut, resp, timeout_s: float, fmt=str):
        try:
            resp.success, resp.message = True, fmt(fut.result(timeout=timeout_s))
        except Exception as exc:  # noqa: BLE001
            resp.success, resp.message = False, str(exc) or type(exc).__name__
        return resp

    def _srv_move(self, req, resp):
        return self._wait(self.loop.manual_move(list(req.position), int(req.axis_mask), list(req.velocity)), resp, 2.0)

    def _srv_home(self, req, resp):
        return self._wait(self.loop.home(int(req.axis_mask)), resp, 3.0)

    def _srv_write_params(self, req, resp):
        try:
            r = json.loads(req.request or "{}")
            fut = self.loop.write_params([tuple(w) for w in r.get("writes", [])], bool(r.get("save_rom", False)),
                                         bool(r.get("expert", False)))
            out = fut.result(timeout=5.0)
            resp.success, resp.data = bool(out["all_ok"]), json.dumps(out, ensure_ascii=False)
            resp.message = ("全部写入并回读一致" + ("，已存 ROM" if out["saved_rom"] else "（未存 ROM，断电恢复）")
                            if out["all_ok"] else "部分参数写入失败或回读不一致")
        except Exception as exc:  # noqa: BLE001
            resp.success, resp.message, resp.data = False, str(exc) or type(exc).__name__, ""
        if resp.success or resp.data:
            self.get_logger().warning(f"控制器参数写入：{req.request} → {resp.message}")
        return resp

    def _srv_probe(self, _req, resp):
        return self._wait(self.loop.probe(), resp, 5.0, lambda d: json.dumps(d, ensure_ascii=False))

    # ------------------------------------------------------------ 发布（循环线程调用）
    def _publish(self, s: ArmSnapshot) -> None:
        msg = ArmState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.side
        msg.side = self.side
        msg.online = s.online
        msg.cmd_pos = [float(v) for v in s.cmd_pos]
        msg.cmd_pulses = [float(v) for v in s.cmd_pulses]
        msg.enc_pos = [float(v) for v in s.enc_pos]
        msg.encoder_raw = [int(v) for v in s.encoder_raw]
        msg.following_error = [float(v) for v in s.following_error]
        msg.axis_running = list(s.axis_running)
        msg.group_running = s.group_running
        msg.run_state_raw = s.run_state_raw
        msg.inputs_raw = s.inputs_raw
        msg.watchdog_holding = s.watchdog_holding
        msg.fault_code = s.fault_code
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
    node = MC600Node()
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