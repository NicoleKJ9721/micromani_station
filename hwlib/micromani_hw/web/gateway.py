"""Web 网关：FastAPI 应用工厂。与 ROS 无关，ROS 薄壳（web_gateway_node）只实现 Backend。

接口（前端 web/frontend/src/types.ts 是同一份契约）：
  GET  /api/config                     平台静态配置（左右映射、轴名、软限位……，来自 config/sides.yaml）
  GET  /api/snapshot                   当前状态快照
  WS   /ws                             按 push_hz 推送状态快照（JSON）
  POST /api/safety/{name}              estop / ack / arm / disarm / start_teleop / stop_teleop / start_recording / stop_recording
  POST /api/gripper/{hw}/{name}        initialize / enable / disable / clear_error
  POST /api/arm/{hw}/{name}            stop
  POST /api/arm/{hw}/probe             只读控制器参数（全部轴参数 + 输入口），返回 {success, message, data}
  POST /api/manual/{hw}/jog            {axis, delta, speed}：语义轴点动（mm / deg），只在 ARMED；越软限位拒绝
  POST /api/manual/{hw}/goto           {axis, target, speed}：语义轴绝对定位，只在 ARMED；越软限位拒绝
  POST /api/gripper/{hw}/move          {opening_mm, force_pct, speed_pct}：手动开合（遥操作中拒绝）
  GET  /api/origin                     各臂工作原点（当前 / 上一个）
  POST /api/origin/{hw}/record|restore|clear   记录当前指令位置为原点 / 恢复上一个 / 清除
  POST /api/origin/{hw}/goto           {speed_scale}：所有启用轴回工作原点（只在 ARMED，越软限位整体拒绝）
  POST /api/arm/{hw}/params            {writes:[{axis,param,value}], save_rom, expert}：写 MC600 轴参数并回读校验
  GET  /api/memory                     动作记忆列表 + 记录状态 + 回放状态
  POST /api/memory/record/start|stop   {name} / {save}：记录网页下发成功的手动动作（存成绝对目标）
  POST /api/memory/{id}/replay|pause|resume|stop   回放（只在 ARMED，逐条到位再下一条，被拒 / 超时即中止）
  DELETE /api/memory/{id}
  数据集复核（B-32；形状同旧平台，外壳 {ok, data, ts}，沿用旧前端数据集页）：
  GET  /api/datasets                   数据集列表（含可见 episode 摘要与质检）
  PATCH/DELETE /api/datasets/{id}       改名 / 删除整个数据集（录制节点正在用的不能删）
  GET  /api/datasets/{id}/stats         统计；POST /split、/clean（标记 invalid）、/review/save
  GET  /api/datasets/{id}/episodes/{eid}   详情（≤300 个曲线样本 + 质检）；PATCH 改名 / 状态；DELETE 软删除
  GET  /api/datasets/{id}/frame_image?episode_id=&camera=&frame=&w=   从 mp4 解出一帧 JPEG
  GET  /api/camera/{key}/controls      UVC 控件列表（名称、类型、范围、菜单、当前值、inactive）+ 已保存值
  POST /api/camera/{key}/controls      {values: {名: 值}, save}：下发（逐个，开关类在前），保存后重连自动重下
  POST /api/camera/{key}/controls/reset  全部恢复相机默认值并清除保存
  GET  /api/force/{hw}/stats?seconds=5   最近 N 秒六通道统计（N、N·m）：均值 / 标准差 / 最小 / 最大 / 峰峰 / 样本数 / 采样率
  GET  /api/force/{hw}/export.csv?seconds=30  最近 N 秒原始曲线（网关收到的滤波后力，N、N·m）
  GET  /api/settings                   “硬件设置”白名单、当前值、出厂值、快照列表（B-31）
  POST /api/settings                   {changes: {键: 值}}：校验 → 能热更新的经 ROS 参数服务立即生效 → 写 overrides.yaml
  POST /api/settings/reset             {keys: [...]}：恢复 sides.yaml 出厂值
  POST /api/settings/snapshots         {name}：把当前 overrides 存为快照；…/{name}/load 加载；DELETE …/{name} 删除
  POST /api/manual/{hw}/home           {axes}：语义轴位掩码，控制器回零，只在 ARMED
  POST /api/force/{hw}/{name}          tare（六维力去皮，传感器须静止不受力）
  POST /api/recorder/dataset           {name, task}：打开 / 新建数据集，或只改任务（micromani_msgs/SetDataset）
  POST /api/recorder/{name}            save / discard（待处理片段）
  GET  /api/camera/{key}/mjpeg?w=960   相机预览（multipart MJPEG，≤ preview_fps，从共享内存帧环读，按需缩放）
  GET  /api/camera/{key}/snapshot.jpg  最新一帧 JPEG
  其余路径                              web/dist 静态页面
只开放白名单内的服务。遥操作运动不经过网关；手动点动 / 回零由网关做语义换算、单步与软限位检查后调驱动的
/<hw>/arm/move|home，驱动再按安全状态（只在 ARMED、急停锁存拒绝）检查一次。
"""
from __future__ import annotations

import asyncio
import json
import math
import threading
import time
from collections import deque
from pathlib import Path
from typing import Any, Protocol

from fastapi import FastAPI, HTTPException, Request, Response, WebSocket, WebSocketDisconnect
from fastapi.responses import StreamingResponse
from micromani_hw.web.spa import SpaStaticFiles
from pydantic import BaseModel, Field

from micromani_hw.camera.ring import RingReader, open_reader, ring_path
from micromani_hw.camera.v4l2ctl import CameraControls
from micromani_hw.config import CAMERA_KEYS, HW_SIDES, StationConfig
from micromani_hw.runtime.manual import ARMED, ManualCore, manual_config
from micromani_hw.runtime.memory import MemoryStore, Replay
from micromani_hw.web.datasets import DatasetStore
from micromani_hw.runtime.origin import OriginStore
from micromani_hw.settings import BY_KEY, SettingsStore

SAFETY_ACTIONS = ("estop", "ack", "arm", "disarm", "start_teleop", "stop_teleop", "start_recording", "stop_recording")
GRIPPER_ACTIONS = ("initialize", "enable", "disable", "clear_error")
ARM_ACTIONS = ("stop",)
FORCE_ACTIONS = ("tare",)
RECORDER_ACTIONS = {"save": "save_episode", "discard": "discard_episode"}
DEFAULT_TIMEOUT_S = 3.0
SLOW_TIMEOUT_S = {"initialize": 12.0,           # 夹爪初始化最长约 8 s
                  "tare": 8.0,                  # 去皮两段窗口各 ≤2 s
                  "save": 300.0, "discard": 30.0}   # 保存 = 视频编码 + finalize，长片段可能几十秒
DATASET_TIMEOUT_S = 180.0                       # 首次打开要拉起写入进程并导入 torch / lerobot
ESTOP_TIMEOUT_S = 1.0
WS_SEND_TIMEOUT_S = 2.0                         # 网页推送：发送卡住超过此时间判为假死连接
MOVE_TIMEOUT_S = 3.0                            # 驱动服务内部等 2 s
HOME_TIMEOUT_S = 4.0
PROBE_TIMEOUT_S = 6.0
SETTINGS_TIMEOUT_S = 2.0
PARAMS_TIMEOUT_S = 7.0                          # 驱动服务内部等 5 s
REPLAY_ARM_TIMEOUT_S = 60.0                     # 回放：单步等到位上限
REPLAY_GRIP_TIMEOUT_S = 15.0
REPLAY_SETTLE_S = 0.3                           # 下发后先等这么久再看运动标志（等驱动把 running 置位）
REPLAY_POLL_S = 0.05
GRIP_MOVING = 0

ACTION_LABEL = {
    "estop": "急停", "ack": "复位急停", "arm": "使能", "disarm": "失能", "start_teleop": "开始遥操作",
    "stop_teleop": "停止遥操作", "start_recording": "开始录制", "stop_recording": "停止录制",
    "initialize": "夹爪初始化", "enable": "夹爪使能", "disable": "夹爪断使能", "clear_error": "夹爪清错", "stop": "滑台停止",
    "save": "保存片段", "discard": "丢弃片段", "tare": "六维力去皮",
}
HW_LABEL = {"hw_left": "硬件左臂", "hw_right": "硬件右臂"}
AXIS_NAMES = ["X", "Y", "Z", "Roll", "Pitch", "Yaw"]
AXIS_UNITS = ["mm", "mm", "mm", "°", "°", "°"]


class Backend(Protocol):
    def snapshot(self) -> dict[str, Any]: ...
    def call_trigger(self, service: str, timeout_s: float) -> tuple[bool, str]: ...
    def call_set_dataset(self, name: str, task: str, timeout_s: float) -> tuple[bool, str]: ...
    def call_move(self, hw: str, position: list[float], axis_mask: int, velocity: list[float],
                  timeout_s: float) -> tuple[bool, str]: ...
    def call_home(self, hw: str, axis_mask: int, timeout_s: float) -> tuple[bool, str]: ...
    def call_probe(self, hw: str, timeout_s: float) -> tuple[bool, str]: ...
    def call_set_params(self, node: str, params: dict[str, Any], timeout_s: float) -> tuple[bool, str]: ...
    def call_json(self, service: str, request: dict[str, Any], timeout_s: float) -> tuple[bool, str, Any]: ...
    def motion_status(self, hw: str) -> tuple[bool | None, int | None]:
        """(滑台是否有轴在运动, 夹爪 grip_state)；状态不新鲜（>0.5 s）或不在线时对应项为 None。"""
        ...
    def force_samples(self, hw: str, seconds: float) -> list[tuple[float, list[float]]]:
        """最近 seconds 秒的力样本：(单调时钟 s, [Fx Fy Fz N, Mx My Mz N·m])。"""
        ...
    def call_gripper_move(self, hw: str, opening_mm: float, force_pct: int, speed_pct: int,
                          timeout_s: float) -> tuple[bool, str]: ...
    def arm_feedback(self, hw: str) -> tuple[list[float] | None, float, int | None]:
        """(指令位置·物理轴, 距最近一帧的秒数, 安全状态)。"""
        ...


class JogRequest(BaseModel):
    axis: int = Field(ge=0, le=5)
    delta: float
    speed: float = 0.0


class GotoRequest(BaseModel):
    axis: int = Field(ge=0, le=5)
    target: float
    speed: float = 0.0


class ParamWrite(BaseModel):
    axis: int = Field(ge=0, le=5)              # 物理轴
    param: str
    value: float


class ParamWriteRequest(BaseModel):
    writes: list[ParamWrite] = Field(min_length=1, max_length=96)
    save_rom: bool = False
    expert: bool = False


class MemoryStartRequest(BaseModel):
    name: str


class MemoryStopRequest(BaseModel):
    save: bool = True


class CameraControlsRequest(BaseModel):
    values: dict[str, int]
    save: bool = True


FORCE_CH = ("Fx", "Fy", "Fz", "Mx", "My", "Mz")
FORCE_BUFFER_S = 120.0


def force_stats(samples: list[tuple[float, list[float]]]) -> dict[str, Any]:
    n = len(samples)
    if n == 0:
        return {"n": 0, "rate_hz": 0.0, "channels": {}}
    span = samples[-1][0] - samples[0][0]
    ch = {}
    for i, name in enumerate(FORCE_CH):
        xs = [v[i] for _t, v in samples]
        mean = sum(xs) / n
        var = sum((x - mean) ** 2 for x in xs) / n
        lo, hi = min(xs), max(xs)
        ch[name] = {"mean": mean, "std": math.sqrt(var), "min": lo, "max": hi, "p2p": hi - lo}
    return {"n": n, "span_s": span, "rate_hz": (n - 1) / span if span > 0 else 0.0, "channels": ch}


class GripperMoveRequest(BaseModel):
    opening_mm: float = Field(ge=0.0, le=10.0)
    force_pct: int = Field(default=20, ge=20, le=100)
    speed_pct: int = Field(default=50, ge=1, le=100)


class OriginGotoRequest(BaseModel):
    speed_scale: float = Field(default=1.0, gt=0.0, le=1.0)


class SettingsRequest(BaseModel):
    changes: dict[str, Any]


class ResetRequest(BaseModel):
    keys: list[str]


class SnapshotRequest(BaseModel):
    name: str


class HomeRequest(BaseModel):
    axes: int = Field(ge=1, le=63)


class DatasetRequest(BaseModel):
    name: str = Field(min_length=1, max_length=120)
    task: str = Field(default="", max_length=500)


class EventLog:
    """线程安全的事件环形缓冲（状态切换、故障、操作结果）。"""

    def __init__(self, maxlen: int = 100) -> None:
        self._q: deque[dict[str, Any]] = deque(maxlen=maxlen)
        self._lock = threading.Lock()
        self._seq = 0                                # R-08：自增序号，前端按它去重（不依赖浏览器时钟）

    def add(self, level: str, text: str, t: float | None = None) -> None:
        with self._lock:
            self._seq += 1
            self._q.append({"seq": self._seq, "t": time.time() if t is None else t, "level": level, "text": text})

    def items(self) -> list[dict[str, Any]]:
        with self._lock:
            return list(self._q)


def clean(x: Any) -> Any:
    """转成严格 JSON：NaN / Inf → null，元组 → 列表。"""
    if hasattr(x, "tolist") and not isinstance(x, (str, bytes)):    # numpy 数组 / 标量、array.array
        return clean(x.tolist())
    if isinstance(x, float):
        return x if math.isfinite(x) else None
    if isinstance(x, dict):
        return {k: clean(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [clean(v) for v in x]
    return x


def web_config(cfg: StationConfig, recording_available: bool = False, manual: ManualCore | None = None) -> dict[str, Any]:
    safety = cfg.nodes.get("safety_supervisor", {})
    fel = safety.get("following_error_limit")
    fwarn = [float(v) * 1000.0 for v in safety.get("force_warn_n", [2.0, 2.0, 3.0])]          # → mN
    mwarn = [float(v) * 1000.0 for v in safety.get("moment_warn_nm", [0.02, 0.02, 0.02])]     # → mN·m
    return {
        "contract": "appstation.dual_arm.operator_sides.v2",
        "operator_to_hw": dict(cfg.operator_to_hw),
        "axis_names": AXIS_NAMES,
        "axis_units": AXIS_UNITS,
        "arms": {hw: {"axis_map": a.axis_map, "axis_sign": a.axis_sign, "enabled_axes": a.enabled_axes,
                      "soft_min": a.soft_min, "soft_max": a.soft_max, "has_gripper": a.pgea is not None,
                      # 设备端口（总览页显示用；B-35 五-E）
                      "mc600_port": a.mc600.port, "pgea_port": a.pgea.port if a.pgea else None,
                      "pgea_slave": a.pgea.slave if a.pgea else None, "hkvl_port": a.hkvl.port if a.hkvl else None}
                 for hw, a in cfg.arms.items()},
        "gripper_max_mm": 10.0,
        "following_error_limit": list(fel) if fel else None,
        "force_warn": fwarn + mwarn,          # Fx Fy Fz（mN）Mx My Mz（mN·m），按通道比较绝对值（同旧平台 forceChannelLevel）
        "cameras": list(CAMERA_KEYS),
        "camera_info": {k: {"connected": c.connected, "device": c.device, "width": c.width, "height": c.height,
                            "fps": c.fps, "record": c.record} for k, c in cfg.cameras.items()},
        "recording_available": recording_available,
        "manual": None if manual is None else {"max_step": list(manual.cfg.max_step),
                                                "default_speed": list(manual.cfg.default_speed),
                                                "max_speed": list(manual.cfg.max_speed)},
    }


class Previewer:
    """网页预览：从帧环取最新帧 → 缩放 → JPEG。只在有人看时才编码；同一帧同一宽度只编一次。"""

    def __init__(self, path_of=ring_path, quality: int = 75) -> None:
        import cv2                                            # noqa: PLC0415
        self.cv2, self._path_of, self.quality = cv2, path_of, quality
        self._readers: dict[str, RingReader | None] = {}
        self._cache: dict[tuple[str, int], tuple[int, bytes]] = {}
        self._lock = threading.Lock()                       # 只保护下面的锁表
        self._locks: dict[str, threading.Lock] = {}         # T-03：每路相机一把锁，4K 帧拷贝不挡别的相机

    def _key_lock(self, key: str) -> threading.Lock:
        with self._lock:
            lk = self._locks.get(key)
            if lk is None:
                lk = self._locks[key] = threading.Lock()
            return lk

    def _reader(self, key: str) -> RingReader | None:
        r = self._readers.get(key)
        if r is None or r.stale():
            if r is not None:
                r.close()
            r = open_reader(key, self._path_of(key))
            self._readers[key] = r
        return r

    def jpeg(self, key: str, width: int) -> tuple[int, bytes] | None:
        """(帧序号, JPEG)；没有帧时 None。"""
        lk = self._key_lock(key)
        with lk:
            r = self._reader(key)
            if r is None:
                return None
            seq = r.latest_seq()
            hit = self._cache.get((key, width))
            if hit is not None and hit[0] == seq:
                return hit
            f = r.latest()
        if f is None:
            return None
        cv2 = self.cv2
        img = f.image
        if 0 < width < img.shape[1]:
            img = cv2.resize(img, (width, round(img.shape[0] * width / img.shape[1])), interpolation=cv2.INTER_AREA)
        ok, buf = cv2.imencode(".jpg", cv2.cvtColor(img, cv2.COLOR_RGB2BGR), [cv2.IMWRITE_JPEG_QUALITY, self.quality])
        if not ok:
            return None
        out = (f.seq, buf.tobytes())
        with lk:
            self._cache[(key, width)] = out
        return out


def create_app(backend: Backend, station: dict[str, Any], events: EventLog,
               static_dir: Path | None = None, push_hz: float = 10.0, previewer: Previewer | None = None,
               preview_fps: float = 15.0, manual: ManualCore | None = None,
               settings: SettingsStore | None = None, origins: OriginStore | None = None,
               camera_ctl: CameraControls | None = None, memory: MemoryStore | None = None,
               datasets: DatasetStore | None = None) -> FastAPI:
    app = FastAPI(title="micromani_station gateway", docs_url="/api/docs", openapi_url="/api/openapi.json")
    hw_sides = set(station.get("arms", {})) or set(HW_SIDES)
    manual_lock = threading.Lock()
    settings_lock = threading.Lock()
    replay_box: dict[str, Replay | None] = {"r": None}
    replay_lock = threading.Lock()                   # R-04：查“是否已有回放”与登记新回放须原子

    def halt_manual(hw: str | None = None) -> None:
        """R-02/R-04：急停 / 退出使能 / 停止滑台时，作废点动基准并叫停回放（不再下发后续步骤）。"""
        if manual is not None:
            manual.forget(hw)
        r = replay_box["r"]
        if r is not None and r.state in ("running", "paused") and (hw is None or hw in {s.get("hw") for s in r.memory["steps"]}):
            r.stop_req.set()
            r.resume.set()

    # ------------------------------------------------------------ 手动动作（路由与回放共用，B-30/31）
    def _fb(hw: str):
        pos, age, state = backend.arm_feedback(hw)
        return pos, age, -1 if state is None else state

    def op_goto(hw: str, axis: int, target: float, speed: float):
        with manual_lock:
            pos, age, state = _fb(hw)
            plan = manual.plan_goto(hw, axis, target, speed, state, pos, age, time.monotonic())
            if not plan.ok:
                return False, plan.message, plan
            ok, msg = backend.call_move(hw, plan.position, plan.axis_mask, plan.velocity, MOVE_TIMEOUT_S)
            if not ok:
                manual.forget(hw, axis)
                return False, msg, plan
        return True, plan.message, plan

    def op_move_all(hw: str, targets: list, speed_scale: float):
        with manual_lock:
            pos, age, state = _fb(hw)
            plan = manual.plan_move_all(hw, list(targets), speed_scale, state, pos, age, time.monotonic())
            if not plan.ok:
                manual.forget(hw)                   # R-02：被拒后下次点动以实际位置为基准
                return False, plan.message, plan
            ok, msg = backend.call_move(hw, plan.position, plan.axis_mask, plan.velocity, MOVE_TIMEOUT_S)
            if not ok:
                manual.forget(hw)
                return False, msg, plan
        return True, plan.message, plan

    def op_home(hw: str, axes: int):
        with manual_lock:
            _pos, _age, state = _fb(hw)
            ok, msg, mask = manual.plan_home(hw, axes, state)
            if ok:
                ok, msg2 = backend.call_home(hw, mask, HOME_TIMEOUT_S)
                msg = f"{msg}（{msg2}）" if ok else msg2
        return ok, msg, mask

    def op_gripper(hw: str, opening_mm: float, force_pct: int, speed_pct: int):
        ok, msg = backend.call_gripper_move(hw, opening_mm, force_pct, speed_pct, DEFAULT_TIMEOUT_S)
        return ok, msg, None

    def remember(step: dict[str, Any]) -> None:
        r = replay_box["r"]
        if memory is not None and (r is None or r.state not in ("running", "paused")):   # 回放中的动作不再记
            memory.add(step)

    def run(service: str, name: str, who: str) -> dict[str, Any]:
        timeout = ESTOP_TIMEOUT_S if name == "estop" else SLOW_TIMEOUT_S.get(name, DEFAULT_TIMEOUT_S)
        ok, msg = backend.call_trigger(service, timeout)
        label = f"{who}{ACTION_LABEL.get(name, name)}"
        events.add("info" if ok else ("error" if name == "estop" else "warn"), f"{label}：{msg or ('成功' if ok else '失败')}")
        return {"success": ok, "message": msg}

    @app.get("/api/config")
    def get_config() -> dict[str, Any]:
        return station

    @app.get("/api/snapshot")
    def get_snapshot() -> dict[str, Any]:
        return clean(backend.snapshot())

    # 普通 def：FastAPI 放到线程池执行，阻塞的服务调用不会卡住 WebSocket 推送
    @app.post("/api/safety/{name}")
    def safety_action(name: str) -> dict[str, Any]:
        if name not in SAFETY_ACTIONS:
            raise HTTPException(404, f"未知操作 {name}")
        if name in ("estop", "disarm"):
            halt_manual()
        return run(f"/safety/{name}", name, "")

    @app.post("/api/gripper/{hw}/move")
    def gripper_move(hw: str, req: GripperMoveRequest) -> dict[str, Any]:
        if hw not in hw_sides:
            raise HTTPException(404, f"未知臂 {hw}")
        ok, msg, _ = op_gripper(hw, req.opening_mm, req.force_pct, req.speed_pct)
        if not ok:
            events.add("warn", f"{HW_LABEL.get(hw, hw)} 夹爪手动开合被拒：{msg}")
        else:
            remember({"op": "gripper", "hw": hw, "opening_mm": req.opening_mm, "force_pct": req.force_pct,
                      "speed_pct": req.speed_pct})
        return {"success": ok, "message": msg}

    # ------------------------------------------------------------ 相机控件 / 力统计（B-31）
    def _camctl(key: str) -> CameraControls:
        if camera_ctl is None:
            raise HTTPException(404, "相机控件未启用")
        if key not in CAMERA_KEYS:
            raise HTTPException(404, f"未知相机 {key}")
        return camera_ctl

    def _cam_call(fn) -> dict[str, Any]:
        try:
            return fn()
        except LookupError as exc:
            raise HTTPException(409, str(exc)) from None
        except Exception as exc:  # noqa: BLE001  （v4l2-ctl 不可用 / 设备打不开）
            return {"success": False, "message": f"读写相机控件失败：{exc}"}

    @app.get("/api/camera/{key}/controls")
    def camera_controls(key: str) -> dict[str, Any]:
        ctl = _camctl(key)
        return _cam_call(lambda: {"success": True, **ctl.describe(key)})

    @app.post("/api/camera/{key}/controls")
    def camera_controls_set(key: str, req: CameraControlsRequest) -> dict[str, Any]:
        ctl = _camctl(key)

        def go():
            errors, desc = ctl.apply(key, req.values, req.save)
            msg = "；".join(errors) if errors else f"已下发{'并保存' if req.save else ''}：" + \
                "、".join(f"{k}={v}" for k, v in req.values.items())
            events.add("warn" if errors else "info", f"相机 {key} 控件：{msg}")
            return {"success": not errors, "message": msg, **desc}
        return _cam_call(go)

    @app.post("/api/camera/{key}/controls/reset")
    def camera_controls_reset(key: str) -> dict[str, Any]:
        ctl = _camctl(key)

        def go():
            errors, desc = ctl.reset(key)
            msg = "；".join(errors) if errors else "已恢复相机默认值并清除保存"
            events.add("warn" if errors else "info", f"相机 {key} 控件：{msg}")
            return {"success": not errors, "message": msg, **desc}
        return _cam_call(go)

    def _force_window(hw: str, seconds: float) -> list[tuple[float, list[float]]]:
        if hw not in hw_sides:
            raise HTTPException(404, f"未知臂 {hw}")
        if not 0 < seconds <= FORCE_BUFFER_S:
            raise HTTPException(400, f"seconds 须在 (0, {FORCE_BUFFER_S:g}]")
        return backend.force_samples(hw, seconds)

    @app.get("/api/force/{hw}/stats")
    def force_stats_route(hw: str, seconds: float = 5.0) -> dict[str, Any]:
        return clean({"hw": hw, "seconds": seconds, "unit": {"force": "N", "moment": "N·m"},
                      **force_stats(_force_window(hw, seconds))})

    @app.get("/api/force/{hw}/export.csv")
    def force_export(hw: str, seconds: float = 30.0) -> Response:
        samples = _force_window(hw, seconds)
        t0 = samples[0][0] if samples else 0.0
        lines = ["t_s,Fx_N,Fy_N,Fz_N,Mx_Nm,My_Nm,Mz_Nm"]
        lines += [f"{t - t0:.4f}," + ",".join(f"{x:.6g}" for x in v) for t, v in samples]
        name = f"force_{hw}_{time.strftime('%Y%m%d_%H%M%S')}.csv"
        return Response("\n".join(lines) + "\n", media_type="text/csv",
                        headers={"Content-Disposition": f'attachment; filename="{name}"'})

    # ------------------------------------------------------------ 工作原点（B-31）
    def _origins(hw: str) -> OriginStore:
        if origins is None or manual is None:
            raise HTTPException(404, "工作原点未启用")
        if hw not in manual.arms:
            raise HTTPException(404, f"未知臂 {hw}")
        return origins

    @app.get("/api/origin")
    def get_origin() -> dict[str, Any]:
        if origins is None or manual is None:
            raise HTTPException(404, "工作原点未启用")
        return clean(origins.all(manual.arms))

    @app.post("/api/origin/{hw}/{action}")
    def origin_action(hw: str, action: str, req: OriginGotoRequest | None = None) -> dict[str, Any]:
        st = _origins(hw)
        who = HW_LABEL.get(hw, hw)
        try:
            if action == "record":
                pos, age, _state = backend.arm_feedback(hw)
                if pos is None or age > 0.5:
                    return {"success": False, "message": "滑台状态不新鲜，不能记录原点"}
                sem = manual.semantic_position(hw, pos)
                st.record(hw, sem)
                msg = "工作原点已记录：" + "、".join(f"{v:.4f}" for v in sem)
            elif action == "restore":
                st.restore(hw)
                msg = "已恢复上一个工作原点"
            elif action == "clear":
                st.clear(hw)
                msg = "工作原点已清除（可恢复）"
            elif action == "goto":
                cur = st.get(hw)["current"]
                if not cur:
                    return {"success": False, "message": "还没有记录工作原点"}
                speed_scale = (req or OriginGotoRequest()).speed_scale
                ok, m2, plan = op_move_all(hw, list(cur), speed_scale)
                if not ok:
                    events.add("warn", f"{who} 回工作原点被拒：{m2}")
                    return {"success": False, "message": m2}
                remember({"op": "move_all", "hw": hw, "targets": list(cur), "speed_scale": speed_scale})
                msg = f"回工作原点：{plan.message}"
            else:
                raise HTTPException(404, f"未知操作 {action}")
        except ValueError as exc:
            return {"success": False, "message": str(exc)}
        events.add("info", f"{who} {msg}")
        return {"success": True, "message": msg, "origin": clean(st.get(hw))}

    # ------------------------------------------------------------ 动作记忆与回放（B-31）
    def _memory() -> MemoryStore:
        if memory is None or manual is None:
            raise HTTPException(404, "动作记忆未启用")
        return memory

    def _wait_done(rep: Replay, hw: str, kind: str) -> tuple[bool, str]:
        t0 = time.monotonic()
        limit = REPLAY_GRIP_TIMEOUT_S if kind == "gripper" else REPLAY_ARM_TIMEOUT_S
        if rep.stop_req.wait(REPLAY_SETTLE_S):
            return False, "已停止"
        quiet = 0
        while time.monotonic() - t0 < limit:
            if _fb(hw)[2] != ARMED:                 # R-04：中途退出使能 / 急停：arm_run 归零不能当作到位
                return False, "已离开“已上电（ARMED）”状态"
            arm_run, grip = backend.motion_status(hw)
            busy = (grip is None or grip == GRIP_MOVING) if kind == "gripper" else (arm_run is None or arm_run)
            if kind != "gripper" and arm_run is None:
                return False, "滑台状态不新鲜 / 离线"
            quiet = 0 if busy else quiet + 1
            if quiet >= 2:
                return True, ""
            if rep.stop_req.wait(REPLAY_POLL_S):
                return False, "已停止"
        return False, f"等到位超时（{limit:.0f} s）"

    def _run_step(step: dict[str, Any]) -> tuple[bool, str, str]:
        hw, op = step["hw"], step["op"]
        if _fb(hw)[2] != ARMED:                     # R-04：每步（含夹爪）下发前都要求 ARMED
            return False, "已离开“已上电（ARMED）”状态", "gripper" if op == "gripper" else "arm"
        if op == "goto":
            ok, msg, _ = op_goto(hw, int(step["axis"]), float(step["target"]), float(step.get("speed", 0.0)))
            return ok, msg, "arm"
        if op == "move_all":
            ok, msg, _ = op_move_all(hw, list(step["targets"]), float(step.get("speed_scale", 1.0)))
            return ok, msg, "arm"
        if op == "home":
            ok, msg, _ = op_home(hw, int(step["axes"]))
            return ok, msg, "arm"
        if op == "gripper":
            ok, msg, _ = op_gripper(hw, float(step["opening_mm"]), int(step["force_pct"]), int(step["speed_pct"]))
            return ok, msg, "gripper"
        return False, f"未知动作 {op}", "arm"

    def _replay_thread(rep: Replay) -> None:
        steps = rep.memory["steps"]
        name = rep.memory["name"]
        while rep.index < len(steps):
            while not rep.resume.is_set():
                if rep.stop_req.wait(REPLAY_POLL_S):
                    break
            if rep.stop_req.is_set():
                rep.state, rep.message = "stopped", f"在第 {rep.index + 1}/{len(steps)} 步前停止"
                events.add("warn", f"回放“{name}”：{rep.message}")
                return
            rep.state = "running"
            step = steps[rep.index]
            try:
                ok, msg, kind = _run_step(step)
            except (KeyError, TypeError, ValueError) as exc:
                ok, msg, kind = False, f"步骤格式错误：{exc}", "arm"
            if ok:
                ok, msg2 = _wait_done(rep, step["hw"], kind)
                msg = msg2 or msg
                if not ok and msg2 == "已停止":
                    rep.state, rep.message = "stopped", f"第 {rep.index + 1}/{len(steps)} 步执行中停止（已下发的动作不撤回）"
                    events.add("warn", f"回放“{name}”：{rep.message}")
                    return
            if not ok:
                rep.state, rep.message = "aborted", f"第 {rep.index + 1}/{len(steps)} 步中止：{msg}"
                events.add("warn", f"回放“{name}”：{rep.message}")
                return
            rep.index += 1
            rep.message = msg
        rep.state, rep.message = "done", f"{len(steps)} 步全部完成"
        events.add("info", f"回放“{name}”：{rep.message}")

    def _replay_active() -> Replay | None:
        r = replay_box["r"]
        return r if r is not None and r.state in ("running", "paused") else None

    @app.get("/api/memory")
    def memory_list() -> dict[str, Any]:
        out = _memory().describe()
        r = replay_box["r"]
        out["replay"] = None if r is None else r.describe()
        return clean(out)

    @app.post("/api/memory/record/{action}")
    def memory_record(action: str, body: dict[str, Any] | None = None) -> dict[str, Any]:
        st = _memory()
        try:
            if action == "start":
                req = MemoryStartRequest(**(body or {}))
                st.start(req.name)
                msg = f"开始记录动作“{req.name.strip()}”（只记网页下发成功的手动动作）"
            elif action == "stop":
                req2 = MemoryStopRequest(**(body or {}))
                item = st.stop(req2.save)
                msg = (f"已保存动作记忆“{item['name']}”（{len(item['steps'])} 步）" if item
                       else "记录已结束（未保存：无动作或选择丢弃）")
            else:
                raise HTTPException(404, f"未知操作 {action}")
        except ValueError as exc:
            return {"success": False, "message": str(exc)}
        events.add("info", msg)
        return {"success": True, "message": msg}

    @app.post("/api/memory/{mid}/{action}")
    def memory_action(mid: int, action: str) -> dict[str, Any]:
        st = _memory()
        if action == "replay":
            with replay_lock:                          # R-04：双击不会拉起两个回放线程
                if _replay_active() is not None:
                    return {"success": False, "message": "已有回放在进行"}
                if st.recording is not None:
                    return {"success": False, "message": "正在记录动作，先结束记录"}
                try:
                    item = st.get(mid)
                except KeyError:
                    raise HTTPException(404, f"没有动作记忆 {mid}") from None
                if not item.get("steps"):
                    return {"success": False, "message": "这条记忆没有步骤"}
                bad = sorted({s.get("hw") for s in item["steps"]} - set(hw_sides))
                if bad:
                    return {"success": False, "message": f"记忆里的臂 {bad} 当前未启用"}
                _p, _a, state = _fb(item["steps"][0]["hw"])
                if state != ARMED:
                    return {"success": False, "message": "只在“已上电（ARMED）”状态回放"}
                rep = Replay(item)
                replay_box["r"] = rep
                threading.Thread(target=_replay_thread, args=(rep,), name="replay", daemon=True).start()
                events.add("info", f"开始回放“{item['name']}”（{len(item['steps'])} 步）")
                return {"success": True, "message": "开始回放", "replay": rep.describe()}
        rep = _replay_active()
        if action in ("pause", "resume", "stop"):
            if rep is None or rep.memory["id"] != mid:
                return {"success": False, "message": "这条记忆没有在回放"}
            if action == "pause":
                rep.resume.clear()
                rep.state = "paused"
                msg = f"回放暂停（当前步执行完后停住，第 {rep.index + 1} 步）"
            elif action == "resume":
                rep.resume.set()
                rep.state = "running"
                msg = "回放继续"
            else:
                rep.stop_req.set()
                rep.resume.set()
                msg = "回放停止中（已下发的动作不撤回；需要立即停住请用急停 / 停止滑台）"
            events.add("info", msg)
            return {"success": True, "message": msg, "replay": rep.describe()}
        raise HTTPException(404, f"未知操作 {action}")

    @app.delete("/api/memory/{mid}")
    def memory_delete(mid: int) -> dict[str, Any]:
        st = _memory()
        rep = _replay_active()
        if rep is not None and rep.memory["id"] == mid:
            return {"success": False, "message": "正在回放，不能删除"}
        try:
            st.delete(mid)
        except KeyError:
            raise HTTPException(404, f"没有动作记忆 {mid}") from None
        return {"success": True, "message": "已删除"}

    # ------------------------------------------------------------ 数据集复核（B-32，旧平台接口形状）
    def env(data: Any = None) -> dict[str, Any]:
        return {"ok": True, "data": clean(data if data is not None else {}), "ts": int(time.time() * 1000)}

    def _ds() -> DatasetStore:
        if datasets is None:
            raise HTTPException(404, "数据集浏览未启用")
        return datasets

    def ds_call(fn, *a):
        try:
            return env(fn(*a))
        except FileNotFoundError as exc:
            raise HTTPException(404, {"code": "NOT_FOUND", "message": str(exc)}) from None
        except PermissionError as exc:
            raise HTTPException(409, {"code": "IN_USE", "message": str(exc)}) from None
        except ValueError as exc:
            raise HTTPException(400, {"code": "BAD_REQUEST", "message": str(exc)}) from None

    @app.get("/api/datasets")
    def ds_list() -> dict[str, Any]:
        return env({"datasets": _ds().list(), "root": str(_ds().root)})

    @app.patch("/api/datasets/{dataset_id}")
    def ds_update(dataset_id: str, body: dict[str, Any]) -> dict[str, Any]:
        return ds_call(_ds().update_dataset, dataset_id, body)

    @app.delete("/api/datasets/{dataset_id}")
    def ds_delete(dataset_id: str) -> dict[str, Any]:
        r = ds_call(_ds().delete_dataset, dataset_id)
        events.add("warn", f"已删除数据集 {dataset_id}")
        return r

    @app.get("/api/datasets/{dataset_id}/stats")
    def ds_stats(dataset_id: str) -> dict[str, Any]:
        return ds_call(_ds().stats, dataset_id)

    @app.post("/api/datasets/{dataset_id}/split")
    def ds_split(dataset_id: str, body: dict[str, Any] | None = None) -> dict[str, Any]:
        return ds_call(_ds().split, dataset_id, body or {})

    @app.post("/api/datasets/{dataset_id}/clean")
    def ds_clean(dataset_id: str, body: dict[str, Any] | None = None) -> dict[str, Any]:
        r = ds_call(_ds().clean, dataset_id, body or {})
        if r["data"].get("applied"):
            events.add("info", f"数据集 {dataset_id}：{len(r['data']['issues'])} 条标记为无效")
        return r

    @app.post("/api/datasets/{dataset_id}/review/save")
    def ds_review_save(dataset_id: str) -> dict[str, Any]:
        return ds_call(_ds().review_saved, dataset_id)

    @app.get("/api/datasets/{dataset_id}/episodes/{episode_id}")
    def ds_episode(dataset_id: str, episode_id: str) -> dict[str, Any]:
        return ds_call(_ds().episode_detail, dataset_id, episode_id)

    @app.patch("/api/datasets/{dataset_id}/episodes/{episode_id}")
    def ds_episode_update(dataset_id: str, episode_id: str, body: dict[str, Any]) -> dict[str, Any]:
        return ds_call(_ds().update_episode, dataset_id, episode_id, body)

    @app.delete("/api/datasets/{dataset_id}/episodes/{episode_id}")
    def ds_episode_delete(dataset_id: str, episode_id: str) -> dict[str, Any]:
        return ds_call(_ds().delete_episode, dataset_id, episode_id)

    @app.get("/api/datasets/{dataset_id}/frame_image")
    def ds_frame_image(dataset_id: str, episode_id: str, camera: str, frame: int = 0, w: int = 0) -> Response:
        try:
            jpeg = _ds().frame_image(dataset_id, episode_id, camera, frame, max(0, min(w, 3840)))
        except FileNotFoundError as exc:
            raise HTTPException(404, {"code": "FRAME_IMAGE_NOT_FOUND", "message": str(exc)}) from None
        return Response(jpeg, media_type="image/jpeg", headers={"Cache-Control": "no-store"})

    @app.post("/api/gripper/{hw}/{name}")
    def gripper_action(hw: str, name: str) -> dict[str, Any]:
        if hw not in hw_sides or name not in GRIPPER_ACTIONS:
            raise HTTPException(404, f"未知操作 {hw}/{name}")
        return run(f"/{hw}/gripper/{name}", name, f"{HW_LABEL.get(hw, hw)} ")

    @app.post("/api/arm/{hw}/probe")
    def arm_probe(hw: str) -> dict[str, Any]:
        if hw not in hw_sides:
            raise HTTPException(404, f"未知臂 {hw}")
        ok, msg = backend.call_probe(hw, PROBE_TIMEOUT_S)
        if not ok:
            events.add("warn", f"{HW_LABEL.get(hw, hw)} 读取控制器参数失败：{msg}")
            return {"success": False, "message": msg, "data": None}
        try:
            data = json.loads(msg)
        except ValueError:
            return {"success": False, "message": f"回包不是 JSON：{msg[:200]}", "data": None}
        return {"success": True, "message": "已读取", "data": clean(data)}

    @app.post("/api/arm/{hw}/params")
    def arm_params(hw: str, req: ParamWriteRequest) -> dict[str, Any]:
        if hw not in hw_sides:
            raise HTTPException(404, f"未知臂 {hw}")
        payload = {"writes": [[w.axis, w.param, w.value] for w in req.writes], "save_rom": req.save_rom,
                   "expert": req.expert}
        ok, msg, data = backend.call_json(f"/{hw}/arm/write_params", payload, PARAMS_TIMEOUT_S)
        what = "、".join(f"轴{w.axis}.{w.param}={w.value:g}" for w in req.writes)
        events.add("info" if ok else "warn", f"{HW_LABEL.get(hw, hw)} 写控制器参数（{what}）：{msg}")
        return {"success": ok, "message": msg, "data": clean(data)}

    def _manual(hw: str) -> ManualCore:
        if manual is None:
            raise HTTPException(404, "手动面板未启用")
        if hw not in manual.arms:
            raise HTTPException(404, f"未知臂 {hw}")
        return manual

    @app.post("/api/manual/{hw}/jog")
    def manual_jog(hw: str, req: JogRequest) -> dict[str, Any]:
        core = _manual(hw)
        with manual_lock:                          # 同一时刻只规划一个点动（基准目标是共享状态）
            pos, age, state = _fb(hw)
            plan = core.plan_jog(hw, req.axis, req.delta, req.speed, state, pos, age, time.monotonic())
            if not plan.ok:
                events.add("warn", f"{HW_LABEL.get(hw, hw)} 点动被拒：{plan.message}")
                return {"success": False, "message": plan.message}
            ok, msg = backend.call_move(hw, plan.position, plan.axis_mask, plan.velocity, MOVE_TIMEOUT_S)
            if not ok:
                core.forget(hw, req.axis)
                events.add("warn", f"{HW_LABEL.get(hw, hw)} 点动失败：{msg}")
                return {"success": False, "message": msg}
        remember({"op": "goto", "hw": hw, "axis": req.axis, "target": plan.semantic_target, "speed": req.speed})
        return {"success": True, "message": plan.message, "target": plan.semantic_target}

    # ------------------------------------------------------------ 硬件设置（B-31）
    def _settings() -> SettingsStore:
        if settings is None:
            raise HTTPException(404, "硬件设置未启用")
        return settings

    def apply_settings(changes: dict[str, Any], what: str) -> dict[str, Any]:
        st = _settings()
        with settings_lock:
            plan = st.plan(changes)
            if not plan.ok:
                events.add("warn", f"{what}被拒：{plan.message}")
                return {"success": False, "message": plan.message, "results": {}}
            results: dict[str, dict[str, Any]] = {k: {"ok": True, "applied": "saved"} for k in plan.values}
            problems: list[str] = []
            for node, keys in plan.live.items():
                params: dict[str, Any] = {}
                for k in keys:
                    for n, param in BY_KEY[k].live:
                        if n == node:
                            params[param] = BY_KEY[k].ros_value(plan.values[k])
                ok, msg = backend.call_set_params(node, params, SETTINGS_TIMEOUT_S)
                for k in keys:
                    r = results[k]
                    if ok and r.get("applied") != "failed":
                        r["applied"] = "live"
                    elif not ok:
                        r.update(applied="failed", message=f"{node}：{msg}")
                if not ok:
                    problems.append(f"{node}：{msg}")
            try:
                st.commit(plan.values)
            except Exception as exc:  # noqa: BLE001
                events.add("error", f"{what}：写 overrides.yaml 失败：{exc}")
                return {"success": False, "message": f"写 overrides.yaml 失败：{exc}", "results": results}
            # U-02：/api/config 下发的派生值（力警告阈值、跟随误差上限、手动限值……）每次保存都按新参数重算，
            # 前端保存后重新拉取即可生效；原先只在“本地生效”的参数改动时重算，跟随误差上限等在线参数改了界面不跟
            cfg = st.config()
            if plan.local and manual is not None:
                manual.cfg = manual_config(cfg)
            station.update(web_config(cfg, bool(station.get("recording_available")), manual))
            if plan.local:
                for k in plan.local:
                    results[k]["applied"] = "live"
            restart_only = sorted({n for k in plan.values for n in BY_KEY[k].restart if not BY_KEY[k].live})
            for k in plan.values:
                if not BY_KEY[k].live and not BY_KEY[k].local:
                    results[k]["applied"] = "restart"
        labels = "、".join(BY_KEY[k].label for k in plan.values)
        msg = f"已保存：{labels}"
        if restart_only:
            msg += f"；需重启生效：{'、'.join(restart_only)}"
        if problems:
            msg += f"；在线生效失败（已保存，重启后生效）：{'；'.join(problems)}"
        events.add("warn" if problems else "info", f"{what}：{msg}")
        return {"success": True, "message": msg, "results": results, "restart": restart_only}

    @app.get("/api/settings")
    def get_settings() -> dict[str, Any]:
        st = _settings()
        with settings_lock:
            return clean(st.describe())

    @app.post("/api/settings")
    def post_settings(req: SettingsRequest) -> dict[str, Any]:
        return apply_settings(req.changes, "参数修改")

    @app.post("/api/settings/reset")
    def reset_settings(req: ResetRequest) -> dict[str, Any]:
        st = _settings()
        bad = [k for k in req.keys if k not in BY_KEY]
        if bad or not req.keys:
            raise HTTPException(400, f"未知参数：{bad}" if bad else "没有要恢复的参数")
        return apply_settings(st.base_values(req.keys), "恢复出厂值")

    @app.post("/api/settings/snapshots")
    def save_snapshot(req: SnapshotRequest) -> dict[str, Any]:
        st = _settings()
        try:
            with settings_lock:
                msg = st.save_snapshot(req.name.strip())
        except (ValueError, RuntimeError) as exc:
            return {"success": False, "message": str(exc)}
        events.add("info", msg)
        return {"success": True, "message": msg}

    @app.post("/api/settings/snapshots/{name}/load")
    def load_snapshot(name: str) -> dict[str, Any]:
        st = _settings()
        try:
            with settings_lock:
                changes = st.snapshot_changes(name)
        except ValueError as exc:
            return {"success": False, "message": str(exc)}
        if not changes:
            return {"success": True, "message": f"快照 {name} 与当前参数相同", "results": {}}
        return apply_settings(changes, f"加载快照 {name}")

    @app.delete("/api/settings/snapshots/{name}")
    def delete_snapshot(name: str) -> dict[str, Any]:
        st = _settings()
        try:
            with settings_lock:
                st.delete_snapshot(name)
        except ValueError as exc:
            return {"success": False, "message": str(exc)}
        events.add("info", f"快照 {name} 已删除")
        return {"success": True, "message": f"快照 {name} 已删除"}

    @app.post("/api/manual/{hw}/goto")
    def manual_goto(hw: str, req: GotoRequest) -> dict[str, Any]:
        _manual(hw)
        ok, msg, plan = op_goto(hw, req.axis, req.target, req.speed)
        events.add("info" if ok else "warn", f"{HW_LABEL.get(hw, hw)} 绝对定位：{msg}")
        if ok:
            remember({"op": "goto", "hw": hw, "axis": req.axis, "target": plan.semantic_target, "speed": req.speed})
        return {"success": ok, "message": msg, "target": plan.semantic_target}

    @app.post("/api/manual/{hw}/home")
    def manual_home(hw: str, req: HomeRequest) -> dict[str, Any]:
        _manual(hw)
        ok, msg, _mask = op_home(hw, req.axes)
        events.add("info" if ok else "warn", f"{HW_LABEL.get(hw, hw)} 回零：{msg}")
        if ok:
            remember({"op": "home", "hw": hw, "axes": req.axes})
        return {"success": ok, "message": msg}

    @app.post("/api/arm/{hw}/{name}")
    def arm_action(hw: str, name: str) -> dict[str, Any]:
        if hw not in hw_sides or name not in ARM_ACTIONS:
            raise HTTPException(404, f"未知操作 {hw}/{name}")
        if name == "stop":
            halt_manual(hw)
        return run(f"/{hw}/arm/{name}", name, f"{HW_LABEL.get(hw, hw)} ")

    @app.post("/api/force/{hw}/{name}")
    def force_action(hw: str, name: str) -> dict[str, Any]:
        if hw not in hw_sides or name not in FORCE_ACTIONS:
            raise HTTPException(404, f"未知操作 {hw}/{name}")
        return run(f"/{hw}/force/{name}", name, f"{HW_LABEL.get(hw, hw)} ")

    @app.post("/api/recorder/dataset")
    def recorder_dataset(req: DatasetRequest) -> dict[str, Any]:
        ok, msg = backend.call_set_dataset(req.name.strip(), req.task.strip(), DATASET_TIMEOUT_S)
        events.add("info" if ok else "warn", f"录制数据集：{msg}")
        return {"success": ok, "message": msg}

    @app.post("/api/recorder/{name}")
    def recorder_action(name: str) -> dict[str, Any]:
        if name not in RECORDER_ACTIONS:
            raise HTTPException(404, f"未知操作 {name}")
        return run(f"/recorder/{RECORDER_ACTIONS[name]}", name, "")

    def _cam(key: str, w: int) -> int:
        if key not in CAMERA_KEYS or previewer is None:
            raise HTTPException(404, f"没有相机 {key}")
        return max(0, min(int(w), 3840))

    @app.get("/api/camera/{key}/snapshot.jpg")
    def camera_snapshot(key: str, w: int = 0) -> Response:
        w = _cam(key, w)
        got = previewer.jpeg(key, w)
        if got is None:
            raise HTTPException(503, f"相机 {key} 无画面")
        return Response(got[1], media_type="image/jpeg", headers={"Cache-Control": "no-store"})

    @app.get("/api/camera/{key}/mjpeg")
    async def camera_mjpeg(request: Request, key: str, w: int = 960) -> StreamingResponse:
        """T-01：异步生成器。等帧用 asyncio.sleep（不占线程），只有取图 / 编码那一下进线程池；每拍检查客户端
        是否已断开。原先的同步生成器在相机没新帧时会在一个线程池线程里空转（最长 600 s），
        断开的流积累到 40 条就会占满线程池，连急停接口都排不上队。"""
        w = _cam(key, w)
        period = 1.0 / max(1.0, preview_fps)

        async def gen():
            last, idle_since = -1, time.monotonic()
            while True:
                if await request.is_disconnected():
                    return
                t0 = time.monotonic()
                got = await asyncio.to_thread(previewer.jpeg, key, w)
                if got is not None and got[0] != last:
                    last, idle_since = got[0], t0
                    yield (b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: " + str(len(got[1])).encode()
                           + b"\r\n\r\n" + got[1] + b"\r\n")
                elif t0 - idle_since > 600:                  # 相机 10 分钟没出新帧：结束流，前端会重连
                    return
                await asyncio.sleep(max(0.0, period - (time.monotonic() - t0)))

        return StreamingResponse(gen(), media_type="multipart/x-mixed-replace; boundary=frame",
                                 headers={"Cache-Control": "no-store"})

    snap_lock = threading.Lock()
    snap_box: dict[str, Any] = {"t": -1e9, "text": ""}

    def snapshot_text(max_age_s: float) -> str:
        """T-03：多个页面共用同一份序列化结果（快照取值与 JSON 编码都在线程里做，不占事件循环）。"""
        with snap_lock:
            now = time.monotonic()
            if now - snap_box["t"] >= max_age_s:
                snap_box["text"] = json.dumps(clean(backend.snapshot()), ensure_ascii=False)
                snap_box["t"] = now
            return snap_box["text"]

    @app.websocket("/ws")
    async def ws(sock: WebSocket) -> None:
        await sock.accept()
        period = 1.0 / push_hz
        try:
            while True:
                text = await asyncio.to_thread(snapshot_text, period * 0.5)
                try:                                         # T-03：假死连接（网络卡住）2 s 内踢掉
                    await asyncio.wait_for(sock.send_text(text), WS_SEND_TIMEOUT_S)
                except asyncio.TimeoutError:
                    await sock.close(code=1011)
                    return
                await asyncio.sleep(period)
        except (WebSocketDisconnect, RuntimeError):
            pass

    if static_dir is not None and (static_dir / "index.html").is_file():
        app.mount("/", SpaStaticFiles(directory=str(static_dir), html=True), name="web")   # 前端路由深链接回 index.html
    return app
