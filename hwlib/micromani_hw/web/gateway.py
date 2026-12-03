"""Web 网关：FastAPI 应用工厂。与 ROS 无关，ROS 薄壳（web_gateway_node）只实现 Backend。

接口（前端 web/frontend/src/types.ts 是同一份契约）：
  GET  /api/config                     平台静态配置（左右映射、轴名、软限位……，来自 config/sides.yaml）
  GET  /api/snapshot                   当前状态快照
  WS   /ws                             按 push_hz 推送状态快照（JSON）
  POST /api/safety/{name}              estop / ack / arm / disarm / start_teleop / stop_teleop / start_recording / stop_recording
  POST /api/gripper/{hw}/{name}        initialize / enable / disable / clear_error
  POST /api/arm/{hw}/{name}            stop
  POST /api/recorder/dataset           {name, task}：打开 / 新建数据集，或只改任务（micromani_msgs/SetDataset）
  POST /api/recorder/{name}            save / discard（待处理片段）
  其余路径                              web/dist 静态页面
只开放白名单内的 std_srvs/Trigger 服务；网关本身不直接发运动指令，所有安全约束仍由 safety_supervisor 与驱动执行。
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

from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel, Field

from micromani_hw.config import HW_SIDES, StationConfig

SAFETY_ACTIONS = ("estop", "ack", "arm", "disarm", "start_teleop", "stop_teleop", "start_recording", "stop_recording")
GRIPPER_ACTIONS = ("initialize", "enable", "disable", "clear_error")
ARM_ACTIONS = ("stop",)
RECORDER_ACTIONS = {"save": "save_episode", "discard": "discard_episode"}
DEFAULT_TIMEOUT_S = 3.0
SLOW_TIMEOUT_S = {"initialize": 12.0,           # 夹爪初始化最长约 8 s
                  "save": 300.0, "discard": 30.0}   # 保存 = 视频编码 + finalize，长片段可能几十秒
DATASET_TIMEOUT_S = 180.0                       # 首次打开要拉起写入进程并导入 torch / lerobot
ESTOP_TIMEOUT_S = 1.0

ACTION_LABEL = {
    "estop": "急停", "ack": "复位急停", "arm": "使能", "disarm": "失能", "start_teleop": "开始遥操作",
    "stop_teleop": "停止遥操作", "start_recording": "开始录制", "stop_recording": "停止录制",
    "initialize": "夹爪初始化", "enable": "夹爪使能", "disable": "夹爪断使能", "clear_error": "夹爪清错", "stop": "滑台停止",
    "save": "保存片段", "discard": "丢弃片段",
}
HW_LABEL = {"hw_left": "硬件左臂", "hw_right": "硬件右臂"}
AXIS_NAMES = ["X", "Y", "Z", "Roll", "Pitch", "Yaw"]
AXIS_UNITS = ["mm", "mm", "mm", "°", "°", "°"]


class Backend(Protocol):
    def snapshot(self) -> dict[str, Any]: ...
    def call_trigger(self, service: str, timeout_s: float) -> tuple[bool, str]: ...
    def call_set_dataset(self, name: str, task: str, timeout_s: float) -> tuple[bool, str]: ...


class DatasetRequest(BaseModel):
    name: str = Field(min_length=1, max_length=120)
    task: str = Field(default="", max_length=500)


class EventLog:
    """线程安全的事件环形缓冲（状态切换、故障、操作结果）。"""

    def __init__(self, maxlen: int = 100) -> None:
        self._q: deque[dict[str, Any]] = deque(maxlen=maxlen)
        self._lock = threading.Lock()

    def add(self, level: str, text: str, t: float | None = None) -> None:
        with self._lock:
            self._q.append({"t": time.time() if t is None else t, "level": level, "text": text})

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


def web_config(cfg: StationConfig, recording_available: bool = False) -> dict[str, Any]:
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
                      "soft_min": a.soft_min, "soft_max": a.soft_max, "has_gripper": a.pgea is not None}
                 for hw, a in cfg.arms.items()},
        "gripper_max_mm": 10.0,
        "following_error_limit": list(fel) if fel else None,
        "force_warn": fwarn + mwarn,          # Fx Fy Fz（mN）Mx My Mz（mN·m），按通道比较绝对值（同旧平台 forceChannelLevel）
        "cameras": ["microscope", "global", "wrist_left", "wrist_right"],
        "recording_available": recording_available,
    }


def create_app(backend: Backend, station: dict[str, Any], events: EventLog,
               static_dir: Path | None = None, push_hz: float = 10.0) -> FastAPI:
    app = FastAPI(title="micromani_station gateway", docs_url="/api/docs", openapi_url="/api/openapi.json")
    hw_sides = set(station.get("arms", {})) or set(HW_SIDES)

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
        return run(f"/safety/{name}", name, "")

    @app.post("/api/gripper/{hw}/{name}")
    def gripper_action(hw: str, name: str) -> dict[str, Any]:
        if hw not in hw_sides or name not in GRIPPER_ACTIONS:
            raise HTTPException(404, f"未知操作 {hw}/{name}")
        return run(f"/{hw}/gripper/{name}", name, f"{HW_LABEL.get(hw, hw)} ")

    @app.post("/api/arm/{hw}/{name}")
    def arm_action(hw: str, name: str) -> dict[str, Any]:
        if hw not in hw_sides or name not in ARM_ACTIONS:
            raise HTTPException(404, f"未知操作 {hw}/{name}")
        return run(f"/{hw}/arm/{name}", name, f"{HW_LABEL.get(hw, hw)} ")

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

    @app.websocket("/ws")
    async def ws(sock: WebSocket) -> None:
        await sock.accept()
        period = 1.0 / push_hz
        try:
            while True:
                snap = await asyncio.to_thread(backend.snapshot)
                await sock.send_text(json.dumps(clean(snap), ensure_ascii=False))
                await asyncio.sleep(period)
        except (WebSocketDisconnect, RuntimeError):
            pass

    if static_dir is not None and (static_dir / "index.html").is_file():
        app.mount("/", StaticFiles(directory=str(static_dir), html=True), name="web")
    return app
