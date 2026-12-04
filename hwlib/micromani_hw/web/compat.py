"""旧前端兼容层（B-35）：让旧平台前端（ccoxo/E2EAPP_MicroMani 的 frontend/）直接跑在新后端上。

独立的 FastAPI 应用，由网关节点在 compat_port（默认 18082，旧前端默认连的端口）上提供；原生接口（8080）不变。
- 遥测：/ws 按旧前端 telemetryIngress.ts 的校验规则组帧（硬件侧顺序：jointPositions[0:6] = 硬件左臂语义轴
  X Y Z µm、Roll Pitch Yaw °；forceLeft = 硬件左 N、N·m；gripperPositions[0] = 硬件左 mm），另发 control_lease、
  log、record_status 消息。控制租约由后端持有（同旧平台“renewalOwner: backend”）：同一时刻只允许一个控制页面，
  其余用 ?mode=observe 观看。
- 读：/api/settings（旧 AppConfig：旧默认值 + 新平台实际值）、/api/hardware/status、/api/health、/api/record/status……
- 写：一律转发到原生接口（http://127.0.0.1:<port>），由原生接口做门控（只在 ARMED、越软限位拒绝、驱动再查），
  兼容层自己不发运动指令。
- 还没迁移的旧接口返回 501 {code: NOT_IMPLEMENTED}，页面显示“新平台暂未提供”，不会崩。
分期计划见 COLLAB 五-D。
"""
from __future__ import annotations

import asyncio
import copy
import json
import math
import time
import uuid
from pathlib import Path
from typing import Any, Callable

import httpx
from fastapi import FastAPI, HTTPException, Request, WebSocket, WebSocketDisconnect
from fastapi.responses import JSONResponse, Response, StreamingResponse
from fastapi.staticfiles import StaticFiles

from micromani_hw.web import compat_defaults

HW_SIDE = {"hw_left": "left", "hw_right": "right"}        # 旧平台“硬件左 / 右通道”
SAFETY_NAMES = {0: "OFFLINE", 1: "READY", 2: "ARMED", 3: "TELEOP", 4: "RECORDING", 5: "ESTOP_LATCHED"}
ENABLED_STATES = (2, 3, 4)
CAMERA_LABEL = {"global": "全局", "wrist_left": "左腕", "wrist_right": "右腕", "microscope": "显微"}
LEVEL = {"info": "INFO", "warn": "WARNING", "error": "ERROR", "debug": "DEBUG"}
STALE_S = 0.5


def now_ms() -> int:
    return int(time.time() * 1000)


def envelope(data: Any = None) -> dict[str, Any]:
    return {"ok": True, "data": data if data is not None else {}, "ts": now_ms()}


def _f(v: Any, default: float = 0.0) -> float:
    try:
        v = float(v)
    except (TypeError, ValueError):
        return default
    return v if math.isfinite(v) else default


def _fresh(item: Any) -> bool:
    return isinstance(item, dict) and _f(item.get("age_s"), 1e9) < STALE_S


class CompatContext:
    """组帧需要的静态信息：臂的轴映射（physical → 语义）与侧别。"""

    def __init__(self, station: Any) -> None:
        self.station = station
        self.arms = station.arms
        self.t0 = time.monotonic()
        self._hz = 0.0
        self._last = 0.0

    def semantic(self, hw: str, physical: list[float]) -> list[float]:
        a = self.arms.get(hw)
        if a is None or len(physical) < 6:
            return [0.0] * 6
        out = []
        for i in range(6):
            v = _f(physical[a.axis_map[i]]) * a.axis_sign[i]
            out.append(v * 1000.0 if i < 3 else v)             # mm → µm；转角保持度
        return out

    def tick_hz(self) -> float:
        now = time.monotonic()
        if self._last:
            inst = 1.0 / max(now - self._last, 1e-3)
            self._hz = inst if self._hz <= 0 else self._hz * 0.8 + inst * 0.2
        self._last = now
        return self._hz


def telemetry_frame(snap: dict[str, Any], ctx: CompatContext) -> dict[str, Any]:
    """原生快照 → 旧前端 TelemetryFrame（字段与校验规则见旧 frontend/src/stores/telemetryIngress.ts）。"""
    safety = snap.get("safety") or {}
    state = int(safety.get("state", 0)) if _fresh(safety) else 0
    latched = state == 5
    arms, grippers = snap.get("arms") or {}, snap.get("grippers") or {}
    force, fstat = snap.get("force") or {}, snap.get("force_status") or {}
    joints: list[float] = []
    grip_pos: list[float] = []
    motion_enabled: dict[str, Any] = {}
    axis_enabled: dict[str, list[Any]] = {}
    axis_confirmed: dict[str, list[bool]] = {}
    forces: dict[str, list[float]] = {}
    force_sides: dict[str, Any] = {}
    grip_sides: dict[str, Any] = {}
    for hw in ("hw_left", "hw_right"):
        side = HW_SIDE[hw]
        arm = arms.get(hw)
        online = _fresh(arm) and bool(arm.get("online"))
        joints += ctx.semantic(hw, list(arm.get("cmd_pos") or [])) if isinstance(arm, dict) else [0.0] * 6
        en = (state in ENABLED_STATES) if online else None
        motion_enabled[side] = en
        axis_enabled[side] = [en] * 6
        axis_confirmed[side] = [bool(en)] * 6
        g = grippers.get(hw)
        grip_pos.append(_f(g.get("opening_mm")) if isinstance(g, dict) else 0.0)
        g_ok = _fresh(g) and bool(g.get("online"))
        grip_sides[side] = {
            "ok": g_ok, "connected": g_ok, "enabled": bool(g_ok and g.get("enabled") and not g.get("disable_latched")),
            "initialized": bool(g_ok and g.get("initialized")),
            "positionMm": _f(g.get("opening_mm")) if isinstance(g, dict) else None,
            "temperatureC": _f(g.get("temperature_c")) if isinstance(g, dict) else None,
            "message": (g.get("fault_text") or g.get("error_text") or "") if isinstance(g, dict) else "离线",
        }
        fv = force.get(hw)
        ok_f = _fresh(fv)
        forces[side] = [_f(v) / 1000.0 for v in (fv.get("values") or [0.0] * 6)][:6] if ok_f else [0.0] * 6
        st = fstat.get(hw) if isinstance(fstat.get(hw), dict) else {}
        force_sides[side] = {"healthy": bool(ok_f and st.get("connected", True) and not st.get("error")),
                             "connected": bool(st.get("connected", ok_f)), "port": st.get("port", ""),
                             "sampleHz": _f(st.get("sample_hz")), "message": st.get("error", "")}
    rec = snap.get("recorder") or {}
    recording = state == 4
    cams = []
    for key, c in (snap.get("cameras") or {}).items():
        if key not in CAMERA_LABEL or not isinstance(c, dict):
            continue
        ok = _fresh(c) and bool(c.get("online"))
        cams.append({"key": key, "label": CAMERA_LABEL[key], "fps": _f(c.get("fps")),
                     "timestampSkewMs": 0.0, "frameAgeMs": _f(c.get("frame_age_s")) * 1000.0,
                     "health": "ok" if ok else ("error" if c.get("error") else "pending"),
                     "backend": "v4l2", "workerActive": ok})
    xr = snap.get("xr") or {}
    xr_ok = _fresh(xr) and bool(xr.get("connected"))
    teleop = snap.get("teleop") or {}
    clutch = list(teleop.get("clutch_engaged") or [False, False])
    hands = []
    for i, side in enumerate(("left", "right")):
        h = xr.get(side) or {}
        tracked = bool(xr_ok and h.get("tracked"))
        hands.append({"side": side, "pose": [0.0] * 6, "connected": tracked, "physicalConnected": xr_ok,
                      "calibrated": tracked, "clutchPressed": bool(clutch[i]) if i < len(clutch) else False,
                      "gripperPressed": _f(h.get("trigger")) > 0.5, "lastReadOk": tracked,
                      "openId": i, "deviceId": i, "serial": "PICO 4", "systemName": "PICO 4 / XRoboToolkit",
                      "message": "" if tracked else ("头显未连接" if not xr_ok else "手柄未追踪"),
                      "leftHanded": None, "gripperGapMm": None})
    nodes = {"hal": arms, "recorder": rec}
    return {
        "timestamp": now_ms(), "elapsedSec": time.monotonic() - ctx.t0,
        "jointPositions": joints, "gripperPositions": grip_pos,
        "motionEnabled": motion_enabled, "motionAxisEnabled": axis_enabled,
        "motionAxisEnabledConfirmed": axis_confirmed,
        "forceLeft": forces["left"], "forceRight": forces["right"],
        "forceStatus": {"source": "hkvl_serial", "sides": force_sides,
                        "safety": {"latched": latched, "canAcknowledge": latched,
                                   "reason": safety.get("last_estop_source", "") if latched else ""},
                        "calibration": {"state": "ready", "progress": 100}, "compliance": {"enabled": False}},
        "gripperStatus": {"running": any(s["ok"] for s in grip_sides.values()), "sides": grip_sides},
        "dangerIndex": 1.1 if latched else 0.0,
        "recording": recording, "episodeCount": int(rec.get("saved_episodes", 0) or 0),
        "frameCount": int(rec.get("frames", 0) or 0),
        "halOk": all(_fresh(arms.get(hw)) and arms[hw].get("online") for hw in ctx.arms) if ctx.arms else False,
        "wsOk": True, "cameras": cams, "teleopHands": hands,
        "queueDepth": {"left": 0, "right": 0},
        "resource": {"uiFps": 0.0, "wsHz": round(ctx.tick_hz(), 1), "cpuPct": 0.0, "memMb": 0.0},
        "processStatus": [
            {"name": "hal", "label": "ROS 2 驱动节点", "status": "running" if nodes["hal"] else "not_running",
             "cpuPct": 0.0, "memMb": 0.0},
            {"name": "backend", "label": "Web 网关", "status": "running", "cpuPct": 0.0, "memMb": 0.0},
            {"name": "recorder", "label": "录制节点", "status": "running" if _fresh(rec) else "not_running",
             "cpuPct": 0.0, "memMb": 0.0},
        ],
    }


def record_status(snap: dict[str, Any]) -> dict[str, Any]:
    rec = snap.get("recorder") or {}
    safety = snap.get("safety") or {}
    return {"active": bool(rec.get("dataset")), "recording": int(safety.get("state", 0)) == 4,
            "datasetName": rec.get("dataset", ""), "task": rec.get("task", ""),
            "frames": int(rec.get("frames", 0) or 0), "episodeCount": int(rec.get("saved_episodes", 0) or 0),
            "message": rec.get("message", ""), "state": rec.get("state_name", "")}


def app_config(station: Any, web_cfg: dict[str, Any]) -> dict[str, Any]:
    """旧 AppConfig：旧平台默认值打底，换上新平台实际值（硬件、端口、阈值、目录）。设置页完整映射在第 4 期。"""
    cfg = compat_defaults.default_config()
    cfg["hal"].update(baseUrl="ros2://micromani_station", wsUrl="", apiConfirmed=True, mode="real")
    nodes = station.nodes
    force = cfg["force"]
    force["source"] = "hkvl_serial"
    serial = force.setdefault("serial", {})
    for hw, side in HW_SIDE.items():
        a = station.arms.get(hw)
        hk = getattr(a, "hkvl", None) if a is not None else None
        port = getattr(hk, "port", "") if hk is not None else ""
        serial[f"{side}Port"] = port
    gr = cfg["gripper"]
    gr["strokeMm"] = 10
    for hw, side in HW_SIDE.items():
        a = station.arms.get(hw)
        pg = getattr(a, "pgea", None) if a is not None else None
        if pg is not None:
            gr[f"{side}Port"] = getattr(pg, "port", gr.get(f"{side}Port"))
            gr[f"{side}SlaveId"] = getattr(pg, "slave", gr.get(f"{side}SlaveId"))
    sw = nodes.get("safety_supervisor", {})
    fw = sw.get("force_warn_n", [2.0, 2.0, 3.0])
    mw = sw.get("moment_warn_nm", [0.02, 0.02, 0.02])
    cfg["safety"].update(fxyWarnN=float(max(fw[0], fw[1])), fzWarnN=float(fw[2]), momentWarnNm=float(max(mw)))
    rec = nodes.get("recorder", {})
    cfg["storage"].update(datasetRoot=str(rec.get("dataset_root", "~/micromani_datasets")),
                          recordFps=int(rec.get("fps", 30)), recordForce=bool(rec.get("record_force", True)))
    cam = cfg["cameras"]
    cam["microscopeEnabled"] = bool((web_cfg.get("camera_info") or {}).get("microscope", {}).get("connected"))
    cfg["platform"] = {"name": "micromani_station", "middleware": "ROS 2 Humble", "teleop": "PICO 4",
                       "gripper": "DH PGEA-2-10", "force": "HKVL-36A", "slide": "MC600",
                       "contract": web_cfg.get("contract")}
    return cfg


def hardware_status(snap: dict[str, Any]) -> dict[str, Any]:
    cams = snap.get("cameras") or {}
    cam_ok = [k for k, c in cams.items() if _fresh(c) and c.get("online")]
    fst = snap.get("force_status") or {}
    f_ok = [hw for hw, s in fst.items() if isinstance(s, dict) and s.get("connected") and not s.get("error")]
    grs = snap.get("grippers") or {}
    g_ok = [hw for hw, g in grs.items() if _fresh(g) and g.get("online")]
    xr = snap.get("xr") or {}
    return {
        "camera": {"ok": bool(cam_ok), "message": f"在线 {len(cam_ok)}/{len(cams)}：{', '.join(cam_ok) or '无'}"},
        "force": {"ok": len(f_ok) == len(fst) and bool(fst), "message": f"HKVL-36A 在线 {len(f_ok)}/{len(fst)}",
                  "source": "hkvl_serial"},
        "gripper": {"ok": len(g_ok) == len(grs) and bool(grs), "message": f"PGEA 在线 {len(g_ok)}/{len(grs)}"},
        "omega7": {"ok": bool(_fresh(xr) and xr.get("connected")), "message": "新平台遥操作设备为 PICO 4", "hands": []},
        "pico": {"ok": bool(_fresh(xr) and xr.get("connected")),
                 "message": "已连接" if _fresh(xr) and xr.get("connected") else "未连接"},
        "runtime": {"backendDeployment": {"restartRequired": False, "message": "", "latestPath": None},
                    "halDeployment": {"restartRequired": False, "message": "", "components": {}}},
    }


class ControlLease:
    """同一时刻一个控制页面（同旧平台 ControlWatchdog.register）；网关自身就是执行侧，租约由后端持有。"""

    def __init__(self) -> None:
        self.owner: str | None = None

    def acquire(self) -> str | None:
        if self.owner is not None:
            return None
        self.owner = uuid.uuid4().hex
        return self.owner

    def release(self, sid: str | None) -> None:
        if sid is not None and self.owner == sid:
            self.owner = None


def create_compat_app(backend: Any, station: Any, web_cfg: dict[str, Any], events: Any, native_base: str,
                      static_dir: Path | None = None, push_hz: float = 20.0,
                      on_browser_lost: Callable[[str], None] | None = None,
                      transport: httpx.AsyncBaseTransport | None = None) -> FastAPI:
    """native_base：原生网关地址（http://127.0.0.1:8080），写类请求转发过去。
    on_browser_lost：控制页面断开时调用（遥操作 / 录制中断开 → 网关据此停遥操作；同旧平台“运动中断开才急停”）。"""
    app = FastAPI(title="micromani old-frontend compat", docs_url=None, redoc_url=None)
    ctx = CompatContext(station)
    lease = ControlLease()
    client = httpx.AsyncClient(base_url=native_base, timeout=90.0, transport=transport)

    async def native(method: str, path: str, **kw) -> Any:
        try:
            r = await client.request(method, path, **kw)
        except httpx.HTTPError as exc:
            raise HTTPException(503, {"code": "NATIVE_UNAVAILABLE", "message": f"原生网关不可用：{exc}"}) from None
        try:
            body = r.json()
        except ValueError:
            body = {"message": r.text}
        if r.status_code >= 400:
            detail = body.get("detail") if isinstance(body, dict) else body
            raise HTTPException(r.status_code, detail if isinstance(detail, dict) else {"code": "NATIVE_ERROR",
                                                                                         "message": str(detail)})
        return body

    def command_result(body: Any) -> dict[str, Any]:
        """原生 {success, message} → 旧外壳；失败时 ok=false（旧 postCommand 据此报错）。"""
        if isinstance(body, dict) and body.get("success") is False:
            return {"ok": False, "message": body.get("message", "后端拒绝请求"), "ts": now_ms()}
        return envelope(body)

    # ------------------------------------------------------------ 只读
    @app.get("/api/health")
    def health() -> dict[str, Any]:
        snap = backend.snapshot()
        return {"ok": True, "hal": {"connected": bool(telemetry_frame(snap, ctx)["halOk"]), "mode": "real",
                                    "version": "micromani_station"},
                "hardware": hardware_status(snap), "ts": now_ms()}

    @app.get("/api/hardware/status")
    def hw_status() -> dict[str, Any]:
        return hardware_status(backend.snapshot())

    @app.get("/api/settings")
    def settings() -> dict[str, Any]:
        return app_config(station, web_cfg)

    @app.get("/api/record/status")
    def rec_status() -> dict[str, Any]:
        return envelope(record_status(backend.snapshot()))

    # 只读占位：让对应页面显示“空”而不是报错（真正功能在后续期次）
    @app.get("/api/motion/origin")
    def motion_origin() -> dict[str, Any]:
        motion = app_config(station, web_cfg)["motion"]
        return envelope({k: copy.deepcopy(motion.get(k)) for k in ("origin", "homeReference", "workOriginOffset")}
                        | {"previousRestore": {"available": False, "restorable": False,
                                               "message": "新平台工作原点在“手动”页记录（第 2 期接入）"}})

    @app.get("/api/teleop/mapping/status")
    def mapping_status() -> dict[str, Any]:
        return envelope({"confirmed": True, "device": "PICO 4", "message": "新平台映射由 sides.yaml 固定"})

    @app.get("/api/replay/status")
    def replay_status() -> dict[str, Any]:
        return envelope({"active": False, "phase": "idle", "frame": 0, "totalFrames": 0,
                         "warning": "新平台暂未提供“回放到机器人”（B-35 第 5 期）"})

    @app.get("/api/models")
    def models() -> dict[str, Any]:
        return envelope({"models": [], "activeModelId": ""})

    @app.get("/api/fine_tune/jobs")
    def fine_tune_jobs() -> dict[str, Any]:
        return envelope({"jobs": []})

    # ------------------------------------------------------------ 安全（转发原生）
    @app.post("/api/motion/emergency_stop")
    async def estop(_req: Request) -> dict[str, Any]:
        return command_result(await native("POST", "/api/safety/estop"))

    @app.post("/api/motion/safety/acknowledge")
    async def ack(_req: Request) -> dict[str, Any]:
        return command_result(await native("POST", "/api/safety/ack"))

    @app.post("/api/runtime/release_handles")
    @app.post("/api/runtime/shutdown")
    async def runtime(_req: Request) -> dict[str, Any]:
        return envelope({"note": "新平台由 ROS 2 launch 管理进程，页面关闭不释放硬件"})

    # ------------------------------------------------------------ 数据集（B-32 已是旧形状：直通）
    @app.api_route("/api/datasets", methods=["GET"])
    @app.api_route("/api/datasets/{rest:path}", methods=["GET", "POST", "PATCH", "DELETE"])
    async def datasets(request: Request, rest: str = "") -> Response:
        path = "/api/datasets" + (f"/{rest}" if rest else "")
        try:
            r = await client.request(request.method, path, params=dict(request.query_params),
                                     content=await request.body(),
                                     headers={"content-type": request.headers.get("content-type", "application/json")})
        except httpx.HTTPError as exc:
            raise HTTPException(503, {"code": "NATIVE_UNAVAILABLE", "message": str(exc)}) from None
        return Response(r.content, status_code=r.status_code, media_type=r.headers.get("content-type"))

    # ------------------------------------------------------------ 相机预览（直通原生 MJPEG / 快照）
    @app.get("/api/cameras/{key}/stream")
    async def cam_stream(key: str, w: int = 960) -> StreamingResponse:
        req = client.build_request("GET", f"/api/camera/{key}/mjpeg", params={"w": w}, timeout=None)
        try:
            r = await client.send(req, stream=True)
        except httpx.HTTPError as exc:
            raise HTTPException(503, str(exc)) from None
        if r.status_code != 200:
            await r.aclose()
            raise HTTPException(r.status_code, f"相机 {key} 无画面")

        async def gen():
            try:
                async for chunk in r.aiter_raw():
                    yield chunk
            finally:
                await r.aclose()
        return StreamingResponse(gen(), media_type=r.headers.get("content-type", "multipart/x-mixed-replace"),
                                 headers={"Cache-Control": "no-store"})

    @app.get("/api/cameras/{key}/snapshot")
    async def cam_snapshot(key: str, w: int = 0) -> Response:
        r = await client.get(f"/api/camera/{key}/snapshot.jpg", params={"w": w})
        return Response(r.content, status_code=r.status_code, media_type=r.headers.get("content-type", "image/jpeg"))

    # ------------------------------------------------------------ 遥测
    @app.websocket("/ws")
    async def ws(sock: WebSocket) -> None:
        await sock.accept()
        observe = sock.query_params.get("mode") == "observe"
        sid = None
        if not observe:
            sid = lease.acquire()
            if sid is None:
                await sock.close(code=1008, reason="another browser owns control; use ?mode=observe")
                return
        lock = asyncio.Lock()

        async def send(msg: dict[str, Any]) -> None:
            async with lock:
                await sock.send_text(json.dumps(msg, ensure_ascii=False, allow_nan=False))

        async def drain() -> None:                     # 只为发现断开
            try:
                while True:
                    await sock.receive_text()
            except (WebSocketDisconnect, RuntimeError):
                return

        recv = asyncio.create_task(drain())
        last_event_t = time.time()
        log_id = 0
        last_rec: Any = None
        period = 1.0 / max(1.0, push_hz)
        try:
            if sid is not None:
                await send({"type": "control_lease", "data": {"sessionId": sid, "renewalOwner": "backend",
                                                              "status": "active", "ttlMs": 2500,
                                                              "restartRequired": False}})
            while not recv.done():
                snap = await asyncio.to_thread(backend.snapshot)
                await send({"type": "telemetry", "data": telemetry_frame(snap, ctx)})
                rs = record_status(snap)
                if rs != last_rec:
                    last_rec = rs
                    await send({"type": "record_status", "data": rs})
                for e in snap.get("events") or []:
                    t = _f(e.get("t"))
                    if t <= last_event_t:
                        continue
                    last_event_t = t
                    log_id += 1
                    await send({"type": "log", "data": {"id": log_id, "ts": int(t * 1000), "channel": "[BACKEND]",
                                                        "level": LEVEL.get(e.get("level", "info"), "INFO"),
                                                        "msg": str(e.get("text", ""))}})
                await asyncio.sleep(period)
        except (WebSocketDisconnect, RuntimeError):
            pass
        finally:
            recv.cancel()
            lease.release(sid)
            if sid is not None and on_browser_lost is not None:
                on_browser_lost("控制页面断开")

    # ------------------------------------------------------------ 未迁移
    @app.api_route("/api/{rest:path}", methods=["GET", "POST", "PUT", "PATCH", "DELETE"])
    async def not_implemented(rest: str) -> JSONResponse:
        return JSONResponse({"detail": {"code": "NOT_IMPLEMENTED",
                                        "message": f"新平台兼容层暂未提供 /api/{rest}（B-35 分期迁移中）"}},
                            status_code=501)

    if static_dir is not None and (static_dir / "index.html").is_file():
        app.mount("/", StaticFiles(directory=str(static_dir), html=True), name="web")
    return app
