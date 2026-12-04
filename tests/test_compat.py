"""B-35 第 1 期：旧前端兼容层（遥测帧按旧前端 telemetryIngress.ts 的规则校验、控制租约、转发、直通、501 兜底）。"""
from __future__ import annotations

import json
import math
import time
from pathlib import Path

import httpx
from fastapi.testclient import TestClient

from micromani_hw.config import load
from micromani_hw.web.compat import app_config, create_compat_app, record_status, telemetry_frame, CompatContext
from micromani_hw.web.gateway import web_config

ROOT = Path(__file__).resolve().parents[1]


def snapshot(state=2, age=0.01):
    arm = lambda x: {"online": True, "cmd_pos": [x, 0.2, 0.3, 1.5, 0.0, -0.25], "age_s": age}   # noqa: E731
    grip = {"online": True, "enabled": True, "initialized": True, "disable_latched": False, "opening_mm": 6.5,
            "temperature_c": 31, "age_s": age}
    return {
        "safety": {"state": state, "state_name": "ARMED", "last_estop_source": "web", "age_s": age},
        "arms": {"hw_left": arm(1.0), "hw_right": arm(2.0)},
        "grippers": {"hw_left": grip, "hw_right": dict(grip, opening_mm=3.0)},
        "force": {"hw_left": {"values": [1000.0, -500.0, 2500.0, 10.0, 0.0, 0.0], "age_s": age},
                  "hw_right": {"values": [0.0] * 6, "age_s": 5.0}},
        "force_status": {"hw_left": {"connected": True, "port": "/dev/ttyUSB2", "sample_hz": 998.0, "error": ""},
                         "hw_right": {"connected": False, "port": "/dev/ttyUSB3", "error": "断开"}},
        "recorder": {"dataset": "ds", "task": "插装", "frames": 12, "saved_episodes": 3, "state_name": "RECORDING",
                     "age_s": age},
        "cameras": {"global": {"online": True, "fps": 29.8, "frame_age_s": 0.02, "age_s": age},
                    "microscope": {"online": False, "fps": 0.0, "error": "未接入", "age_s": age}},
        "xr": {"connected": True, "left": {"tracked": True, "trigger": 0.8}, "right": {"tracked": False}, "age_s": age},
        "teleop": {"clutch_engaged": [True, False]},
        "events": [{"t": time.time() + 1, "level": "warn", "text": "测试事件"}],
    }


def finite(v):
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


def check_like_old_frontend(f):
    """旧 frontend/src/stores/telemetryIngress.ts parseTelemetryFrame 的同等检查。"""
    for k in ("timestamp", "elapsedSec", "dangerIndex", "episodeCount", "frameCount"):
        assert finite(f[k]), k
    for k in ("halOk", "wsOk", "recording"):
        assert isinstance(f[k], bool), k
    for k, n in (("jointPositions", 12), ("gripperPositions", 2), ("forceLeft", 6), ("forceRight", 6)):
        assert len(f[k]) == n and all(finite(v) for v in f[k]), k
    assert all(finite(f["resource"][k]) for k in ("uiFps", "wsHz", "cpuPct", "memMb"))
    assert all(finite(f["queueDepth"][k]) for k in ("left", "right"))
    for c in f["cameras"]:
        assert c["key"] in ("global", "wrist_left", "wrist_right", "microscope") and isinstance(c["label"], str)
        assert c["health"] in ("ok", "warn", "error", "checking", "pending")
        assert all(finite(c[k]) for k in ("fps", "timestampSkewMs", "frameAgeMs"))
    for h in f["teleopHands"]:
        assert h["side"] in ("left", "right") and len(h["pose"]) == 6
        assert all(isinstance(h[k], bool) for k in ("connected", "calibrated", "clutchPressed", "gripperPressed", "lastReadOk"))
        assert all(finite(h[k]) for k in ("openId", "deviceId")) and all(isinstance(h[k], str) for k in ("serial", "systemName", "message"))
    for p in f["processStatus"]:
        assert all(isinstance(p[k], str) for k in ("name", "label", "status")) and finite(p["cpuPct"]) and finite(p["memMb"])
    for side in ("left", "right"):
        assert f["motionEnabled"][side] in (True, False, None) and len(f["motionAxisEnabled"][side]) == 6
        assert all(isinstance(v, bool) for v in f["motionAxisEnabledConfirmed"][side])
    s = f["forceStatus"]["safety"]
    assert isinstance(s["latched"], bool) and isinstance(s["canAcknowledge"], bool)
    json.dumps(f, allow_nan=False)


def station():
    return load(ROOT / "config" / "sides.yaml")


def test_telemetry_frame_units_sides_and_contract():
    st = station()
    f = telemetry_frame(snapshot(), CompatContext(st))
    check_like_old_frontend(f)
    a = st.arms["hw_left"]
    expect_x = [1.0, 0.2, 0.3, 1.5, 0.0, -0.25][a.axis_map[0]] * a.axis_sign[0] * 1000.0
    assert f["jointPositions"][0] == expect_x                          # 硬件左臂 X，µm
    assert f["gripperPositions"] == [6.5, 3.0] and f["motionEnabled"] == {"left": True, "right": True}
    assert f["forceLeft"][:3] == [1.0, -0.5, 2.5] and f["forceRight"] == [0.0] * 6     # mN → N；右侧数据过期置零
    assert f["forceStatus"]["sides"]["left"]["healthy"] and not f["forceStatus"]["sides"]["right"]["healthy"]
    assert not f["forceStatus"]["safety"]["latched"] and f["halOk"] and not f["recording"]
    assert [c["health"] for c in f["cameras"]] == ["ok", "error"]
    assert f["teleopHands"][0]["clutchPressed"] and f["teleopHands"][0]["gripperPressed"]
    assert not f["teleopHands"][1]["connected"]
    latched = telemetry_frame(snapshot(state=5), CompatContext(st))
    assert latched["forceStatus"]["safety"] == {"latched": True, "canAcknowledge": True, "reason": "web"}
    assert latched["motionEnabled"] == {"left": False, "right": False}
    stale = telemetry_frame(snapshot(age=3.0), CompatContext(st))
    check_like_old_frontend(stale)
    assert stale["motionEnabled"] == {"left": None, "right": None} and not stale["halOk"]
    assert record_status(snapshot(state=4))["recording"] is True


def test_app_config_is_full_old_config_with_new_values():
    st = station()
    cfg = app_config(st, web_config(st))
    assert set(cfg) >= {"hal", "cameras", "force", "motion", "gripper", "safety", "storage", "teleop"}
    assert cfg["force"]["source"] == "hkvl_serial" and cfg["gripper"]["strokeMm"] == 10
    assert cfg["storage"]["recordFps"] == 30 and cfg["platform"]["teleop"] == "PICO 4"


class FakeBackend:
    def __init__(self):
        self.snap = snapshot()

    def snapshot(self):
        return self.snap


class Events:
    def __init__(self):
        self.items = []

    def add(self, level, text):
        self.items.append((level, text))


def native_transport(calls):
    def handler(request: httpx.Request) -> httpx.Response:
        calls.append((request.method, request.url.path, request.url.query.decode(), request.content))
        if request.url.path == "/api/safety/estop":
            return httpx.Response(200, json={"success": True, "message": "已急停"})
        if request.url.path == "/api/safety/ack":
            return httpx.Response(200, json={"success": False, "message": "还有故障"})
        if request.url.path.startswith("/api/datasets"):
            return httpx.Response(200, json={"ok": True, "data": {"datasets": []}, "ts": 1})
        if request.url.path == "/api/origin":
            return httpx.Response(200, json={"hw_left": {"current": [1.0, 2.0, 3.0, 0.5, 0.0, 0.0], "t": 10.0,
                                                         "previous": None},
                                             "hw_right": {"current": None, "previous": None, "t": None}})
        if request.url.path == "/api/force/hw_right/tare":
            return httpx.Response(200, json={"success": False, "message": "右侧离线"})
        if request.method == "POST" and request.url.path.split("/")[2] in ("safety", "arm", "manual", "origin",
                                                                          "gripper", "force"):
            return httpx.Response(200, json={"success": True, "message": "ok"})
        return httpx.Response(404, json={"detail": "nope"})
    return httpx.MockTransport(handler)


def make_client(calls, lost=None):
    st = station()
    app = create_compat_app(FakeBackend(), st, web_config(st), Events(), "http://native", push_hz=50.0,
                            on_browser_lost=lost, transport=native_transport(calls))
    return TestClient(app)


def test_ws_lease_telemetry_log_and_observer():
    calls, lost = [], []
    c = make_client(calls, lost=lost.append)
    with c.websocket_connect("/ws") as ws:
        lease = json.loads(ws.receive_text())
        assert lease["type"] == "control_lease" and lease["data"]["renewalOwner"] == "backend"
        assert lease["data"]["status"] == "active" and lease["data"]["sessionId"]
        seen = {}
        for _ in range(6):
            m = json.loads(ws.receive_text())
            seen.setdefault(m["type"], m["data"])
        check_like_old_frontend(seen["telemetry"])
        assert seen["record_status"]["datasetName"] == "ds"
        assert seen["log"]["msg"] == "测试事件" and seen["log"]["level"] == "WARNING"
        with c.websocket_connect("/ws?mode=observe") as obs:            # 观察者：无租约，照常收遥测
            assert json.loads(obs.receive_text())["type"] == "telemetry"
        try:
            with c.websocket_connect("/ws") as second:                  # 第二个控制页面被拒
                second.receive_text()
            raise AssertionError("第二个控制连接应被关闭")
        except Exception as exc:  # noqa: BLE001
            assert "1008" in str(getattr(exc, "code", exc)) or getattr(exc, "code", None) == 1008
    time.sleep(0.1)
    assert lost == ["控制页面断开"]
    with c.websocket_connect("/ws") as ws:                              # 断开后租约释放，可重新获得
        assert json.loads(ws.receive_text())["type"] == "control_lease"


def test_forwarding_passthrough_and_not_implemented():
    calls = []
    c = make_client(calls)
    assert c.post("/api/motion/emergency_stop").json()["ok"] is True
    r = c.post("/api/motion/safety/acknowledge").json()
    assert r["ok"] is False and r["message"] == "还有故障"                 # 旧 postCommand 据 ok=false 报错
    assert c.get("/api/datasets").json()["data"] == {"datasets": []}
    c.patch("/api/datasets/ds1/episodes/episode_000001", json={"status": "valid"})
    assert calls[-1][:2] == ("PATCH", "/api/datasets/ds1/episodes/episode_000001")
    assert json.loads(calls[-1][3]) == {"status": "valid"}
    r = c.post("/api/auto/start")
    assert r.status_code == 501 and r.json()["detail"]["code"] == "NOT_IMPLEMENTED"
    assert c.get("/api/settings").json()["force"]["source"] == "hkvl_serial"
    hw = c.get("/api/hardware/status").json()
    assert hw["force"]["ok"] is False and "1/2" in hw["force"]["message"] and hw["pico"]["ok"]
    assert c.get("/api/record/status").json()["data"]["active"] is True
    assert c.get("/api/health").json()["ok"] is True
    assert c.get("/api/replay/status").json()["data"]["active"] is False
    assert c.get("/api/models").json()["data"]["models"] == [] and c.get("/api/fine_tune/jobs").json()["ok"]
    assert "previousRestore" in c.get("/api/motion/origin").json()["data"]


def test_phase2_manual_safety_gripper_force_origin():
    calls = []
    c = make_client(calls)
    sent = lambda: (calls[-1][0], calls[-1][1], json.loads(calls[-1][3]) if calls[-1][3] else None)  # noqa: E731
    r = c.post("/api/motion/right/enable_all").json()                   # 快照已是 ARMED → 不再发
    assert r["ok"] and "两臂" in r["data"]["message"] and not calls
    c.post("/api/motion/left/disable_all")
    assert sent()[:2] == ("POST", "/api/safety/disarm")
    c.post("/api/motion/left/stop")
    assert sent()[:2] == ("POST", "/api/arm/hw_left/stop")
    c.post("/api/motion/right/home", json={"axes": ["X", "Yaw"]})
    assert sent() == ("POST", "/api/manual/hw_right/home", {"axes": 0b100001})
    c.post("/api/motion/manual_axis_move", json={"side": "left", "axis": "Z", "direction": -1, "step": 50,
                                                 "speedMode": "medium"})
    assert sent() == ("POST", "/api/manual/hw_left/jog", {"axis": 2, "delta": -0.05, "speed": 0.0})   # µm → mm
    c.post("/api/motion/manual_axis_move", json={"side": "right", "axis": "Roll", "direction": 1, "step": 0.5,
                                                 "speedMode": "fine"})
    m = sent()[2]
    assert m["axis"] == 3 and m["delta"] == 0.5 and 0 < m["speed"] < 2.0
    assert c.post("/api/motion/manual_axis_move", json={"side": "up", "axis": "X", "direction": 1, "step": 1,
                                                        "speedMode": "fine"}).status_code == 404
    calls.clear()
    assert c.post("/api/motion/home_all").json()["ok"]
    assert [x[1] for x in calls] == ["/api/origin/hw_left/goto", "/api/origin/hw_right/goto"]
    o = c.post("/api/motion/left/origin/capture").json()["data"]["origin"]
    assert o["leftValid"] and not o["rightValid"] and o["leftPulse"][:3] == [1000.0, 2000.0, 3000.0]
    assert c.get("/api/settings").json()["motion"]["origin"]["valid"] is False      # 不显示旧平台机器的原点
    c.post("/api/gripper/left/command", json={"side": "left", "command": "target", "targetMm": 4.5,
                                              "forceLimitN": 2.0})
    assert sent() == ("POST", "/api/gripper/hw_left/move", {"opening_mm": 4.5, "force_pct": 100, "speed_pct": 50})
    c.post("/api/gripper/right/command", json={"side": "right", "command": "open"})
    assert sent()[2]["opening_mm"] == 10.0 and sent()[2]["force_pct"] == 20
    c.post("/api/gripper/right/command", json={"side": "right", "command": "home"})
    assert sent()[1] == "/api/gripper/hw_right/initialize"
    assert c.post("/api/gripper/right/command", json={"side": "right", "command": "stop"}).json()["ok"] is False
    r = c.post("/api/sensors/tare").json()
    assert r["ok"] is False and "右侧离线" in r["message"]


def test_cors_for_page_served_by_native_gateway():
    c = make_client([])
    r = c.options("/api/settings", headers={"Origin": "http://127.0.0.1:8080", "Access-Control-Request-Method": "GET",
                                             "Access-Control-Request-Headers": "x-control-session"})
    assert r.status_code == 200 and r.headers["access-control-allow-origin"] in ("*", "http://127.0.0.1:8080")
