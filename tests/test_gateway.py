"""Web 网关（纯 FastAPI 部分，不需要 ROS）：配置、快照严格 JSON、操作白名单、事件记录、WebSocket 推送、静态页面。"""
from __future__ import annotations

import json
import math
from pathlib import Path

import pytest

pytest.importorskip("fastapi")
pytest.importorskip("httpx")
from fastapi.testclient import TestClient  # noqa: E402

from micromani_hw.config import load  # noqa: E402
from micromani_hw.runtime.manual import ManualCore, manual_config  # noqa: E402
from micromani_hw.web.gateway import EventLog, clean, create_app, web_config  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]


class FakeBackend:
    def __init__(self) -> None:
        self.calls: list[tuple[str, float]] = []
        self.reply = (True, "好")

    def snapshot(self):
        return {"t": 1.0, "safety": {"state": 1, "active_faults": [], "age_s": 0.01},
                "arms": {"hw_left": {"enc_pos": [math.nan, 1.0, (2.0, math.inf)], "age_s": 0.02}, "hw_right": None},
                "grippers": {}, "teleop": None, "xr": None, "events": []}

    def call_trigger(self, service, timeout_s):
        self.calls.append((service, timeout_s))
        return self.reply

    def call_set_dataset(self, name, task, timeout_s):
        self.calls.append((f"set_dataset:{name}:{task}", timeout_s))
        return (True, f"数据集 {name} 就绪")

    feedback = ([0.0] * 6, 0.05, 2)                      # 指令位置、年龄、安全状态（2 = ARMED）
    motion = (False, 1)                                  # (滑台在动？, 夹爪 grip_state)

    def motion_status(self, hw):
        return self.motion

    def arm_feedback(self, hw):
        return self.feedback

    def call_move(self, hw, position, axis_mask, velocity, timeout_s):
        self.calls.append((f"move:{hw}:{axis_mask}:{[round(v, 6) for v in position]}", timeout_s))
        return self.reply

    def call_home(self, hw, axis_mask, timeout_s):
        self.calls.append((f"home:{hw}:{axis_mask}", timeout_s))
        return self.reply

    param_reply = (True, "已生效")

    def call_set_params(self, node, params, timeout_s):
        self.calls.append((f"params:{node}:{sorted(params)}", timeout_s))
        return self.param_reply if node != "hkvl_hw_right" else (False, "节点未运行")

    samples: dict = {}
    json_reply = (True, "全部写入并回读一致", {"all_ok": True})

    def call_json(self, service, request, timeout_s):
        self.calls.append((f"json:{service}:{request}", timeout_s))
        return self.json_reply

    def force_samples(self, hw, seconds):
        return [x for x in self.samples.get(hw, []) if x[0] >= 10.0 - seconds]

    def call_gripper_move(self, hw, opening_mm, force_pct, speed_pct, timeout_s):
        self.calls.append((f"gmove:{hw}:{opening_mm}:{force_pct}:{speed_pct}", timeout_s))
        return self.reply

    def call_probe(self, hw, timeout_s):
        self.calls.append((f"probe:{hw}", timeout_s))
        return self.reply


@pytest.fixture
def rig(tmp_path):
    (tmp_path / "index.html").write_text("<html>界面</html>", encoding="utf-8")
    backend, events = FakeBackend(), EventLog(maxlen=5)
    station = web_config(load(ROOT / "config" / "sides.yaml"))
    return TestClient(create_app(backend, station, events, tmp_path)), backend, events


def test_web_config_from_sides_yaml():
    w = web_config(load(ROOT / "config" / "sides.yaml"))
    assert w["operator_to_hw"] == {"left": "hw_right", "right": "hw_left"}
    assert w["axis_names"] == ["X", "Y", "Z", "Roll", "Pitch", "Yaw"] and len(w["axis_units"]) == 6
    assert w["arms"]["hw_left"]["soft_max"][5] == 7.5 and w["arms"]["hw_left"]["has_gripper"]
    assert w["following_error_limit"] == [0.1, 0.1, 0.1, 1.0, 1.0, 1.0]
    assert w["recording_available"] is False
    assert w["force_warn"] == pytest.approx([2000, 2000, 3000, 20, 20, 20])         # 旧平台 fxyWarnN / fzWarnN / momentWarnNm
    assert w["cameras"][0] == "microscope"
    arm = w["arms"]["hw_left"]
    assert arm["mc600_port"] and arm["pgea_port"] and arm["hkvl_port"] and arm["pgea_slave"] >= 1   # 总览页显示端口


def test_clean_makes_strict_json():
    np = pytest.importorskip("numpy")
    out = clean({"a": [math.nan, (1.0, math.inf)], "b": np.array([1.5, np.nan]), "c": np.bool_(True)})
    assert out == {"a": [None, [1.0, None]], "b": [1.5, None], "c": True}
    json.dumps(out, allow_nan=False)


def test_config_snapshot_and_static(rig):
    client, _, _ = rig
    assert client.get("/api/config").json()["operator_to_hw"]["left"] == "hw_right"
    snap = client.get("/api/snapshot").json()
    assert snap["arms"]["hw_left"]["enc_pos"] == [None, 1.0, [2.0, None]] and snap["arms"]["hw_right"] is None
    r = client.get("/")
    assert r.status_code == 200 and "界面" in r.text


def test_actions_are_whitelisted_and_logged(rig):
    client, backend, events = rig
    assert client.post("/api/safety/arm").json() == {"success": True, "message": "好"}
    assert client.post("/api/gripper/hw_left/initialize").json()["success"]
    assert client.post("/api/arm/hw_right/stop").json()["success"]
    assert backend.calls == [("/safety/arm", 3.0), ("/hw_left/gripper/initialize", 12.0), ("/hw_right/arm/stop", 3.0)]
    for bad in ("/api/safety/shutdown", "/api/gripper/hw_left/reboot", "/api/gripper/hw_mid/enable", "/api/arm/hw_left/estop2"):
        assert client.post(bad).status_code == 404
    assert len(backend.calls) == 3                                    # 白名单外的请求根本不调服务
    texts = [e["text"] for e in events.items()]
    assert texts[0] == "使能：好" and texts[1].startswith("硬件左臂 夹爪初始化")
    backend.reply = (False, "不在 READY")
    r = client.post("/api/safety/start_teleop").json()
    assert r == {"success": False, "message": "不在 READY"} and events.items()[-1]["level"] == "warn"


def test_estop_has_short_timeout_and_error_level_on_failure(rig):
    client, backend, events = rig
    backend.reply = (False, "服务不可用")
    client.post("/api/safety/estop")
    assert backend.calls[-1] == ("/safety/estop", 1.0) and events.items()[-1]["level"] == "error"


def test_event_log_ring_buffer():
    ev = EventLog(maxlen=3)
    for i in range(5):
        ev.add("info", str(i), t=float(i))
    assert [e["text"] for e in ev.items()] == ["2", "3", "4"]
    assert [e["seq"] for e in ev.items()] == [3, 4, 5]               # R-08：自增序号，前端按它去重


def test_websocket_pushes_snapshots(rig):
    client, _, _ = rig
    with client.websocket_connect("/ws") as ws:
        a, b = json.loads(ws.receive_text()), json.loads(ws.receive_text())
    assert a["safety"]["state"] == 1 and b["arms"]["hw_left"]["enc_pos"][0] is None


def test_websocket_clients_share_one_serialization(tmp_path):
    """T-03：多个页面同时连 /ws 时，同一推送周期内快照只取一次、只序列化一次。"""
    backend = FakeBackend()
    n = {"snap": 0}
    real = backend.snapshot

    def counting():
        n["snap"] += 1
        return real()
    backend.snapshot = counting
    client = TestClient(create_app(backend, web_config(load(ROOT / "config" / "sides.yaml")), EventLog(), None, push_hz=2.0))
    with client.websocket_connect("/ws") as a, client.websocket_connect("/ws") as b:
        ta, tb = a.receive_text(), b.receive_text()
    assert ta == tb and n["snap"] == 1


def test_mjpeg_route_is_async_and_streams(tmp_path):
    """T-01：MJPEG 路由是协程（等帧不占线程池线程），流里能取到 JPEG 帧。"""
    import asyncio as aio
    np = pytest.importorskip("numpy")
    pytest.importorskip("cv2")
    from micromani_hw.camera.ring import RingWriter
    from micromani_hw.web.gateway import Previewer
    station = web_config(load(ROOT / "config" / "sides.yaml"))
    app = create_app(FakeBackend(), station, EventLog(), None, previewer=Previewer(lambda k: tmp_path / k))
    route = next(r for r in app.routes if getattr(r, "path", "") == "/api/camera/{key}/mjpeg")
    assert aio.iscoroutinefunction(route.endpoint)
    w = RingWriter("microscope", 64, 48, 3, slots=4, path=tmp_path / "microscope")
    w.write(np.zeros((48, 64, 3), np.uint8), 1.0, 1.0)

    async def first_chunk():
        req_disc = {"n": 0}

        class Req:
            async def is_disconnected(self):
                req_disc["n"] += 1
                return req_disc["n"] > 3                 # 第 4 拍判为断开：生成器必须自己结束
        resp = await route.endpoint(Req(), "microscope", 32)
        chunks = [c async for c in resp.body_iterator]
        return chunks
    chunks = aio.run(first_chunk())
    assert len(chunks) == 1 and b"Content-Type: image/jpeg" in chunks[0] and b"\xff\xd8" in chunks[0]
    w.unlink()


def test_recorder_routes(rig):
    client, backend, events = rig
    r = client.post("/api/recorder/dataset", json={"name": " peg_1204 ", "task": "插装 "}).json()
    assert r == {"success": True, "message": "数据集 peg_1204 就绪"}
    assert client.post("/api/recorder/save").json()["success"]
    assert client.post("/api/recorder/discard").json()["success"]
    assert backend.calls == [("set_dataset:peg_1204:插装", 180.0), ("/recorder/save_episode", 300.0),
                             ("/recorder/discard_episode", 30.0)]
    assert client.post("/api/recorder/delete_all").status_code == 404
    assert client.post("/api/recorder/dataset", json={"name": ""}).status_code == 422
    assert [e["text"] for e in events.items()][-2:] == ["保存片段：好", "丢弃片段：好"]


def test_camera_routes(tmp_path):
    np = pytest.importorskip("numpy")
    pytest.importorskip("cv2")
    from micromani_hw.camera.ring import RingWriter
    from micromani_hw.web.gateway import Previewer
    station = web_config(load(ROOT / "config" / "sides.yaml"))
    assert station["camera_info"]["microscope"]["width"] == 3840 and not station["camera_info"]["global"]["connected"]
    client = TestClient(create_app(FakeBackend(), station, EventLog(), None, previewer=Previewer(lambda k: tmp_path / k)))
    assert client.get("/api/camera/global/snapshot.jpg").status_code == 503
    assert client.get("/api/camera/side/snapshot.jpg").status_code == 404
    w = RingWriter("global", 64, 48, 3, slots=4, path=tmp_path / "global")
    w.write(np.zeros((48, 64, 3), np.uint8), 1.0, 1.0)
    r = client.get("/api/camera/global/snapshot.jpg?w=32")
    assert r.status_code == 200 and r.headers["content-type"] == "image/jpeg" and r.content[:2] == b"\xff\xd8"
    w.unlink()


def test_force_tare_route(rig):
    client, backend, _ = rig
    assert client.post("/api/force/hw_left/tare").json()["success"]
    assert backend.calls[-1] == ("/hw_left/force/tare", 8.0)
    assert client.post("/api/force/hw_left/zero_all").status_code == 404
    assert client.post("/api/force/hw_x/tare").status_code == 404


def test_manual_routes():
    cfg = load(ROOT / "config" / "sides.yaml")
    manual = ManualCore(cfg.arms, manual_config(cfg))
    backend, events = FakeBackend(), EventLog()
    station = web_config(cfg, False, manual)
    assert station["manual"]["max_step"][0] == 1.0
    client = TestClient(create_app(backend, station, events, None, manual=manual))
    r = client.post("/api/manual/hw_left/jog", json={"axis": 2, "delta": 0.01}).json()
    assert r["success"] and r["target"] == 0.01
    assert backend.calls[-1][0] == "move:hw_left:4:[0.0, 0.0, 0.01, 0.0, 0.0, 0.0]"
    r = client.post("/api/manual/hw_left/jog", json={"axis": 2, "delta": 0.1}).json()   # 基准 = 上一目标
    assert r["target"] == pytest.approx(0.11)
    n = len(backend.calls)
    r = client.post("/api/manual/hw_left/jog", json={"axis": 0, "delta": -1.0, "speed": 0}).json()
    assert r["success"]
    backend.feedback = ([-24.5, 0, 0, 0, 0, 0], 0.05, 2)
    manual.forget()
    r = client.post("/api/manual/hw_left/jog", json={"axis": 0, "delta": -1.0}).json()
    assert not r["success"] and "软限位" in r["message"] and len(backend.calls) == n + 1     # 被拒：没调驱动
    backend.feedback = ([0.0] * 6, 0.05, 3)
    assert not client.post("/api/manual/hw_left/jog", json={"axis": 0, "delta": 0.01}).json()["success"]
    assert client.post("/api/manual/hw_left/jog", json={"axis": 7, "delta": 0.01}).status_code == 422
    assert client.post("/api/manual/hw_x/jog", json={"axis": 0, "delta": 0.01}).status_code == 404
    backend.feedback = ([0.0] * 6, 0.05, 2)
    backend.reply = (False, "控制器拒收")
    manual.forget()
    r = client.post("/api/manual/hw_left/jog", json={"axis": 1, "delta": 0.01}).json()
    assert not r["success"] and r["message"] == "控制器拒收"
    backend.reply = (True, "好")
    r = client.post("/api/manual/hw_left/goto", json={"axis": 1, "target": 12.5, "speed": 2.0}).json()
    assert r["success"] and backend.calls[-1][0] == "move:hw_left:2:[0.0, 12.5, 0.0, 0.0, 0.0, 0.0]"
    r = client.post("/api/manual/hw_left/goto", json={"axis": 5, "target": 8.0}).json()
    assert not r["success"] and "软限位" in r["message"]
    backend.reply = (True, "回零已下发")
    assert client.post("/api/manual/hw_right/home", json={"axes": 0b111}).json()["success"]
    assert backend.calls[-1] == ("home:hw_right:7", 4.0)
    assert any("回零" in e["text"] for e in events.items())
    backend.reply = (True, '{"axes": {"X": {"HOME_SPD": 1.0}}, "inputs_raw": 0}')
    r = client.post("/api/arm/hw_left/probe").json()
    assert r["success"] and r["data"]["axes"]["X"]["HOME_SPD"] == 1.0


def test_manual_routes_absent_without_core(rig):
    client, _, _ = rig
    assert client.post("/api/manual/hw_left/jog", json={"axis": 0, "delta": 0.01}).status_code == 404


def test_settings_routes(tmp_path, monkeypatch):
    import shutil
    from micromani_hw.settings import SettingsStore
    monkeypatch.setenv("MICROMANI_NO_OVERRIDES", "0")
    monkeypatch.delenv("MICROMANI_OVERRIDES", raising=False)
    shutil.copy(ROOT / "config" / "sides.yaml", tmp_path / "sides.yaml")
    st = SettingsStore(tmp_path / "sides.yaml")
    cfg = st.config()
    manual = ManualCore(cfg.arms, manual_config(cfg))
    backend, events = FakeBackend(), EventLog()
    client = TestClient(create_app(backend, web_config(cfg, False, manual), events, None, manual=manual, settings=st))
    d = client.get("/api/settings").json()
    assert {g["key"] for g in d["groups"]} >= {"teleop", "safety", "motion"} and d["snapshots"] == []
    r = client.post("/api/settings", json={"changes": {
        "nodes.teleop_mapper.translation_gain": [1, 0.2, 0.05],
        "nodes.hkvl_node.lowpass_cutoff_hz": 30,
        "nodes.manual.max_step": [3, 3, 3, 10, 10, 1],
        "nodes.safety_supervisor.force_warn_n": [1.0, 1.0, 1.5],
        "nodes.recorder.fps": 20}}).json()
    assert r["success"], r
    res = r["results"]
    assert res["nodes.teleop_mapper.translation_gain"]["applied"] == "live"
    assert res["nodes.hkvl_node.lowpass_cutoff_hz"]["applied"] == "failed"         # 右侧节点没跑：已保存，提示
    assert res["nodes.manual.max_step"]["applied"] == "live" and manual.cfg.max_step[0] == 3.0
    assert res["nodes.recorder.fps"]["applied"] == "restart" and "recorder" in r["restart"]
    assert ("params:teleop_mapper:['translation_gain']", 2.0) in backend.calls
    conf = client.get("/api/config").json()
    assert conf["manual"]["max_step"][0] == 3.0 and conf["force_warn"][:3] == [1000.0, 1000.0, 1500.0]
    assert (tmp_path / "overrides.yaml").exists()
    r = client.post("/api/settings", json={"changes": {"arms.hw_left.soft_max": [25, 37.5, 37.5, 180, 70, -8]}}).json()
    assert not r["success"] and "min 必须小于 max" in r["message"]
    assert client.post("/api/settings/snapshots", json={"name": "a"}).json()["success"]
    r = client.post("/api/settings/reset", json={"keys": ["nodes.manual.max_step"]}).json()
    assert r["success"] and manual.cfg.max_step[0] == 1.0
    assert client.post("/api/settings/reset", json={"keys": ["nope"]}).status_code == 400
    r = client.post("/api/settings/snapshots/a/load").json()
    assert r["success"] and manual.cfg.max_step[0] == 3.0
    assert client.post("/api/settings/snapshots/zz/load").json()["success"] is False
    assert client.delete("/api/settings/snapshots/a").json()["success"]
    assert client.get("/api/settings").json()["snapshots"] == []
    # U-02：在线参数（跟随误差上限，ROS 热更新）改完后 /api/config 也要跟着变，前端重新拉取即生效
    r = client.post("/api/settings", json={"changes": {
        "nodes.safety_supervisor.following_error_limit": [0.2, 0.2, 0.2, 2.0, 2.0, 2.0]}}).json()
    assert r["success"], r
    assert client.get("/api/config").json()["following_error_limit"] == [0.2, 0.2, 0.2, 2.0, 2.0, 2.0]


def test_settings_absent_without_store(rig):
    client, _, _ = rig
    assert client.get("/api/settings").status_code == 404


def test_origin_and_gripper_routes(tmp_path):
    from micromani_hw.runtime.origin import OriginStore
    cfg = load(ROOT / "config" / "sides.yaml")
    manual = ManualCore(cfg.arms, manual_config(cfg))
    backend, events = FakeBackend(), EventLog()
    origins = OriginStore(tmp_path / "work_origin.json")
    client = TestClient(create_app(backend, web_config(cfg, False, manual), events, None, manual=manual, origins=origins))
    backend.reply = (True, "好")
    assert client.post("/api/origin/hw_left/goto", json={}).json()["success"] is False     # 还没记录
    backend.feedback = ([1.0, 2.0, 3.0, 0.0, 0.0, 0.5], 0.05, 2)
    r = client.post("/api/origin/hw_left/record").json()
    assert r["success"] and r["origin"]["current"] == [1.0, 2.0, 3.0, 0.0, 0.0, 0.5]
    backend.feedback = ([0.0] * 6, 0.05, 2)
    r = client.post("/api/origin/hw_left/goto", json={"speed_scale": 0.5}).json()
    assert r["success"], r
    assert backend.calls[-1][0] == "move:hw_left:63:[1.0, 2.0, 3.0, 0.0, 0.0, 0.5]"
    backend.feedback = ([0.0] * 6, 0.05, 3)                                               # 遥操作中
    assert not client.post("/api/origin/hw_left/goto", json={}).json()["success"]
    assert not client.post("/api/origin/hw_left/restore").json()["success"]              # 没有上一个
    assert client.post("/api/origin/hw_left/clear").json()["success"]
    assert client.post("/api/origin/hw_left/restore").json()["success"]
    assert client.get("/api/origin").json()["hw_left"]["current"][0] == 1.0
    assert client.post("/api/origin/hw_left/bogus").status_code == 404
    r = client.post("/api/gripper/hw_right/move", json={"opening_mm": 4.5, "force_pct": 30, "speed_pct": 40}).json()
    assert r["success"] and backend.calls[-1][0] == "gmove:hw_right:4.5:30:40"
    assert client.post("/api/gripper/hw_right/move", json={"opening_mm": 12}).status_code == 422


def test_force_stats_and_export(rig):
    client, backend, _ = rig
    backend.samples = {"hw_left": [(10.0 - 0.01 * i, [1.0 + (i % 2), 0.0, -2.0, 0.001, 0.0, 0.0]) for i in range(400)][::-1]}
    d = client.get("/api/force/hw_left/stats", params={"seconds": 2}).json()
    assert d["n"] == 201 and abs(d["rate_hz"] - 100.0) < 1.0
    fx = d["channels"]["Fx"]
    assert abs(fx["mean"] - 1.5) < 0.01 and fx["p2p"] == 1.0 and abs(fx["std"] - 0.5) < 0.01
    assert d["channels"]["Fz"]["mean"] == -2.0
    assert client.get("/api/force/hw_right/stats").json()["n"] == 0
    assert client.get("/api/force/hw_left/stats", params={"seconds": 500}).status_code == 400
    r = client.get("/api/force/hw_left/export.csv", params={"seconds": 1})
    lines = r.text.strip().splitlines()
    assert r.headers["content-type"].startswith("text/csv") and lines[0].startswith("t_s,Fx_N")
    assert len(lines) == 102 and lines[1].startswith("0.0000,")


def test_camera_control_routes(tmp_path):
    from micromani_hw.camera.v4l2ctl import CameraControls, CameraControlStore
    from test_v4l2ctl import FakeV4L2
    cfg = load(ROOT / "config" / "sides.yaml")
    run = FakeV4L2()
    ctl = CameraControls(CameraControlStore(tmp_path / "c.json"), {"global": "/dev/video0", "wrist_left": "sim"}, run)
    backend, events = FakeBackend(), EventLog()
    client = TestClient(create_app(backend, web_config(cfg), events, None, camera_ctl=ctl))
    d = client.get("/api/camera/global/controls").json()
    assert d["success"] and any(c["name"] == "gain" for c in d["controls"])
    r = client.post("/api/camera/global/controls", json={"values": {"gain": 20}}).json()
    assert r["success"] and r["saved"] == {"gain": 20}
    assert not client.post("/api/camera/global/controls", json={"values": {"gain": 999}}).json()["success"]
    assert client.post("/api/camera/global/controls/reset").json()["saved"] == {}
    assert client.get("/api/camera/wrist_left/controls").status_code == 409
    assert client.get("/api/camera/nope/controls").status_code == 404


def test_arm_params_route(rig):
    client, backend, events = rig
    r = client.post("/api/arm/hw_left/params", json={"writes": [{"axis": 0, "param": "HIGH_SPD", "value": 7.5}],
                                                     "save_rom": True}).json()
    assert r["success"] and r["data"] == {"all_ok": True}
    assert backend.calls[-1] == ("json:/hw_left/arm/write_params:{'writes': [[0, 'HIGH_SPD', 7.5]], "
                                 "'save_rom': True, 'expert': False}", 7.0)
    assert any("写控制器参数" in e["text"] for e in events.items())
    assert client.post("/api/arm/hw_left/params", json={"writes": []}).status_code == 422
    assert client.post("/api/arm/hw_left/params", json={"writes": [{"axis": 6, "param": "ACC", "value": 1}]}).status_code == 422


def _wait(pred, timeout=5.0):
    import time as _t
    t0 = _t.monotonic()
    while _t.monotonic() - t0 < timeout:
        if pred():
            return True
        _t.sleep(0.02)
    return False


def test_memory_record_and_replay(tmp_path, monkeypatch):
    from micromani_hw.runtime.memory import MemoryStore
    from micromani_hw.web import gateway as gw
    monkeypatch.setattr(gw, "REPLAY_SETTLE_S", 0.01)
    monkeypatch.setattr(gw, "REPLAY_POLL_S", 0.005)
    cfg = load(ROOT / "config" / "sides.yaml")
    manual = ManualCore(cfg.arms, manual_config(cfg))
    backend, events = FakeBackend(), EventLog()
    mem = MemoryStore(tmp_path / "action_memory.json")
    client = TestClient(create_app(backend, web_config(cfg, False, manual), events, None, manual=manual, memory=mem))
    assert client.post("/api/memory/record/stop", json={}).json()["success"] is False
    assert client.post("/api/memory/record/start", json={"name": " 取件 "}).json()["success"]
    assert client.post("/api/memory/record/start", json={"name": "二"}).json()["success"] is False
    assert client.post("/api/manual/hw_left/jog", json={"axis": 2, "delta": 0.02}).json()["success"]
    assert client.post("/api/manual/hw_left/goto", json={"axis": 0, "target": 0.5}).json()["success"]
    assert client.post("/api/gripper/hw_left/move", json={"opening_mm": 3, "force_pct": 30, "speed_pct": 50}).json()["success"]
    backend.reply = (False, "被拒")
    assert client.post("/api/manual/hw_left/goto", json={"axis": 1, "target": 0.5}).json()["success"] is False
    backend.reply = (True, "好")
    assert client.get("/api/memory").json()["recording"] == {"name": "取件", "steps": 3}
    r = client.post("/api/memory/record/stop", json={"save": True}).json()
    assert r["success"] and "3 步" in r["message"]
    m = client.get("/api/memory").json()["memories"]
    assert m[0]["name"] == "取件" and m[0]["steps"] == 3 and m[0]["arms"] == ["hw_left"]
    assert MemoryStore(tmp_path / "action_memory.json").get(1)["steps"][0] == \
        {"op": "goto", "hw": "hw_left", "axis": 2, "target": 0.02, "speed": 0.0}      # 点动存成绝对目标

    backend.feedback = ([0.0] * 6, 0.05, 1)                                        # 未上电：拒绝回放
    assert client.post("/api/memory/1/replay").json()["success"] is False
    backend.feedback = ([0.0] * 6, 0.05, 2)
    manual.forget("hw_left")
    n0 = len(backend.calls)
    assert client.post("/api/memory/1/replay").json()["success"]
    assert _wait(lambda: client.get("/api/memory").json()["replay"]["state"] == "done")
    done = [c[0] for c in backend.calls[n0:]]
    assert done[0].startswith("move:hw_left:4:") and done[1].startswith("move:hw_left:1:") and len(done) == 3
    assert client.get("/api/memory").json()["memories"][0]["steps"] == 3                # 回放不追加记录

    backend.motion = (True, 1)                                                     # 一直在动 → 停止
    assert client.post("/api/memory/1/replay").json()["success"]
    assert client.post("/api/memory/1/replay").json()["success"] is False           # 已在回放
    assert client.delete("/api/memory/1").json()["success"] is False
    assert client.post("/api/memory/1/stop").json()["success"]
    assert _wait(lambda: client.get("/api/memory").json()["replay"]["state"] == "stopped")
    backend.motion = (None, None)                                                  # 状态不新鲜 → 中止
    assert client.post("/api/memory/1/replay").json()["success"]
    assert _wait(lambda: client.get("/api/memory").json()["replay"]["state"] == "aborted")
    assert "不新鲜" in client.get("/api/memory").json()["replay"]["message"]
    assert client.delete("/api/memory/1").json()["success"]
    assert client.post("/api/memory/1/replay").status_code == 404


def test_dataset_routes(tmp_path):
    from micromani_hw.web.datasets import DatasetStore
    from test_quality import make_dataset
    make_dataset(tmp_path)
    cfg = load(ROOT / "config" / "sides.yaml")
    client = TestClient(create_app(FakeBackend(), web_config(cfg), EventLog(), None,
                                   datasets=DatasetStore(tmp_path, lambda: "")))
    r = client.get("/api/datasets").json()
    assert r["ok"] and r["data"]["datasets"][0]["id"] == "ds1" and len(r["data"]["datasets"][0]["episodes"]) == 3
    assert client.get("/api/datasets/ds1/episodes/episode_000001").json()["data"]["episode"]["samples"] == []   # 无 parquet
    assert client.patch("/api/datasets/ds1/episodes/episode_000001", json={"status": "valid"}).json()["ok"]
    assert client.patch("/api/datasets/ds1/episodes/episode_000001", json={"status": "x"}).status_code == 400
    assert client.delete("/api/datasets/ds1/episodes/episode_000000").json()["data"] == {"deleted": "episode_000000"}
    assert client.get("/api/datasets/ds1/episodes/episode_000000").status_code == 404
    assert client.get("/api/datasets/ds1/stats").json()["data"]["episodes"] == 2
    assert client.post("/api/datasets/ds1/clean", json={"apply": True}).json()["data"]["applied"]
    assert client.get("/api/datasets/nope/stats").status_code == 404
    assert client.get("/api/datasets/ds1/frame_image", params={"episode_id": "episode_000001", "camera": "global"}).status_code == 404
    assert client.delete("/api/datasets/ds1").json()["ok"]
    assert client.get("/api/datasets").json()["data"]["datasets"] == []


def test_spa_deep_links_fall_back_to_index(rig):
    client, _, _ = rig
    for path in ("/", "/settings", "/record", "/dataset/abc"):            # 前端路由：直接打开 / 刷新
        r = client.get(path)
        assert r.status_code == 200 and "界面" in r.text, path
        assert r.headers["cache-control"] == "no-cache", path                # 入口页不缓存，更新前端后立即生效
    assert client.get("/assets/missing.js").status_code == 404           # 缺失资源不冒充 HTML
    assert client.get("/api/does-not-exist").status_code == 404


def test_r02_r04_stop_estop_disarm_forget_jog_ref_and_halt_replay(tmp_path, monkeypatch):
    """R-02：停止滑台 / 急停 / 退出使能后点动以实际位置为基准；R-04：回放中退出使能立即中止，后续夹爪步骤不再执行；
    空记忆不回放；并发两次回放请求只起一个线程。"""
    import threading
    from micromani_hw.runtime.memory import MemoryStore
    from micromani_hw.web import gateway as gw
    monkeypatch.setattr(gw, "REPLAY_SETTLE_S", 0.01)
    monkeypatch.setattr(gw, "REPLAY_POLL_S", 0.005)
    cfg = load(ROOT / "config" / "sides.yaml")
    manual = ManualCore(cfg.arms, manual_config(cfg))
    backend, events = FakeBackend(), EventLog()
    mem = MemoryStore(tmp_path / "action_memory.json")
    client = TestClient(create_app(backend, web_config(cfg, False, manual), events, None, manual=manual, memory=mem))

    for route in ("/api/arm/hw_left/stop", "/api/safety/estop", "/api/safety/disarm"):
        assert client.post("/api/manual/hw_left/jog", json={"axis": 0, "delta": 0.5}).json()["success"]
        client.post(route)
        backend.calls.clear()
        assert client.post("/api/manual/hw_left/jog", json={"axis": 0, "delta": 0.1}).json()["success"]
        assert backend.calls[-1][0].startswith("move:hw_left:1:[0.1,"), route      # 基准是实际位置 0，而不是 0.5

    assert client.post("/api/memory/record/start", json={"name": "夹取"}).json()["success"]
    assert client.post("/api/manual/hw_left/goto", json={"axis": 0, "target": 0.5}).json()["success"]
    assert client.post("/api/gripper/hw_left/move", json={"opening_mm": 2, "force_pct": 30, "speed_pct": 50}).json()["success"]
    assert client.post("/api/memory/record/stop", json={"save": True}).json()["success"]

    backend.motion = (True, 1)                                     # 滑台一直在动：卡在第 1 步等到位
    backend.calls.clear()
    assert client.post("/api/memory/1/replay").json()["success"]
    assert _wait(lambda: any(c[0].startswith("move:") for c in backend.calls))
    backend.feedback = ([0.0] * 6, 0.05, 1)                        # 退出使能（READY），滑台 arm_run 归零
    backend.motion = (False, 1)
    assert _wait(lambda: client.get("/api/memory").json()["replay"]["state"] in ("aborted", "stopped"))
    assert "ARMED" in client.get("/api/memory").json()["replay"]["message"]
    assert not any(c[0].startswith("gmove:") for c in backend.calls)   # 夹爪步骤没有在 READY 下执行

    backend.feedback = ([0.0] * 6, 0.05, 2)
    backend.motion = (True, 1)
    assert client.post("/api/memory/1/replay").json()["success"]
    assert _wait(lambda: client.get("/api/memory").json()["replay"]["state"] == "running")
    assert client.post("/api/safety/estop").json()["success"]     # 急停叫停回放
    assert _wait(lambda: client.get("/api/memory").json()["replay"]["state"] == "stopped")

    # 并发两次回放：只成功一次
    backend.motion = (True, 1)
    results: list[bool] = []
    barrier = threading.Barrier(2)

    def go():
        barrier.wait()
        results.append(client.post("/api/memory/1/replay").json()["success"])
    ts = [threading.Thread(target=go) for _ in range(2)]
    [t.start() for t in ts]
    [t.join() for t in ts]
    assert sorted(results) == [False, True]
    client.post("/api/memory/1/stop")
    assert _wait(lambda: client.get("/api/memory").json()["replay"]["state"] == "stopped")

    mem.items.append({"id": 99, "name": "空", "created": 0, "steps": []})   # 手改文件留下的空记忆
    assert "没有步骤" in client.post("/api/memory/99/replay").json()["message"]
