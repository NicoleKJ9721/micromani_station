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
    for bad in ("/api/safety/shutdown", "/api/gripper/hw_left/move", "/api/gripper/hw_mid/enable", "/api/arm/hw_left/estop2"):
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


def test_websocket_pushes_snapshots(rig):
    client, _, _ = rig
    with client.websocket_connect("/ws") as ws:
        a, b = json.loads(ws.receive_text()), json.loads(ws.receive_text())
    assert a["safety"]["state"] == 1 and b["arms"]["hw_left"]["enc_pos"][0] is None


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


def test_settings_absent_without_store(rig):
    client, _, _ = rig
    assert client.get("/api/settings").status_code == 404
