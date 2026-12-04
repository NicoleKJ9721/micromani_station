"""硬件设置（B-31）：白名单校验、overrides 合并与持久化、快照、网关路由、核心对象的在线修改。"""
from __future__ import annotations

import shutil
from pathlib import Path

import pytest
import yaml

from micromani_hw.config import deep_merge, load
from micromani_hw.hkvl.sensor import HkvlSensor
from micromani_hw.runtime.teleop import ControllerInput, TeleopMapper
from micromani_hw.settings import BY_KEY, SCHEMA, SettingsStore, coerce

ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture()
def store(tmp_path, monkeypatch):
    monkeypatch.setenv("MICROMANI_NO_OVERRIDES", "0")
    monkeypatch.delenv("MICROMANI_OVERRIDES", raising=False)
    shutil.copy(ROOT / "config" / "sides.yaml", tmp_path / "sides.yaml")
    return SettingsStore(tmp_path / "sides.yaml")


def test_deep_merge_replaces_lists_and_keeps_siblings():
    base = {"a": {"x": [1, 2], "y": 1}, "b": 2}
    out = deep_merge(base, {"a": {"x": [3]}})
    assert out == {"a": {"x": [3], "y": 1}, "b": 2} and base["a"]["x"] == [1, 2]


def test_schema_keys_exist_or_have_defaults():
    raw = yaml.safe_load((ROOT / "config" / "sides.yaml").read_text(encoding="utf-8"))
    from micromani_hw.settings import get_path
    for s in SCHEMA:
        assert get_path(raw, s.key) is not None or s.default is not None, s.key
        if s.default is not None:
            coerce(s, s.default)                    # 默认值本身合法


def test_coerce_types_and_ranges():
    g = BY_KEY["nodes.teleop_mapper.translation_gain"]
    assert coerce(g, [1, "0.2", 0.03]) == [1.0, 0.2, 0.03]
    with pytest.raises(ValueError):
        coerce(g, [1, 0.2])
    with pytest.raises(ValueError):
        coerce(g, [9, 0.2, 0.03])                   # 超范围
    with pytest.raises(ValueError):
        coerce(g, [True, 0.2, 0.03])
    sign = BY_KEY["arms.hw_left.axis_sign"]
    with pytest.raises(ValueError, match="±1"):
        coerce(sign, [1, 0, 1, 1, 1, 1])
    with pytest.raises(ValueError):
        coerce(BY_KEY["nodes.teleop_mapper.gripper_force_pct"], 2.5)
    with pytest.raises(ValueError):
        coerce(BY_KEY["nodes.recorder.video_codec"], "mpeg2")
    assert coerce(BY_KEY["nodes.safety_supervisor.require_xr"], False) is False
    assert BY_KEY["arms.hw_left.hkvl.axis_sign"].ros_value([1, -1, 1, 1, 1, 1]) == [1.0, -1.0, 1.0, 1.0, 1.0, 1.0]


def test_plan_classifies_and_cross_checks(store):
    r = store.plan({"nodes.teleop_mapper.translation_gain": [1, 0.2, 0.05], "nodes.manual.max_step": [2] * 6,
                    "arms.hw_left.axis_map": [1, 0, 2, 3, 4, 5], "nodes.hkvl_node.lowpass_cutoff_hz": 5})
    assert r.ok
    assert r.live == {"teleop_mapper": ["nodes.teleop_mapper.translation_gain"],
                      "hkvl_hw_left": ["nodes.hkvl_node.lowpass_cutoff_hz"],
                      "hkvl_hw_right": ["nodes.hkvl_node.lowpass_cutoff_hz"]}
    assert r.local == ["nodes.manual.max_step"] and "teleop_mapper" in r.restart
    assert not store.plan({"arms.hw_left.axis_map": [0, 0, 2, 3, 4, 5]}).ok           # 不是排列
    assert not store.plan({"nodes.foo.bar": 1}).ok                                       # 白名单外
    assert not store.plan({}).ok


def test_commit_writes_only_differences_and_load_merges(store, monkeypatch):
    store.commit({"nodes.teleop_mapper.translation_gain": [1.0, 0.2, 0.05], "nodes.teleop_mapper.max_step":
                  [0.2, 0.2, 0.2, 0.5, 0.5, 0.2]})                                        # 后者等于节点默认 → 不记
    data = yaml.safe_load(store.path.read_text(encoding="utf-8"))
    assert data == {"nodes": {"teleop_mapper": {"translation_gain": [1.0, 0.2, 0.05]}}}
    cfg = load(store.cfg_path)
    assert cfg.nodes["teleop_mapper"]["translation_gain"] == [1.0, 0.2, 0.05]
    assert cfg.nodes["teleop_mapper"]["rate_hz"] == 50.0                                  # 兄弟键保留
    assert load(store.cfg_path, overrides=False).nodes["teleop_mapper"]["translation_gain"] == [0.5, 0.15, 0.03]
    store.commit(store.base_values(["nodes.teleop_mapper.translation_gain"]))           # 恢复出厂 → 文件里没了
    assert yaml.safe_load(store.path.read_text(encoding="utf-8")) == {}
    desc = {i["key"]: i for i in store.describe()["items"]}
    assert desc["nodes.teleop_mapper.translation_gain"]["value"] == [0.5, 0.15, 0.03]
    assert not desc["nodes.teleop_mapper.translation_gain"]["overridden"]


def test_snapshots_roundtrip(store):
    store.commit({"nodes.hkvl_node.lowpass_cutoff_hz": 25.0})
    assert "1 项" in store.save_snapshot("标定后_v1")
    store.commit({"nodes.hkvl_node.lowpass_cutoff_hz": 10.0, "nodes.recorder.fps": 15})
    ch = store.snapshot_changes("标定后_v1")
    assert ch == {"nodes.hkvl_node.lowpass_cutoff_hz": 25.0, "nodes.recorder.fps": 30}
    assert [s["name"] for s in store.snapshots()] == ["标定后_v1"]
    with pytest.raises(ValueError):
        store.save_snapshot("../x")
    store.delete_snapshot("标定后_v1")
    assert store.snapshots() == []


def test_disabled_overrides_refuse_commit(tmp_path, monkeypatch):
    monkeypatch.setenv("MICROMANI_NO_OVERRIDES", "1")
    shutil.copy(ROOT / "config" / "sides.yaml", tmp_path / "sides.yaml")
    (tmp_path / "overrides.yaml").write_text("nodes: {recorder: {fps: 10}}\n", encoding="utf-8")
    st = SettingsStore(tmp_path / "sides.yaml")
    assert st.config().nodes["recorder"]["fps"] == 30
    with pytest.raises(RuntimeError):
        st.commit({"nodes.recorder.fps": 15})


# ---------------------------------------------------------------- 核心对象在线修改
def test_teleop_update_releases_clutch_and_reanchors():
    m = TeleopMapper()
    pos = {"hw_right": [0.0] * 6, "hw_left": [0.0] * 6}
    held = [ControllerInput(position=(0.0, 0.0, 0.0), grip=1.0, tracked=True), ControllerInput()]
    m.step(0.0, True, held, 0.0, pos)
    assert m._s[0].clutch
    m.update(translation_gain=[1.0, 0.2, 0.05], one_euro_beta=2.0)
    assert m.cfg.translation_gain == (1.0, 0.2, 0.05) and not m._s[0].clutch
    out = m.step(0.02, True, held, 0.02, pos)                 # 握持键仍按着：重新取参考，不输出跳变
    assert m._s[0].clutch and "hw_right" not in out.arms
    with pytest.raises(KeyError):
        m.update(sides=())


def test_hkvl_live_setters():
    s = HkvlSensor()
    s.set_lowpass(30.0)
    assert s.cutoff == 30.0
    s.filtered = [1.0] * 6
    s.set_axis_sign([1, 1, -1, 1, 1, 1])
    assert s.axis_sign[2] == -1.0 and s.filtered is None
    with pytest.raises(ValueError):
        s.set_lowpass(-1)
    with pytest.raises(ValueError):
        s.set_axis_sign([1, 0, 1, 1, 1, 1])
