"""B-32：质检（三级建议、trainingQuality、旁路健康）与数据集复核存储（episodes.jsonl、软删除、统计、清洗）。"""
from __future__ import annotations

import json
import threading

import pytest

from micromani_hw.recording import episodes as E
from micromani_hw.recording.quality import QualityConfig, TrainingTracker, assess, quality_score, sidecar_health
from micromani_hw.web.datasets import DatasetStore


def vec(lx=0.0, rx=0.0, lg=10.0, rg=10.0):
    return [lx, 0, 0, 0, 0, 0, lg, rx, 0, 0, 0, 0, 0, rg]


def run_tracker(frames, fps=30):
    t = TrainingTracker(fps)
    for s, a in frames:
        t.add(s, a)
    return t


def test_tracker_active_side_origin_and_gripper():
    # 左手（硬件右臂）从原点出发移动 2 mm、夹爪 10 → 3 mm；右手不动
    frames = [(vec(lx=1000.0 + 20 * k, lg=10.0), vec(lx=1000.0 + 20 * k, lg=10.0 - 0.07 * k)) for k in range(100)]
    t = run_tracker(frames)
    tq = t.summary({"left": "hw_right", "right": "hw_left"}, {"left": [1.0, 0, 0, 0, 0, 0], "right": None}, QualityConfig())
    assert tq["activeDatasetSides"] == ["left"]
    left = tq["sides"]["left"]
    assert left["startTranslationNormUm"] == pytest.approx(0.0) and left["originKnown"]
    assert left["maxTranslationRangeUm"] == pytest.approx(1980.0)
    assert left["firstSecondMinActionGripperMm"] == pytest.approx(10.0 - 0.07 * 29)
    assert tq["sides"]["right"]["startTranslationNormUm"] is None             # 没记录原点：不评
    ep = {"frames": 100, "durationS": 3.3, "trainingQuality": tq}
    qa = assess(ep, QualityConfig())
    codes = {r["code"]: r["severity"] for r in qa["reasons"]}
    assert codes == {"end_gripper_action": "review", "early_gripper_change": "review"}   # 前 1 s 就合到 7.97 mm
    assert qa["recommendation"] == "review"


def test_assess_levels():
    cfg = QualityConfig(start_gripper_mm=None)
    base = {"frames": 300, "durationS": 10.0, "trainingQuality": {"activeDatasetSides": ["left"], "sides": {"left": {}}}}
    assert assess(base, cfg)["recommendation"] == "accept"
    qa = assess({**base, "alignmentCounts": {"arm": 6}}, cfg)               # 2 % → 复核
    assert qa["recommendation"] == "review" and qa["alignmentRates"]["arm"] == pytest.approx(0.02)
    assert assess({**base, "alignmentCounts": {"gripper": 40}}, cfg)["recommendation"] == "rerecord"
    qa = assess({**base, "alignmentCounts": {"camera:microscope": 10, "overrun:microscope": 10}}, cfg, ["microscope", "global"])
    assert qa["recommendation"] == "rerecord" and qa["cameraDropRates"] == {"microscope": pytest.approx(20 / 300, abs=1e-5), "global": 0.0}
    assert assess({**base, "maxForceRight": 4.5}, cfg)["reasons"][0]["code"] == "force_peak"
    assert assess({**base, "durationS": 0.4}, cfg)["reasons"][0]["code"] == "short_episode"
    far = {"activeDatasetSides": ["left"], "sides": {"left": {"hardwareSide": "hw_right", "startTranslationNormUm": 1200.0}}}
    assert assess({**base, "trainingQuality": far}, cfg)["recommendation"] == "rerecord"
    rows = {"encoder_raw": [{"hardware_side": "hw_left", "online": False, "following_error": [0.2, 0, 0, 0, 0, 0]}],
            "gripper_raw": [{"hardware_side": "hw_left", "usable": True, "thermal_state": 1, "temperature_c": 75}]}
    h = sidecar_health(rows, (0.1,) * 6)
    assert h["arms"]["hw_left"] == {"samples": 1, "offline": 1, "maxFollowingError": [0.2, 0, 0, 0, 0, 0], "followingErrorOver": 1}
    qa = assess({**base, "health": h}, cfg)
    assert qa["recommendation"] == "rerecord"
    assert {r["code"] for r in qa["reasons"]} == {"arm_offline", "following_error", "gripper_thermal"}
    assert 40 <= quality_score(qa, base) < quality_score(assess(base, cfg), base)


def make_dataset(root, name="ds1", n=3):
    d = root / name
    (d / "meta").mkdir(parents=True)
    feats = {"observation.state": {"dtype": "float32", "shape": [14]},
             "observation.images.global": {"dtype": "video", "shape": [48, 64, 3]}}
    (d / "meta" / "info.json").write_text(json.dumps({"fps": 30, "total_episodes": n, "total_frames": 30 * n,
                                                      "features": feats}), encoding="utf-8")
    (d / "meta" / "appstation_info.json").write_text(json.dumps({"name": name, "updatedAt": 5}), encoding="utf-8")
    for i in range(n):
        rec = "rerecord" if i == 2 else "accept"
        E.append(d, {"id": f"episode_{i:06d}", "name": f"episode_{i:06d}", "task": "插装", "status": "review",
                     "episodeIndex": i, "frames": 30 if i else 5, "fps": 30, "durationS": 1.0, "quality": 90,
                     "alignmentCounts": {"arm": 1}, "warnings": ["arm alignment exceptions: 1"],
                     "qualityAssessment": {"recommendation": rec, "reasons": []}, "maxForceLeft": 0.5 * i})
    return d


def test_dataset_store_review_flow(tmp_path):
    d = make_dataset(tmp_path)
    st = DatasetStore(tmp_path, lambda: "other")
    lst = st.list()
    assert [x["id"] for x in lst] == ["ds1"] and len(lst[0]["episodes"]) == 3
    assert lst[0]["cameraResolutions"] == {"global": {"saved": "64x48", "capture": "64x48"}}
    st.update_episode("ds1", "episode_000001", {"status": "valid", "name": "好的一条"})
    with pytest.raises(ValueError):
        st.update_episode("ds1", "episode_000001", {"status": "bogus"})
    st.delete_episode("ds1", "episode_000000")
    eps = st.list()[0]["episodes"]
    assert [e["id"] for e in eps] == ["episode_000001", "episode_000002"] and eps[0]["name"] == "好的一条"
    raw = {e["id"]: e for e in E.read(d)}
    assert raw["episode_000000"]["deleted"] and raw["episode_000000"]["status"] == "invalid"
    with pytest.raises(FileNotFoundError):
        st.episode_detail("ds1", "episode_000000")                            # 软删除后不可见
    s = st.stats("ds1")
    assert s["episodes"] == 2 and s["statusCounts"] == {"valid": 1, "review": 1}
    assert s["recommendationCounts"] == {"accept": 1, "rerecord": 1} and s["maxForceLeft"] == 1.0
    rep = st.clean("ds1", {"apply": False})
    assert rep["issues"] == [{"episodeId": "episode_000002", "reasons": ["quality_rerecord"]}] and not rep["applied"]
    assert st.clean("ds1", {"apply": True})["applied"]
    assert [e["id"] for e in st.list()[0]["episodes"]] == ["episode_000001"]
    sp = st.split("ds1", {"ratios": {"train": 1, "val": 0, "test": 0}})
    assert sp["splits"]["train"] == ["episode_000001"] and (d / "meta" / "splits.json").exists()
    sp = st.split("ds1", {"ratios": {"train": 0, "val": 0, "test": 1}})          # R-10：比例 0 合法
    assert sp["splits"]["test"] == ["episode_000001"] and sp["splits"]["train"] == []
    st.update_dataset("ds1", {"name": "改名"})
    assert st.list()[0]["name"] == "改名"
    with pytest.raises(FileNotFoundError):
        st.dataset_dir("../etc")
    with pytest.raises(PermissionError):
        DatasetStore(tmp_path, lambda: "ds1").delete_dataset("ds1")
    st.delete_dataset("ds1")
    assert st.list() == []


def test_episodes_append_is_locked_and_unique(tmp_path):
    d = tmp_path / "ds"
    errs = []

    def worker(i):
        try:
            E.append(d, {"id": f"e{i}"})
        except Exception as exc:  # noqa: BLE001
            errs.append(exc)
    ts = [threading.Thread(target=worker, args=(i,)) for i in range(20)]
    [t.start() for t in ts]
    [t.join() for t in ts]
    assert not errs and len(E.read(d)) == 20
    with pytest.raises(ValueError):
        E.append(d, {"id": "e3"})


def test_samples_from_parquet(tmp_path):
    pa = pytest.importorskip("pyarrow")
    pq = pytest.importorskip("pyarrow.parquet")
    d = make_dataset(tmp_path, n=2)
    (d / "data" / "chunk-000").mkdir(parents=True)
    rows = [{"episode_index": e, "frame_index": k, "observation.state": [float(k)] * 3 + [2000.0] * 3 + [9.5] + [0.0] * 7,
             "action": [0.0] * 14, "observation.pulses": [1.0] * 12,
             "observation.force_left": [0.1] * 6, "observation.force_right": [0.0] * 6}
            for e in range(2) for k in range(30)]
    pq.write_table(pa.Table.from_pylist(rows), d / "data" / "chunk-000" / "file-000.parquet")
    ep = DatasetStore(tmp_path).episode_detail("ds1", "episode_000001")["episode"]
    assert len(ep["samples"]) == 30
    s = ep["samples"][5]
    assert s["frame"] == 5 and s["leftJoints"] == [5.0, 5.0, 5.0, 2.0, 2.0, 2.0] and s["leftGripperMm"] == 9.5
    assert s["images"]["global"].endswith("episode_id=episode_000001&camera=global&frame=5")
