"""数据集浏览与复核（B-32，网关侧，只读 LeRobot 数据；改动只落在 meta/episodes.jsonl、meta/splits.json 等旁路文件）。

接口形状照搬旧平台 dataset_recorder（list_datasets / episode_detail / update_episode / delete_episode / dataset_stats /
split_dataset / clean_dataset / resolve_frame_image），以便沿用旧平台前端的数据集页。
- episode 清单：meta/episodes.jsonl（写入进程保存时追加）；清单缺失时（外来数据集）从 LeRobot meta/episodes/*.parquet 补出。
- 删除 episode = 软删除（同旧平台：deleted=true、status=invalid，原始数据不动）；列表不显示 invalid / 已删除的条目。
- 曲线：直接读 data/*.parquet（pyarrow）；图像：按 meta/episodes 里的视频偏移用 OpenCV 解码 mp4 取帧。
"""
from __future__ import annotations

import json
import math
import os
import shutil
import tempfile
import time
from pathlib import Path
from typing import Any

from micromani_hw.recording import episodes as E

CAMERA_FEATURE = {"global": "observation.images.global", "wrist_left": "observation.images.wrist_left",
                  "wrist_right": "observation.images.wrist_right", "microscope": "observation.images.microscope"}
STATUSES = ("valid", "review", "invalid")
LIST_WARNINGS_LIMIT = 20
MAX_SAMPLES = 300


def now_ms() -> int:
    return int(time.time() * 1000)


def _read_json(p: Path) -> dict[str, Any]:
    try:
        d = json.loads(p.read_text(encoding="utf-8"))
        return d if isinstance(d, dict) else {}
    except (OSError, ValueError):
        return {}


def _write_json(p: Path, data: dict[str, Any]) -> None:
    fd, tmp = tempfile.mkstemp(dir=p.parent, prefix=f".{p.name}.", suffix=".tmp")
    with os.fdopen(fd, "w", encoding="utf-8") as f:
        json.dump(data, f, ensure_ascii=False, indent=2)
    os.replace(tmp, p)


def _floats(v: Any, n: int) -> list[float]:
    out = []
    for x in (list(v) if v is not None else [])[:n]:
        try:
            x = float(x)
        except (TypeError, ValueError):
            x = 0.0
        out.append(x if math.isfinite(x) else 0.0)
    return out + [0.0] * (n - len(out))


class DatasetStore:
    def __init__(self, root: str | Path, active_dataset: Any = None) -> None:
        """active_dataset：返回录制节点当前打开的数据集名（不能删）；None = 不检查。"""
        self.root = Path(root).expanduser()
        self._active = active_dataset

    # ------------------------------------------------------------ 定位
    def dataset_dir(self, dataset_id: str) -> Path:
        if not dataset_id or "/" in dataset_id or "\\" in dataset_id or dataset_id.startswith("."):
            raise FileNotFoundError(dataset_id)
        d = self.root / dataset_id
        if not (d / "meta" / "info.json").is_file():
            raise FileNotFoundError(dataset_id)
        return d

    @staticmethod
    def info(d: Path) -> dict[str, Any]:
        return _read_json(d / "meta" / "info.json")

    @staticmethod
    def app_info(d: Path) -> dict[str, Any]:
        return _read_json(d / "meta" / "appstation_info.json")

    # ------------------------------------------------------------ episode 清单
    def all_episodes(self, d: Path) -> list[dict[str, Any]]:
        eps = E.read(d)
        if eps:
            return eps
        return [{"id": f"episode_{int(m['episode_index']):06d}", "name": f"episode_{int(m['episode_index']):06d}",
                 "status": "review", "episodeIndex": int(m["episode_index"]), "frames": int(m.get("length", 0)),
                 "fps": int(self.info(d).get("fps", 30)), "durationS": round(int(m.get("length", 0)) / max(1, int(self.info(d).get("fps", 30))), 3),
                 "datasetFromIndex": m.get("dataset_from_index"), "datasetToIndex": m.get("dataset_to_index"),
                 "task": ", ".join(m.get("tasks") or []), "native": True, "createdAt": 0}
                for m in self.native_episode_meta(d)]

    @staticmethod
    def visible(eps: list[dict[str, Any]]) -> list[dict[str, Any]]:
        return [e for e in eps if not e.get("deleted") and str(e.get("status", "review")) != "invalid"]

    @staticmethod
    def native_episode_meta(d: Path) -> list[dict[str, Any]]:
        try:
            import pyarrow.parquet as pq  # noqa: PLC0415
        except ImportError:
            return []
        rows: list[dict[str, Any]] = []
        for f in sorted((d / "meta" / "episodes").glob("chunk-*/file-*.parquet")):
            try:
                rows += pq.read_table(f).to_pylist()
            except Exception:  # noqa: BLE001
                continue
        return sorted(rows, key=lambda r: int(r.get("episode_index", 0)))

    # ------------------------------------------------------------ 摘要
    def feature_summary(self, d: Path) -> dict[str, Any]:
        feats = self.info(d).get("features", {})
        return {k: {kk: v.get(kk) for kk in ("dtype", "shape", "names") if kk in v}
                for k, v in feats.items() if isinstance(v, dict)}

    def camera_resolutions(self, d: Path) -> dict[str, Any]:
        feats = self.info(d).get("features", {})
        out = {}
        for cam, key in CAMERA_FEATURE.items():
            f = feats.get(key)
            if isinstance(f, dict) and f.get("shape"):
                h, w = f["shape"][0], f["shape"][1]
                out[cam] = {"saved": f"{w}x{h}", "capture": f"{w}x{h}"}
        return out

    def episode_for_api(self, d: Path, dataset_id: str, ep: dict[str, Any], samples: bool = False,
                        warnings_limit: int | None = None) -> dict[str, Any]:
        warnings = [str(w) for w in ep.get("warnings", [])] if isinstance(ep.get("warnings"), list) else []
        out = {
            "id": str(ep.get("id", "")), "name": str(ep.get("name") or ep.get("id") or "episode"),
            "task": str(ep.get("task") or ""), "status": str(ep.get("status") or "review"),
            "quality": int(ep.get("quality", 0) or 0), "frames": int(ep.get("frames", 0) or 0),
            "fps": int(ep.get("fps", 30) or 30), "durationS": float(ep.get("durationS", 0.0) or 0.0),
            "createdAt": int(ep.get("createdAt", 0) or 0),
            "warnings": warnings if warnings_limit is None else warnings[:warnings_limit], "warningCount": len(warnings),
            "lateFrames": int(ep.get("lateFrames", 0) or 0), "cameraDrops": ep.get("cameraDrops", {}),
            "maxSkewMs": float(ep.get("maxSkewMs", 0.0) or 0.0),
            "maxForceLeft": float(ep.get("maxForceLeft", 0.0) or 0.0),
            "maxForceRight": float(ep.get("maxForceRight", 0.0) or 0.0),
            "trainingQuality": ep.get("trainingQuality", {}), "qualityAssessment": ep.get("qualityAssessment", {}),
            "alignmentExceptions": ep.get("alignmentExceptions", []), "alignmentCounts": ep.get("alignmentCounts", {}),
            "forceAlarmFrames": int(ep.get("forceAlarmFrames", 0) or 0), "health": ep.get("health", {}),
            "episodeIndex": ep.get("episodeIndex"), "motionOrigin": ep.get("motionOrigin", {}),
            "participation": ep.get("participation"),
            "features": self.feature_summary(d),
            "cameraResolutions": self.camera_resolutions(d),
            "samples": self.samples(d, dataset_id, ep) if samples else [],
        }
        out["featureSummary"] = out["features"]
        return out

    def list(self) -> list[dict[str, Any]]:
        if not self.root.is_dir():
            return []
        out = []
        for d in sorted(p for p in self.root.iterdir() if p.is_dir() and not p.name.startswith(".")):
            info = self.info(d)
            if not info:
                continue
            app = self.app_info(d)
            out.append({
                "id": d.name, "name": str(app.get("name") or d.name), "status": str(app.get("status") or "local"),
                "root": str(d), "fps": int(info.get("fps", 30)), "createdAt": int(app.get("createdAt", 0) or 0),
                "updatedAt": int(app.get("updatedAt", 0) or 0),
                "format": str(app.get("format") or "lerobot-v3-native"),
                "dataContract": app.get("dataContract") or {"status": "unknown"},
                "totalEpisodes": int(info.get("total_episodes", 0)), "totalFrames": int(info.get("total_frames", 0)),
                "featureSummary": self.feature_summary(d), "cameraResolutions": self.camera_resolutions(d),
                "episodes": [self.episode_for_api(d, d.name, e, warnings_limit=LIST_WARNINGS_LIMIT)
                             for e in self.visible(self.all_episodes(d))],
            })
        return sorted(out, key=lambda x: x["updatedAt"], reverse=True)

    def find(self, d: Path, episode_id: str, visible_only: bool = True) -> dict[str, Any]:
        eps = self.all_episodes(d)
        for e in (self.visible(eps) if visible_only else eps):
            if str(e.get("id")) == episode_id:
                return e
        raise FileNotFoundError(episode_id)

    def episode_detail(self, dataset_id: str, episode_id: str) -> dict[str, Any]:
        d = self.dataset_dir(dataset_id)
        return {"episode": self.episode_for_api(d, dataset_id, self.find(d, episode_id), samples=True)}

    # ------------------------------------------------------------ 曲线样本
    def read_rows(self, d: Path, ep: dict[str, Any], columns: list[str]) -> list[dict[str, Any]]:
        import pyarrow.dataset as ds  # noqa: PLC0415
        files = sorted((d / "data").glob("chunk-*/*.parquet"))
        if not files:
            return []
        dset = ds.dataset([str(f) for f in files], format="parquet")
        cols = [c for c in ["episode_index", "frame_index", *columns] if c in dset.schema.names]
        idx = ep.get("episodeIndex")
        if idx is None:
            return []
        table = dset.to_table(columns=cols, filter=ds.field("episode_index") == int(idx)).sort_by("frame_index")
        return table.to_pylist()

    def samples(self, d: Path, dataset_id: str, ep: dict[str, Any], max_samples: int = MAX_SAMPLES) -> list[dict[str, Any]]:
        try:
            rows = self.read_rows(d, ep, ["observation.state", "action", "observation.pulses",
                                          "observation.force_left", "observation.force_right"])
        except Exception:  # noqa: BLE001
            return []
        stride = max(1, len(rows) // max_samples)
        cams = list(self.camera_resolutions(d))
        eid = str(ep.get("id", ""))
        out = []
        for r in rows[::stride]:
            s = _floats(r.get("observation.state"), 14)
            a = _floats(r.get("action"), 14)
            p = _floats(r.get("observation.pulses"), 12)
            frame = int(r.get("frame_index", 0))
            ui = lambda v, b: v[b:b + 3] + [x / 1000.0 for x in v[b + 3:b + 6]]   # noqa: E731  旧 UI：µm + 度
            out.append({
                "frame": frame, "leftJoints": ui(s, 0), "rightJoints": ui(s, 7),
                "leftPulses": p[:6], "rightPulses": p[6:12],
                "forceLeft": _floats(r.get("observation.force_left"), 6),
                "forceRight": _floats(r.get("observation.force_right"), 6),
                "leftGripperMm": s[6], "rightGripperMm": s[13],
                "leftAction": ui(a, 0) + [a[6]], "rightAction": ui(a, 7) + [a[13]],
                "images": {c: f"/api/datasets/{dataset_id}/frame_image?episode_id={eid}&camera={c}&frame={frame}"
                           for c in cams},
            })
        return out

    # ------------------------------------------------------------ 图像
    def frame_image(self, dataset_id: str, episode_id: str, camera: str, frame: int, max_width: int = 0) -> bytes:
        import cv2  # noqa: PLC0415
        if camera not in CAMERA_FEATURE:
            raise FileNotFoundError(camera)
        d = self.dataset_dir(dataset_id)
        info = self.info(d)
        key = CAMERA_FEATURE[camera]
        if (info.get("features", {}).get(key) or {}).get("dtype") != "video":
            raise FileNotFoundError(f"{camera} 不是视频特征")
        ep = self.find(d, episode_id, visible_only=False)
        meta = next((m for m in self.native_episode_meta(d) if int(m.get("episode_index", -1)) == int(ep.get("episodeIndex", -2))), None)
        if meta is None:
            raise FileNotFoundError(f"episode 元数据缺失：{episode_id}")
        path = d / info.get("video_path", "videos/{video_key}/chunk-{chunk_index:03d}/file-{file_index:03d}.mp4").format(
            video_key=key, chunk_index=int(meta[f"videos/{key}/chunk_index"]), file_index=int(meta[f"videos/{key}/file_index"]))
        if not path.is_file():
            raise FileNotFoundError(str(path))
        fps = float(info.get("fps", 30))
        t = float(meta[f"videos/{key}/from_timestamp"]) + max(0, int(frame)) / fps
        cap = cv2.VideoCapture(str(path))
        try:
            cap.set(cv2.CAP_PROP_POS_MSEC, t * 1000.0)
            ok, img = cap.read()
        finally:
            cap.release()
        if not ok or img is None:
            raise FileNotFoundError(f"{camera} 第 {frame} 帧解码失败")
        if max_width and img.shape[1] > max_width:
            h = int(img.shape[0] * max_width / img.shape[1])
            img = cv2.resize(img, (max_width, h), interpolation=cv2.INTER_AREA)
        ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 85])
        if not ok:
            raise FileNotFoundError("JPEG 编码失败")
        return bytes(buf)

    # ------------------------------------------------------------ 修改（只动旁路文件）
    def update_episode(self, dataset_id: str, episode_id: str, patch: dict[str, Any]) -> dict[str, Any]:
        d = self.dataset_dir(dataset_id)
        name = str(patch.get("name", "") or "").strip()
        status = str(patch.get("status", "") or "").strip()
        if status and status not in STATUSES:
            raise ValueError(f"状态只能是 {STATUSES}")

        def fn(e: dict[str, Any]) -> None:
            if name:
                e["name"] = name
            if status:
                e["status"] = status
                if status != "invalid":
                    e["deleted"] = False
            if "note" in patch:
                e["reviewNote"] = str(patch.get("note") or "")[:500]
            e["updatedAt"] = now_ms()
        self._ensure_list(d)
        try:
            E.update(d, episode_id, fn)
        except KeyError:
            raise FileNotFoundError(episode_id) from None
        return {"episode": episode_id}

    def delete_episode(self, dataset_id: str, episode_id: str) -> dict[str, Any]:
        d = self.dataset_dir(dataset_id)

        def fn(e: dict[str, Any]) -> None:
            e["deleted"], e["status"], e["updatedAt"] = True, "invalid", now_ms()
        self._ensure_list(d)
        try:
            E.update(d, episode_id, fn)
        except KeyError:
            raise FileNotFoundError(episode_id) from None
        return {"deleted": episode_id}

    def _ensure_list(self, d: Path) -> None:
        """外来数据集没有 episodes.jsonl：先按 LeRobot 元数据生成，再修改。"""
        if not E.path_of(d).exists():
            items = self.all_episodes(d)
            E.update_many(d, lambda cur: cur.extend(i for i in items if i not in cur))

    def update_dataset(self, dataset_id: str, patch: dict[str, Any]) -> dict[str, Any]:
        d = self.dataset_dir(dataset_id)
        name = str(patch.get("name", "") or "").strip()
        with E.locked(d):                     # 写入进程保存时也改 appstation_info（同一把锁）
            app = self.app_info(d)
            if name:
                app["name"] = name
            app["updatedAt"] = now_ms()
            _write_json(d / "meta" / "appstation_info.json", app)
        return {"dataset": {"id": dataset_id, "name": app.get("name", dataset_id)}}

    def delete_dataset(self, dataset_id: str) -> dict[str, Any]:
        d = self.dataset_dir(dataset_id)
        if self._active is not None and self._active() == dataset_id:
            raise PermissionError("录制节点正在使用这个数据集，先切换到别的数据集再删除")
        target, root = d.resolve(), self.root.resolve()
        target.relative_to(root)                 # 越界则 ValueError
        shutil.rmtree(target)
        return {"deleted": dataset_id}

    def stats(self, dataset_id: str) -> dict[str, Any]:
        d = self.dataset_dir(dataset_id)
        eps = self.visible(self.all_episodes(d))
        status_counts: dict[str, int] = {}
        rec_counts: dict[str, int] = {}
        warnings: list[str] = []
        frames = 0
        dur = mfl = mfr = 0.0
        for e in eps:
            st = str(e.get("status") or "review")
            status_counts[st] = status_counts.get(st, 0) + 1
            rec = (e.get("qualityAssessment") or {}).get("recommendation")
            if rec:
                rec_counts[rec] = rec_counts.get(rec, 0) + 1
            frames += int(e.get("frames", 0) or 0)
            dur += float(e.get("durationS", 0.0) or 0.0)
            mfl = max(mfl, float(e.get("maxForceLeft", 0.0) or 0.0))
            mfr = max(mfr, float(e.get("maxForceRight", 0.0) or 0.0))
            warnings += [str(w) for w in (e.get("warnings") or [])[:5]]
        info = self.info(d)
        return {"dataset": dataset_id, "format": str(self.app_info(d).get("format") or "lerobot-v3-native"),
                "fps": int(info.get("fps", 30)), "episodes": len(eps), "frames": frames, "durationS": round(dur, 3),
                "statusCounts": status_counts, "recommendationCounts": rec_counts,
                "maxForceLeft": mfl, "maxForceRight": mfr, "warnings": warnings[:50], "features": info.get("features", {})}

    def split(self, dataset_id: str, payload: dict[str, Any]) -> dict[str, Any]:
        d = self.dataset_dir(dataset_id)
        ids = sorted(str(e.get("id")) for e in self.visible(self.all_episodes(d)) if e.get("id"))
        ratios = payload.get("ratios") if isinstance(payload.get("ratios"), dict) else {}

        def r(k: str, dflt: float) -> float:
            try:
                v = float(ratios.get(k, dflt))
            except (TypeError, ValueError):
                v = dflt
            return v if v >= 0 and math.isfinite(v) else dflt      # R-10：某个分集可以设为 0
        tr, va, te = r("train", 0.8), r("val", 0.1), r("test", 0.1)
        if tr + va + te <= 0:
            tr, va, te = 0.8, 0.1, 0.1
        tot = tr + va + te
        n = len(ids)
        ntr = min(n, int(round(n * tr / tot)))
        nva = min(n - ntr, int(round(n * va / tot)))
        out = {"dataset": dataset_id, "createdAt": now_ms(), "ratios": ratios,
               "splits": {"train": ids[:ntr], "val": ids[ntr:ntr + nva], "test": ids[ntr + nva:]}}
        _write_json(d / "meta" / "splits.json", out)
        return out

    def clean(self, dataset_id: str, payload: dict[str, Any]) -> dict[str, Any]:
        """按规则找出低质量 episode（帧数过少 / 对齐异常比例过高 / 质检建议重录），apply=true 时标记 invalid。"""
        d = self.dataset_dir(dataset_id)
        min_frames = int(payload.get("minFrames", 1) or 1)
        max_exc = float(payload.get("maxAlignmentRatio", payload.get("maxLateFrameRatio", 0.2)) or 0.2)
        drop_rerecord = bool(payload.get("invalidateRerecord", True))
        apply = bool(payload.get("apply", False))
        eps = self.visible(self.all_episodes(d))
        issues, bad = [], set()
        for e in eps:
            eid, frames = str(e.get("id", "")), int(e.get("frames", 0) or 0)
            exc = sum(int(v or 0) for v in (e.get("alignmentCounts") or {}).values())
            reasons = []
            if frames < min_frames:
                reasons.append(f"frames<{min_frames}")
            if frames > 0 and exc / frames > max_exc:
                reasons.append(f"alignment_ratio>{max_exc:.3f}")
            if drop_rerecord and (e.get("qualityAssessment") or {}).get("recommendation") == "rerecord":
                reasons.append("quality_rerecord")
            if reasons:
                bad.add(eid)
                issues.append({"episodeId": eid, "reasons": reasons})
        applied = False
        if apply and bad:
            self._ensure_list(d)

            def fn(items: list[dict[str, Any]]) -> None:
                for it in items:
                    if str(it.get("id")) in bad:
                        it["status"], it["updatedAt"] = "invalid", now_ms()
            E.update_many(d, fn)
            applied = True
        report = {"dataset": dataset_id, "apply": apply, "applied": applied, "issues": issues, "checked": len(eps)}
        _write_json(d / "meta" / "cleaning_report.json", report)
        return report

    def review_saved(self, dataset_id: str) -> dict[str, Any]:
        d = self.dataset_dir(dataset_id)
        with E.locked(d):
            app = self.app_info(d)
            app["updatedAt"] = now_ms()
            app["reviewSavedAt"] = app["updatedAt"]
            _write_json(d / "meta" / "appstation_info.json", app)
        return {"saved": dataset_id, "updatedAt": app["updatedAt"]}

    def resolve_file(self, dataset_id: str, rel: str) -> Path:
        d = self.dataset_dir(dataset_id)
        target = (d / rel).resolve()
        target.relative_to(d.resolve())
        if not target.is_file():
            raise FileNotFoundError(rel)
        return target
