#!/usr/bin/env python3
"""LeRobot 写入进程（运行在 .venv-lerobot，Python 3.12 + lerobot ≥ 0.5.2）。由 recorder 节点拉起，stdin / stdout 走
micromani_hw.recording.protocol 消息；日志写 stderr。

命令（每条都回 {"ok": true, ...} 或 {"ok": false, "error": "..."}）：
  open     {root, repo_id, fps, features, app_info}   新建或续写（续写前核对 features 与录制契约一致）
  frame    {values: {特征: [float...]}, task, images: [{key: 特征名, ring: 帧环路径, seq: 帧序号}]}
           图像从共享内存帧环直接读（micromani_hw.camera.ring）；该槽已被覆盖时改用环内最新帧并在回复 overrun 里列出
  save     {sidecars: {encoder_raw: [...], gripper_raw: [...]}, quality: {episode 记录（质检等）}}
           追加一行到 meta/episodes.jsonl（旧平台格式），appstation_info.episodeQuality 只存摘要
  discard  {}
  close    {}
写法沿用旧平台 dataset_recorder 的 native writer：create(metadata_buffer_size=1, batch_encoding_size=1,
streaming_encoding=True)；resume 后同样把 _metadata_buffer_size 设为 1；每条保存后 finalize 再 resume，
保证断电 / 崩溃时已保存的 episode 完整可读。
"""
from __future__ import annotations

import json
import signal
import sys
import time
import traceback
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "hwlib"))
from micromani_hw.camera.ring import RingReader  # noqa: E402
from micromani_hw.recording import episodes  # noqa: E402
from micromani_hw.recording.protocol import read_msg, write_msg  # noqa: E402


def log(*a) -> None:
    print("[lerobot_writer]", *a, file=sys.stderr, flush=True)


def now_ms() -> int:
    return int(time.time() * 1000)


class Writer:
    def __init__(self) -> None:
        import numpy as np
        from lerobot.datasets.lerobot_dataset import LeRobotDataset
        self.np, self.LRD = np, LeRobotDataset
        self.ds = None
        self.root: Path | None = None
        self.repo_id = ""
        self.frames_in_episode = 0
        self.rings: dict[str, RingReader] = {}
        self.video_codec = "h264"

    # ---------------------------------------------------------------- 打开
    def _kw(self) -> dict:
        kw = {"batch_encoding_size": 1, "streaming_encoding": True}
        if self.video_codec:
            from lerobot.configs.video import RGBEncoderConfig  # noqa: PLC0415
            kw["rgb_encoder"] = RGBEncoderConfig(vcodec=self.video_codec)
        return kw

    def _resume(self) -> None:
        self.ds = self.LRD.resume(repo_id=self.repo_id, root=self.root, **self._kw())
        if hasattr(self.ds.meta, "_metadata_buffer_size"):
            self.ds.meta._metadata_buffer_size = 1

    def open(self, h: dict) -> dict:
        self.root, self.repo_id = Path(h["root"]).expanduser(), h["repo_id"]
        self.video_codec = str(h.get("app_info", {}).get("vcodec") or "h264")
        feats = {k: dict(v, shape=tuple(v["shape"])) for k, v in h["features"].items()}
        info_path = self.root / "meta" / "info.json"
        if info_path.exists():
            info = json.loads(info_path.read_text(encoding="utf-8"))
            have = {k: (v.get("dtype"), list(v.get("shape", [])), v.get("names")) for k, v in info["features"].items() if k in feats}
            want = {k: (v["dtype"], list(v["shape"]), v["names"]) for k, v in feats.items()}
            # R-06：多出的特征、以及原数据集有而本次缺的观测 / 动作特征（例如少接一路相机）都不能续写；
            # LeRobot 自带的 timestamp / frame_index / index 等不算录制契约。
            missing = {k for k in info["features"] if k.startswith(("observation.", "action")) and k not in feats}
            if have != want or set(feats) - set(info["features"]) or missing:
                extra = f"（原数据集有、本次缺：{'、'.join(sorted(missing))}）" if missing else ""
                raise RuntimeError(f"已有数据集的特征定义与当前录制契约不一致，不能续写（换一个数据集名称）{extra}")
            if int(info.get("fps", 0)) != int(h["fps"]):
                raise RuntimeError(f"已有数据集 fps={info.get('fps')} 与当前 {h['fps']} 不一致")
            self._resume()
            log("续写", self.root)
        else:
            if self.root.exists() and any(self.root.iterdir()):
                raise RuntimeError(f"目录 {self.root} 已存在且不是 LeRobot 数据集")
            if self.root.exists():
                self.root.rmdir()
            self.ds = self.LRD.create(repo_id=self.repo_id, fps=int(h["fps"]), features=feats, root=self.root,
                                      robot_type=h.get("app_info", {}).get("robot_type", "dual_arm_micro_assembly"),
                                      use_videos=bool(h.get("app_info", {}).get("useVideos", True)),
                                      metadata_buffer_size=1, **self._kw())
            log("新建", self.root)
        self._write_app_info(h.get("app_info", {}))
        return {"episodes": int(self.ds.meta.total_episodes), "frames": int(self.ds.meta.total_frames)}

    def _app_info_path(self) -> Path:
        return self.root / "meta" / "appstation_info.json"

    def _write_app_info(self, new: dict) -> None:
        with episodes.locked(self.root):            # R-06：与 save()、网关改名同一把锁，原子落盘
            self._write_app_info_locked(new)

    def _write_app_info_locked(self, new: dict) -> None:
        p = self._app_info_path()
        old = json.loads(p.read_text(encoding="utf-8")) if p.exists() else {}
        out = dict(new)
        out["createdAt"] = old.get("createdAt", now_ms())
        out["updatedAt"] = now_ms()
        out["episodeQuality"] = old.get("episodeQuality", [])
        hist = old.get("sessionHistory", [])
        hist.append({"openedAt": now_ms(), "recording": new.get("recording"), "hardware": new.get("hardware")})
        out["sessionHistory"] = hist[-50:]
        if old:                                    # 数据集最初的采集条件保留（同旧平台），每次会话另留快照
            for k in ("recording", "hardware"):
                if k in old:
                    out[k] = old[k]
        episodes.write_json_atomic(p, out)

    # ---------------------------------------------------------------- 写帧
    def _ring(self, path: str) -> RingReader:
        r = self.rings.get(path)
        if r is None or r.stale():
            if r is not None:
                r.close()
            r = RingReader("", Path(path))
            self.rings[path] = r
        return r

    def _image(self, spec: dict, shape: tuple) -> tuple:
        """返回 (图像, 是否被覆盖)。"""
        np = self.np
        try:
            r = self._ring(spec["ring"])
        except (FileNotFoundError, ValueError, OSError):
            return np.zeros(shape, np.uint8), True
        f = r.read(int(spec["seq"])) if spec.get("seq") else None
        if f is not None:
            return f.image, False
        if spec.get("seq"):                        # 槽已被覆盖：写入跟不上，退而用最新帧
            f = r.latest()
            if f is not None:
                return f.image, True
        return np.zeros(shape, np.uint8), bool(spec.get("seq"))

    def frame(self, h: dict, blobs: list[bytes]) -> dict:
        np = self.np
        f = {k: np.asarray(v, dtype=np.float32) for k, v in h["values"].items()}
        overrun = []
        for spec in h.get("images", []):
            shape = tuple(self.ds.features[spec["key"]]["shape"])
            img, bad = self._image(spec, shape)
            if img.shape != shape:
                raise ValueError(f"{spec['key']} 帧尺寸 {img.shape} 与数据集 {shape} 不符（相机分辨率改过？）")
            f[spec["key"]] = img
            if bad:
                overrun.append(spec["key"])
        f["task"] = h.get("task") or "dual_arm_micro_assembly"
        self.ds.add_frame(f)
        self.frames_in_episode += 1
        return {"overrun": overrun} if overrun else {}

    def save(self, h: dict) -> dict:
        t0 = time.monotonic()
        from_index = int(self.ds.meta.total_frames)
        self.ds.save_episode()
        idx = int(self.ds.meta.total_episodes) - 1
        self._write_sidecars(idx, h.get("sidecars", {}))
        q = dict(h.get("quality", {}))
        eid = f"episode_{idx:06d}"
        frames = int(q.get("frames", self.frames_in_episode))
        record = {"id": eid, "name": eid, **q, "episodeIndex": idx, "datasetFromIndex": from_index,
                  "datasetToIndex": from_index + frames, "deleted": False, "savedAt": now_ms()}
        episodes.append(self.root, record)          # meta/episodes.jsonl（旧平台格式，含质检与状态）
        p = self._app_info_path()
        qa = q.get("qualityAssessment") or {}
        with episodes.locked(self.root):            # 网关改数据集名称时也拿这把锁
            info = json.loads(p.read_text(encoding="utf-8")) if p.exists() else {}
            info.setdefault("episodeQuality", []).append({
                "episodeIndex": idx, "frames": frames, "durationS": q.get("durationS"), "task": q.get("task"),
                "recommendation": qa.get("recommendation"), "quality": q.get("quality"), "savedAt": now_ms()})
            info["updatedAt"] = now_ms()
            episodes.write_json_atomic(p, info)
        self.ds.finalize()                         # 每条落盘完整，再续写
        self._resume()
        self.frames_in_episode = 0
        log(f"episode {idx} 已保存，用时 {time.monotonic() - t0:.2f} s")
        return {"episode_index": idx, "episodes": int(self.ds.meta.total_episodes), "frames": int(self.ds.meta.total_frames)}

    def _write_sidecars(self, idx: int, sidecars: dict) -> None:
        import pyarrow as pa
        import pyarrow.parquet as pq
        for name, rows in sidecars.items():
            if not rows:
                continue
            d = self.root / name
            d.mkdir(parents=True, exist_ok=True)
            pq.write_table(pa.Table.from_pylist(rows), d / f"episode_{idx:06d}.parquet")

    def discard(self, _h: dict) -> dict:
        self.ds.clear_episode_buffer()
        self.frames_in_episode = 0
        return {}

    def close(self, _h: dict) -> dict:
        if self.ds is not None:
            if self.frames_in_episode:
                self.ds.clear_episode_buffer()
            self.ds.finalize()
            self.ds = None
        for r in self.rings.values():              # R-06：显式关掉共享内存映射
            r.close()
        self.rings.clear()
        return {}


def main() -> int:
    signal.signal(signal.SIGINT, signal.SIG_IGN)   # 终端 Ctrl-C 会发给整个进程组：由 recorder 发 close / 关管道来收尾
    stdin, stdout = sys.stdin.buffer, sys.stdout.buffer
    sys.stdout = sys.stderr                        # 库里的 print 不能污染协议通道
    try:
        w = Writer()
    except Exception as exc:  # noqa: BLE001
        write_msg(stdout, {"ok": False, "error": f"导入 lerobot 失败：{exc}"})
        return 2
    write_msg(stdout, {"ok": True, "hello": "lerobot_writer"})
    while True:
        try:
            h, blobs = read_msg(stdin)
        except EOFError:
            w.close({})
            return 0
        cmd = h.get("cmd")
        try:
            if cmd == "frame":
                r = w.frame(h, blobs)
            elif cmd in ("open", "save", "discard", "close"):
                r = getattr(w, cmd)(h)
            else:
                raise ValueError(f"未知命令 {cmd}")
            write_msg(stdout, {"ok": True, **r})
            if cmd == "close":
                return 0
        except Exception as exc:  # noqa: BLE001
            log(traceback.format_exc())
            write_msg(stdout, {"ok": False, "error": f"{type(exc).__name__}: {exc}"})


if __name__ == "__main__":
    sys.exit(main())
