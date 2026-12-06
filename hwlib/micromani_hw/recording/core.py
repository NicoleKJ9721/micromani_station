"""录制核心（与 ROS 无关）：30 Hz 时间网格对齐、按旧平台契约组帧、episode 状态机、旁路数据收集。

状态：IDLE（空闲）→ RECORDING（安全监督进入 RECORDING 时开始）→ PENDING（停止后等待保存 / 丢弃）→ IDLE
     任何写入进程异常 → ERROR（保留错误信息；重新设置数据集可恢复）。
对齐（沿用旧平台）：帧时刻 t_k = t0 + k / fps，滞后 alignment_delay 再组帧；每个来源取 |Δt| ≤ max_skew 的最近样本，
     取不到时回退到不晚于 t_k 的最新样本并记一次对齐异常；action 取 t_k 时刻已下发的最新目标（不超过 action_stale_s）。
单位：state / action 平移 µm、旋转 mdeg、夹爪 mm；pulses 为 MC600 指令脉冲；力 N、N·m（旧契约 units.force = "SI"）。
"""
from __future__ import annotations

import math
import threading
import time
from dataclasses import dataclass, field
from typing import Any, Callable, Protocol, Sequence

from micromani_hw.config import StationConfig
from micromani_hw.recording import contract as C
from micromani_hw.recording.aligner import TimedBuffer
from micromani_hw.recording.quality import QualityConfig, TrainingTracker, assess, quality_score, sidecar_health, warnings_of

IDLE, RECORDING, PENDING, ERROR = "IDLE", "RECORDING", "PENDING", "ERROR"


@dataclass
class RecorderConfig:
    fps: int = 30
    alignment_delay_s: float = 0.10
    max_skew_s: dict[str, float] = field(default_factory=lambda: {"arm": 0.05, "gripper": 0.07, "force": 0.03})
    stale_s: float = 1.0                        # 回退样本最多早于帧时刻这么久
    action_stale_s: float = 1.0                 # 同旧平台 ACTION_STALE_S
    use_videos: bool = True
    cameras: tuple[tuple[str, int, int], ...] = ()   # (相机名, 宽, 高)，顺序即特征顺序
    camera_skew_s: float = 0.035                # 旧平台 SOURCE_MAX_SKEW camera
    video_codec: str = "h264"                   # 同旧平台 APPSTATION_LEROBOT_VCODEC 默认；4K 显微可改 h264_nvenc
    record_force: bool = True
    force_warn_n: tuple[float, ...] = (2.0, 2.0, 3.0, 0.02, 0.02, 0.02)
    quality: QualityConfig = field(default_factory=QualityConfig)


class Writer(Protocol):
    def open(self, root: str, repo_id: str, fps: int, features: dict, app_info: dict) -> dict: ...
    def frame(self, values: dict[str, list[float]], task: str, images: list[dict] | None = None) -> dict: ...
    def save(self, sidecars: dict[str, list[dict]], quality: dict) -> dict: ...
    def discard(self) -> None: ...
    def close(self) -> None: ...


def _clean(x: Any) -> Any:
    if isinstance(x, float):
        return x if math.isfinite(x) else None
    if isinstance(x, dict):
        return {k: _clean(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [_clean(v) for v in x]
    if hasattr(x, "tolist"):
        return _clean(x.tolist())
    return x


def _f(v: Any) -> float:
    try:
        v = float(v)
    except (TypeError, ValueError):
        return 0.0
    return v if math.isfinite(v) else 0.0


class RecorderCore:
    def __init__(self, station: StationConfig, cfg: RecorderConfig, writer_factory: Callable[[], Writer],
                 clock: Callable[[], float] = time.monotonic, rings: Any = None,
                 origin_provider: Callable[[], dict[str, Sequence[float] | None]] | None = None) -> None:
        """origin_provider：返回 硬件臂 → 当前工作原点（语义轴，mm / deg）或 None；录制开始时取一次，用于质检“起点偏离原点”。"""
        self.station, self.cfg, self._factory, self._clock = station, cfg, writer_factory, clock
        self._origin_provider = origin_provider
        self.cam_of_feature = {C.CAMERA_FEATURE_KEYS[k]: k for k, _, _ in cfg.cameras}
        self.last_assessment: dict | None = None
        if rings is None and cfg.cameras:
            from micromani_hw.recording.images import CameraRings      # noqa: PLC0415
            rings = CameraRings([c[0] for c in cfg.cameras])
        self.rings = rings
        self.hw_of = {op: hw for op, hw in station.operator_to_hw.items() if hw}
        self.side_of = {hw: op for op, hw in self.hw_of.items()}
        self.buf: dict[str, TimedBuffer] = {}
        for hw in station.arms:
            for k in ("arm", "gripper", "force", "target", "grip_cmd"):
                self.buf[f"{k}/{hw}"] = TimedBuffer()
        self.state = IDLE
        self.message = "未设置数据集"
        self.writer: Writer | None = None
        self.root = self.dataset = self.task = ""
        self.saved_episodes = 0
        self.total_frames = 0
        # T-05：数据回调（多线程、不拿节点的 _op 锁）与状态机 / 10 Hz status() 之间共享 (state, t0, side_rows,
        # exceptions)。这把锁只包很短的读写，不与慢速写盘竞争。
        self._meta = threading.RLock()
        self._reset_episode()

    # ------------------------------------------------------------------ 数据集
    def features(self) -> dict:
        return C.features(self.cfg.cameras, self.cfg.use_videos)

    def app_info(self) -> dict:
        arms = {hw: {"axis_map": a.axis_map, "axis_sign": a.axis_sign, "enabled_axes": a.enabled_axes,
                     "soft_min": a.soft_min, "soft_max": a.soft_max} for hw, a in self.station.arms.items()}
        return _clean({
            "name": self.dataset, "status": "local", "format": "lerobot-v3-native",
            "dataContract": C.contract_metadata(), "recordingFormat": C.recording_format_metadata(),
            "codebase_version": C.CODEBASE_VERSION, "useVideos": self.cfg.use_videos, "vcodec": self.cfg.video_codec,
            "cameras": {k: {"width": w, "height": h, "feature": C.CAMERA_FEATURE_KEYS[k],
                            **({"device": self.station.cameras[k].device, "captureFps": self.station.cameras[k].fps}
                               if k in self.station.cameras else {})} for k, w, h in self.cfg.cameras},
            "recording": {
                "fps": self.cfg.fps, "recordForce": self.cfg.record_force,
                "forceFields": "measured" if self.cfg.record_force else "zero_filled_record_force_disabled",
                "alignment": ("host monotonic receive times; frames align at episode_start + frame_index / fps; "
                              "nearest sample within maxSkewMs, else latest earlier sample (counted as alignment exception)"),
                "alignmentDelayMs": self.cfg.alignment_delay_s * 1000,
                "maxSkewMs": {**{k: v * 1000 for k, v in self.cfg.max_skew_s.items()}, "camera": self.cfg.camera_skew_s * 1000},
                "images": "shared-memory frame rings (host monotonic capture time), RGB uint8",
                "actionSource": "teleop ArmTarget / GripperCommand at or before frame time (stale ≤ 1 s), else observation",
            },
            "hardware": {"platform": "micromani_station (ROS 2 Humble)", "motion": {"controller": "MC600 ×2", "arms": arms},
                         "gripper": {"model": "DH PGEA-2-10", "strokeMm": 10.0}, "force": {"model": "HKVL-36A"},
                         "operatorToHw": dict(self.station.operator_to_hw)},
            "valueSemantics": {
                "observation.pulses": "MC600 指令脉冲；语义轴 = axis_sign × 物理轴[axis_map]",
                "observation.gripper_current_raw": "PGEA 电流寄存器原值",
                "gripperGapMm": "PGEA-2-10 开口 0–10 mm",
                "observation.state": "指令位置（与旧数据一致）；编码器位置与跟随误差见旁路 encoder_raw/",
            },
        })

    def set_dataset(self, root: str, name: str, task: str) -> tuple[bool, str]:
        if self.state in (RECORDING, PENDING):
            return False, "录制中或有未处理的片段，不能切换数据集"
        name = name.strip()
        if not name or any(c in name for c in "/\\") or name.startswith("."):
            return False, f"数据集名称不合法：{name!r}"
        if self.writer is not None and self.state != ERROR and name == self.dataset and root == self.root:   # 同一数据集：只改任务
            self.task = task.strip()
            self.message = f"数据集 {name}：任务已更新为“{self.task or C.ROBOT_TYPE}”"
            return True, self.message
        self.close()
        w = None
        try:
            w = self._factory()
            info = w.open(f"{root.rstrip('/')}/{name}", f"local/{name}", self.cfg.fps, self.features(),
                          dict(self.app_info(), name=name))
        except Exception as exc:  # noqa: BLE001
            if w is not None:
                try:
                    w.close()
                except Exception:  # noqa: BLE001
                    pass
            self.state, self.message = ERROR, f"打开数据集失败：{exc}"
            return False, self.message
        self.writer, self.root, self.dataset, self.task = w, root, name, task.strip()
        self.saved_episodes, self.total_frames = int(info.get("episodes", 0)), int(info.get("frames", 0))
        self.state, self.message = IDLE, f"数据集 {name} 就绪（已有 {self.saved_episodes} 条）"
        return True, self.message

    def set_task(self, task: str) -> None:
        self.task = task.strip()

    def close(self) -> None:
        if self.writer is not None:
            try:
                if self.state == RECORDING or self.state == PENDING:
                    self.writer.discard()
                self.writer.close()
            except Exception:  # noqa: BLE001
                pass
            self.writer = None

    # ------------------------------------------------------------------ 数据输入（ROS 回调线程）
    def on_arm(self, hw: str, t: float, m: dict) -> None:
        self.buf[f"arm/{hw}"].append(t, m)
        with self._meta:
            if self.state == RECORDING and self.t0 is not None and t >= self.t0:
                self._side_row_arm(hw, t, m)

    def _side_row_arm(self, hw: str, t: float, m: dict) -> None:
        self.side_rows["encoder_raw"].append({
                "t": t - self.t0, "hardware_side": hw, "dataset_side": self.side_of.get(hw, ""),
                "cmd_pos": list(m.get("cmd_pos", [])), "enc_pos": list(m.get("enc_pos", [])),
                "encoder_raw": list(m.get("encoder_raw", [])), "following_error": list(m.get("following_error", [])),
                "online": bool(m.get("online", False))})

    def on_gripper(self, hw: str, t: float, m: dict) -> None:
        self.buf[f"gripper/{hw}"].append(t, m)
        with self._meta:
            if self.state == RECORDING and self.t0 is not None and t >= self.t0:
                self._side_row_gripper(hw, t, m)

    def _side_row_gripper(self, hw: str, t: float, m: dict) -> None:
        self.side_rows["gripper_raw"].append({
                "t": t - self.t0, "hardware_side": hw, "dataset_side": self.side_of.get(hw, ""),
                **{k: m.get(k) for k in ("opening_mm", "position_permille", "current_raw", "temperature_c",
                                         "grip_state", "thermal_state", "usable")}})

    def on_force(self, hw: str, t: float, values: Sequence[float]) -> None:
        self.buf[f"force/{hw}"].append(t, [float(v) for v in values])
        self.force_seen.add(hw)

    def on_arm_target(self, hw: str, t: float, position: Sequence[float]) -> None:
        self.buf[f"target/{hw}"].append(t, list(position))

    def on_gripper_cmd(self, hw: str, t: float, opening_mm: float) -> None:
        self.buf[f"grip_cmd/{hw}"].append(t, float(opening_mm))

    # ------------------------------------------------------------------ 状态机
    def _count(self, key: str) -> None:
        with self._meta:
            self.exceptions[key] = self.exceptions.get(key, 0) + 1

    def _reset_episode(self) -> None:
        with self._meta:
            self._reset_episode_locked()

    def _reset_episode_locked(self) -> None:
        self.t0: float | None = None
        self.t_stop: float | None = None
        self.k = 0
        self.exceptions: dict[str, int] = {}
        self.force_alarm_frames = 0
        self.max_force = {op: 0.0 for op in ("left", "right")}
        self.side_rows: dict[str, list[dict]] = {"encoder_raw": [], "gripper_raw": []}
        self.force_seen: set[str] = getattr(self, "force_seen", set())
        self.started_wall: float | None = None
        self.tracker = TrainingTracker(self.cfg.fps)
        self.origins: dict[str, Sequence[float] | None] = {}

    def on_recording_state(self, active: bool, now: float | None = None) -> None:
        """安全监督状态变化：进入 RECORDING 开始一条，离开（停止 / 急停）则收尾进入 PENDING。"""
        now = self._clock() if now is None else now
        if active and self.state == IDLE:
            if self.writer is None:
                self.message = "未设置数据集，本次录制不会写入（请先在录制条设置数据集）"
                return
            bad = self.rings.problems(1.0, now) if self.rings is not None else []
            if bad:
                self.message = f"相机无画面：{'、'.join(bad)}，本次录制未写入（停止录制后检查相机）"
                return
            origins = self._origins_by_op()
            with self._meta:
                self._reset_episode_locked()
                self.t0, self.started_wall = now, time.time()
                self.origins = origins
                self.state, self.message = RECORDING, "录制中"
        elif active and self.state == PENDING:
            self.message = "上一条片段尚未保存或丢弃，本次录制未写入"
        elif not active and self.state == RECORDING:
            self.t_stop = now
            self.tick(now + self.cfg.alignment_delay_s + 1.0, final=True)
            with self._meta:
                for rows in self.side_rows.values():           # 旁路行只保留到停止时刻
                    rows[:] = [r for r in rows if r["t"] <= now - self.t0 + 1e-9]
                if self.state == RECORDING:                    # R-06：收尾时写入进程出错已置 ERROR，不能被覆盖
                    self.state = PENDING
                    self.message = f"已停止：{self.k} 帧，等待保存或丢弃"

    def tick(self, now: float | None = None, final: bool = False) -> int:
        """组出所有“帧时刻 + 对齐延迟 ≤ now”的帧并送写入进程；返回本次写出的帧数。"""
        if self.state != RECORDING or self.t0 is None or self.writer is None:
            return 0
        now = self._clock() if now is None else now
        n = 0
        while True:
            tk = self.t0 + self.k / self.cfg.fps
            if tk + self.cfg.alignment_delay_s > now or (self.t_stop is not None and tk > self.t_stop):
                break
            try:
                values, images = self.assemble(tk), self.pick_images(tk)
                r = self.writer.frame(values, self.task or C.ROBOT_TYPE, images or None) or {}
            except Exception as exc:  # noqa: BLE001
                self.state, self.message = ERROR, f"写入进程异常：{exc}"
                return n
            for feat in r.get("overrun", []):          # 写入进程读帧时该槽已被覆盖（写入跟不上），用了最新帧
                key = f"overrun:{self.cam_of_feature.get(feat, feat)}"
                self._count(key)
            self.tracker.add(values["observation.state"], values["action"])
            self.k += 1
            n += 1
            if not final and n >= self.cfg.fps:        # 单次最多补 1 s，避免长时间阻塞回调
                break
        return n

    def save(self) -> tuple[bool, str]:
        if self.state != PENDING or self.writer is None:
            return False, "没有待保存的片段"
        if self.k == 0:
            self.writer.discard()
            self.state, self.message = IDLE, "片段为空，已丢弃"
            return False, self.message
        try:
            info = self.writer.save(_clean(self.side_rows), _clean(self.quality()))
        except Exception as exc:  # noqa: BLE001
            self.state, self.message = ERROR, f"保存失败：{exc}"
            return False, self.message
        self.saved_episodes, self.total_frames = int(info.get("episodes", self.saved_episodes + 1)), int(info.get("frames", 0))
        self.state = IDLE
        qa = self.last_assessment or {}
        verdict = {"accept": "通过", "review": "建议复核", "rerecord": "建议重录"}.get(qa.get("recommendation", ""), "")
        first = next((r["message"] for r in qa.get("reasons", []) if r.get("severity") == qa.get("recommendation")), "")
        self.message = (f"已保存 episode {info.get('episode_index', self.saved_episodes - 1):03d}（{self.k} 帧）"
                        + (f"；质检：{verdict}" if verdict else "") + (f"——{first}" if first else ""))
        return True, self.message

    def discard(self) -> tuple[bool, str]:
        if self.state != PENDING or self.writer is None:
            return False, "没有待丢弃的片段"
        try:
            self.writer.discard()
        except Exception as exc:  # noqa: BLE001
            self.state, self.message = ERROR, f"丢弃失败：{exc}"
            return False, self.message
        self.state, self.message = IDLE, f"已丢弃（{self.k} 帧）"
        return True, self.message

    # ------------------------------------------------------------------ 组帧
    def _pick(self, key: str, src: str, t: float) -> Any:
        b = self.buf[key]
        s = b.nearest(t, self.cfg.max_skew_s[src])
        if s is None:
            s = b.at_or_before(t, self.cfg.stale_s)
            self._count(src)
        return None if s is None else s.value

    def assemble(self, t: float) -> dict[str, list[float]]:
        state: list[float] = []
        action: list[float] = []
        pulses: list[float] = []
        cur_raw: list[float] = []
        cur_valid: list[float] = []
        force: dict[str, list[float]] = {}
        over = False
        for op in ("left", "right"):
            hw = self.hw_of.get(op)
            if not hw:
                state += [0.0] * 7; action += [0.0] * 7; pulses += [0.0] * 6
                cur_raw.append(0.0); cur_valid.append(0.0); force[op] = [0.0] * 6
                continue
            a = self.station.arms[hw]
            arm = self._pick(f"arm/{hw}", "arm", t) or {}
            g = self._pick(f"gripper/{hw}", "gripper", t) or {}
            motion = C.side_motion(arm.get("cmd_pos"), a.axis_map, a.axis_sign)
            gap = _f(g.get("opening_mm")) if g.get("usable") else 0.0
            tgt = self.buf[f"target/{hw}"].at_or_before(t, self.cfg.action_stale_s)
            gcmd = self.buf[f"grip_cmd/{hw}"].at_or_before(t, self.cfg.action_stale_s)
            state += motion + [gap]
            action += (C.side_motion(tgt.value, a.axis_map, a.axis_sign) if tgt else motion) + [gcmd.value if gcmd else gap]
            pulses += C.semantic(arm.get("cmd_pulses"), a.axis_map, a.axis_sign)
            cur_raw.append(_f(g.get("current_raw")) if g.get("usable") else 0.0)
            cur_valid.append(1.0 if g.get("usable") else 0.0)
            f = None
            if self.cfg.record_force and hw in self.force_seen:
                f = self._pick(f"force/{hw}", "force", t)
            force[op] = [_f(v) for v in (f or [0.0] * 6)]
            if f:
                self.max_force[op] = max(self.max_force[op], math.sqrt(sum(v * v for v in f[:3])))
                over = over or any(abs(v) >= w for v, w in zip(f, self.cfg.force_warn_n))
        self.force_alarm_frames += int(over)
        return {"observation.state": state, "action": action, "observation.pulses": pulses,
                "observation.force_left": force["left"], "observation.force_right": force["right"],
                "observation.gripper_current_raw": cur_raw, "observation.gripper_current_valid": cur_valid}

    def pick_images(self, t: float) -> list[dict]:
        out = []
        for key, _, _ in self.cfg.cameras:
            ref = self.rings.pick(key, t, self.cfg.camera_skew_s, self.cfg.stale_s)
            if ref.fallback:
                self._count(f"camera:{key}")
            out.append(ref.wire(C.CAMERA_FEATURE_KEYS[key]))
        return out

    # ------------------------------------------------------------------ 状态 / 质检
    def _origins_by_op(self) -> dict[str, Sequence[float] | None]:
        if self._origin_provider is None:
            return {}
        try:
            by_hw = self._origin_provider() or {}
        except Exception:  # noqa: BLE001
            return {}
        return {op: by_hw.get(hw) for op, hw in self.hw_of.items()}

    def quality(self) -> dict:
        """一条 episode 的记录（旧平台 meta/episodes.jsonl 字段；id / episodeIndex / 数据索引由写入进程补）。"""
        cams = [k for k, _, _ in self.cfg.cameras]
        fe = self.station.nodes.get("safety_supervisor", {}).get("following_error_limit")
        qcfg = self.cfg.quality
        if qcfg.following_error_limit is None and fe:
            qcfg = QualityConfig(**{**qcfg.__dict__, "following_error_limit": tuple(float(v) for v in fe)})
        ep = {
            "task": self.task, "status": "review", "frames": self.k, "fps": self.cfg.fps,
            "durationS": round(self.k / self.cfg.fps, 3),
            "createdAt": int(time.time() * 1000), "startedAt": self.started_wall, "native": True,
            "lateFrames": 0,
            "cameraDrops": {c: int(self.exceptions.get(f"camera:{c}", 0)) + int(self.exceptions.get(f"overrun:{c}", 0))
                            for c in cams},
            "alignmentCounts": dict(self.exceptions), "alignmentExceptions": [],
            "forceAlarmFrames": self.force_alarm_frames,
            "maxForceLeft": round(self.max_force.get("left", 0.0), 6),
            "maxForceRight": round(self.max_force.get("right", 0.0), 6),
            "trainingQuality": self.tracker.summary(self.hw_of, self.origins, qcfg),
            "health": sidecar_health(self.side_rows, qcfg.following_error_limit),
            "sidecarRows": {k: len(v) for k, v in self.side_rows.items()},
            "motionOrigin": {op: (None if o is None else [float(v) for v in o]) for op, o in self.origins.items()},
        }
        ep["warnings"] = warnings_of(ep)
        ep["qualityAssessment"] = assess(ep, qcfg, cams)
        ep["quality"] = quality_score(ep["qualityAssessment"], ep)
        self.last_assessment = ep["qualityAssessment"]
        return ep

    def camera_problems(self) -> list[str]:
        return self.rings.problems(1.0) if self.rings is not None else []

    def status(self, now: float | None = None) -> dict:
        with self._meta:                                       # T-05：10 Hz 发布线程与组帧线程并发
            return self._status_locked(now)

    def _status_locked(self, now: float | None) -> dict:
        now = self._clock() if now is None else now
        elapsed = 0.0
        if self.t0 is not None and self.state in (RECORDING, PENDING):
            elapsed = ((self.t_stop or now) - self.t0)
        return {"state": self.state, "message": self.message, "dataset": self.dataset, "root": self.root,
                "task": self.task, "writer_ready": self.writer is not None, "frames": self.k if self.state != IDLE else 0,
                "elapsed_s": round(elapsed, 3), "fps": self.cfg.fps, "started_at": self.started_wall if self.state != IDLE else None,
                "alignment_exceptions": sum(self.exceptions.values()) if self.state != IDLE else 0,
                "force_alarm_frames": self.force_alarm_frames if self.state != IDLE else 0,
                "saved_episodes": self.saved_episodes, "total_frames": self.total_frames}
