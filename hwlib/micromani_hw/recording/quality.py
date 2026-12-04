"""录制质检（B-32）：沿用旧平台 dataset_recorder 的三级建议（accept 接受 / review 复核 / rerecord 重录）与
trainingQuality 起止条件摘要，字段名与旧平台一致（旧前端的质检弹窗、数据集页可直接显示）。

与旧平台的差异（新硬件 / 新链路）：
- 旧平台的“迟帧 / 相机 fallback / 最低帧率”来自它的录制调度；新链路按时间网格补帧，不存在迟帧，
  改为按来源统计“对齐异常”（取不到 max_skew 内的样本、退回更早样本）的比例。
- 新增：编码器跟随误差、滑台掉线、夹爪过热 / 不可用（来自旁路 encoder_raw / gripper_raw）。
- 起点偏离工作原点：旧平台 state 本身相对原点；新平台 state 为绝对指令位置，减去录制开始时的工作原点
  （没记录原点则跳过此项，并在 trainingQuality 里注明 originKnown=false）。
- 夹爪起止张开：PGEA-2-10 全开 10 mm（旧平台 26 mm），阈值可配置，设为 None 关闭。
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Sequence

VERSION = "micromani.record_quality_assessment.v1"
TRAINING_VERSION = "micromani.training_quality.v1"
OPS = ("left", "right")
RANK = {"accept": 0, "review": 1, "rerecord": 2}
STATUS_OF = {"accept": "valid", "review": "review", "rerecord": "invalid"}   # 旧前端 episode 状态


@dataclass
class QualityConfig:
    alignment_review_rate: float = 0.01        # 旧 QUALITY_ALIGNMENT_REVIEW_RATE
    alignment_rerecord_rate: float = 0.10
    camera_review_rate: float = 0.02           # 旧 QUALITY_CAMERA_REVIEW_RATE
    camera_rerecord_rate: float = 0.05         # 旧 QUALITY_CAMERA_RERECORD_RATE
    origin_review_um: float = 500.0            # 旧 QUALITY_ORIGIN_REVIEW_UM
    origin_rerecord_um: float = 1000.0         # 旧 QUALITY_ORIGIN_RERECORD_UM
    active_translation_um: float = 500.0       # 旧 QUALITY_ACTIVE_TRANSLATION_RANGE_UM
    start_gripper_mm: float | None = 10.0      # 起止夹爪应张开到的开口；None = 不检查
    gripper_tolerance_mm: float = 1.0          # 旧 RECORD_START_GRIPPER_TOLERANCE_MM
    force_peak_n: float = 4.0                  # 旧平台力峰值复核阈值
    min_duration_s: float = 1.0
    following_error_limit: tuple[float, ...] | None = None   # 物理轴序，mm / deg；None = 不检查


def _finite(v: Any) -> float | None:
    try:
        v = float(v)
    except (TypeError, ValueError):
        return None
    return v if math.isfinite(v) else None


class TrainingTracker:
    """逐帧记录 14 维 state / action（操作者左 7 + 右 7：X Y Z µm、Roll Pitch Yaw mdeg、夹爪 mm）的起止值与动作范围。"""

    def __init__(self, fps: int) -> None:
        self.fps = max(1, int(fps))
        self.n = 0
        self.first_state: list[float] | None = None
        self.first_action: list[float] | None = None
        self.last_state: list[float] | None = None
        self.last_action: list[float] | None = None
        self.amin = [math.inf] * 14
        self.amax = [-math.inf] * 14
        self.first_second_grip = [math.inf, math.inf]

    def add(self, state: Sequence[float], action: Sequence[float]) -> None:
        if len(state) < 14 or len(action) < 14:
            return
        s, a = [float(v) for v in state[:14]], [float(v) for v in action[:14]]
        if self.first_state is None:
            self.first_state, self.first_action = s, a
        self.last_state, self.last_action = s, a
        for i, v in enumerate(a):
            self.amin[i], self.amax[i] = min(self.amin[i], v), max(self.amax[i], v)
        if self.n < self.fps:
            for slot, base in enumerate((0, 7)):
                self.first_second_grip[slot] = min(self.first_second_grip[slot], a[base + 6])
        self.n += 1

    def summary(self, hw_of: dict[str, str], origins: dict[str, Sequence[float] | None],
                cfg: QualityConfig) -> dict[str, Any]:
        """trainingQuality（旧平台字段）。origins：操作者侧 → 语义原点（mm / deg）或 None。"""
        if self.first_state is None:
            return {}
        fs, fa, ls, la = self.first_state, self.first_action, self.last_state, self.last_action
        sides: dict[str, Any] = {}
        active: list[str] = []
        for slot, (op, base) in enumerate((("left", 0), ("right", 7))):
            hw = hw_of.get(op, "")
            if not hw:
                continue
            ranges = [self.amax[base + i] - self.amin[base + i] for i in range(3)]
            grip_range = self.amax[base + 6] - self.amin[base + 6]
            if max(ranges) >= cfg.active_translation_um or grip_range >= 2 * cfg.gripper_tolerance_mm:
                active.append(op)
            o = origins.get(op)
            if o is not None and len(o) >= 6:
                d = [fs[base + i] - float(o[i]) * 1000.0 for i in range(6)]
                start_norm = math.sqrt(sum(v * v for v in d[:3]))
                start_rot = max(abs(v) for v in d[3:6])
            else:
                start_norm = start_rot = None
            fsg = self.first_second_grip[slot]
            sides[op] = {
                "hardwareSide": hw, "gripperParticipating": True, "originKnown": o is not None,
                "startTranslationNormUm": None if start_norm is None else round(start_norm, 3),
                "startRotationMaxMdeg": None if start_rot is None else round(start_rot, 3),
                "startStateGripperMm": round(fs[base + 6], 3), "startActionGripperMm": round(fa[base + 6], 3),
                "firstSecondMinActionGripperMm": round(fsg, 3) if math.isfinite(fsg) else None,
                "endStateGripperMm": round(ls[base + 6], 3), "endActionGripperMm": round(la[base + 6], 3),
                "translationRangeUm": [round(v, 3) for v in ranges], "maxTranslationRangeUm": round(max(ranges), 3),
                "actionGripperMinMm": round(self.amin[base + 6], 3), "actionGripperMaxMm": round(self.amax[base + 6], 3),
            }
        return {"version": TRAINING_VERSION, "activeDatasetSides": active, "sides": sides,
                "startGripperExpectedMm": cfg.start_gripper_mm}


def sidecar_health(side_rows: dict[str, list[dict]], fe_limit: Sequence[float] | None) -> dict[str, Any]:
    """旁路行汇总：每个硬件臂的掉线样本数、各物理轴最大 |跟随误差|、夹爪最高温 / 过热 / 不可用样本数。"""
    arms: dict[str, Any] = {}
    for r in side_rows.get("encoder_raw", []):
        h = arms.setdefault(r.get("hardware_side", ""), {"samples": 0, "offline": 0, "maxFollowingError": [0.0] * 6,
                                                          "followingErrorOver": 0})
        h["samples"] += 1
        h["offline"] += 0 if r.get("online", True) else 1
        over = False
        for i, v in enumerate((r.get("following_error") or [])[:6]):
            v = _finite(v)
            if v is None:
                continue
            h["maxFollowingError"][i] = max(h["maxFollowingError"][i], abs(v))
            if fe_limit is not None and i < len(fe_limit) and abs(v) > fe_limit[i]:
                over = True
        h["followingErrorOver"] += int(over)
    grippers: dict[str, Any] = {}
    for r in side_rows.get("gripper_raw", []):
        g = grippers.setdefault(r.get("hardware_side", ""), {"samples": 0, "unusable": 0, "thermalSamples": 0,
                                                             "maxTemperatureC": None})
        g["samples"] += 1
        g["unusable"] += 0 if r.get("usable", True) else 1
        g["thermalSamples"] += 1 if (r.get("thermal_state") or 0) else 0
        t = _finite(r.get("temperature_c"))
        if t is not None:
            g["maxTemperatureC"] = t if g["maxTemperatureC"] is None else max(g["maxTemperatureC"], t)
    for h in arms.values():
        h["maxFollowingError"] = [round(v, 6) for v in h["maxFollowingError"]]
    return {"arms": arms, "grippers": grippers}


def assess(ep: dict[str, Any], cfg: QualityConfig, cameras: Sequence[str] = ()) -> dict[str, Any]:
    """把一条 episode 的统计压成三级建议（同旧平台 _quality_assessment 的结构），原始统计不丢。"""
    rec = "accept"
    reasons: list[dict[str, str]] = []

    def add(level: str, code: str, message: str) -> None:
        nonlocal rec
        if RANK[level] > RANK[rec]:
            rec = level
        reasons.append({"severity": level, "code": code, "message": message})

    frames = max(1, int(ep.get("frames", 0) or 0))
    counts = ep.get("alignmentCounts") or {}
    rates: dict[str, float] = {}
    for src in ("arm", "gripper", "force"):
        n = int(counts.get(src, 0) or 0)
        rate = n / frames
        rates[src] = round(rate, 6)
        if rate >= cfg.alignment_rerecord_rate:
            add("rerecord", "alignment_exceeded", f"{src} 对齐超限 {n} 帧（{rate:.1%}），时序明显不可靠")
        elif rate >= cfg.alignment_review_rate:
            add("review", "alignment_exceeded", f"{src} 对齐超限 {n} 帧（{rate:.1%}），请复核时序后用于训练")
    cam_rates: dict[str, float] = {}
    for cam in cameras:
        n = int(counts.get(f"camera:{cam}", 0) or 0) + int(counts.get(f"overrun:{cam}", 0) or 0)
        rate = n / frames
        cam_rates[cam] = round(rate, 6)
        if rate >= cfg.camera_rerecord_rate:
            add("rerecord", f"camera_{cam}", f"{cam} 相机异常率 {rate:.1%}（无同步帧或写入跟不上）")
        elif rate >= cfg.camera_review_rate:
            add("review", f"camera_{cam}", f"{cam} 相机异常率 {rate:.1%}")

    dur = float(ep.get("durationS", 0.0) or 0.0)
    if dur < cfg.min_duration_s:
        add("review", "short_episode", f"时长仅 {dur:.2f} s，请确认是否误触停止")
    peak = max(float(ep.get("maxForceLeft", 0.0) or 0.0), float(ep.get("maxForceRight", 0.0) or 0.0))
    if peak > cfg.force_peak_n:
        add("review", "force_peak", f"力觉峰值 {peak:.2f} N 超过 {cfg.force_peak_n:g} N，请确认是否发生碰撞或异常接触")
    alarm = int(ep.get("forceAlarmFrames", 0) or 0)
    if alarm:
        add("review", "force_alarm", f"{alarm} 帧力 / 力矩超过提醒阈值")

    health = ep.get("health") or {}
    for hw, h in (health.get("arms") or {}).items():
        if h.get("offline"):
            add("rerecord", "arm_offline", f"{hw} 滑台录制中掉线 {h['offline']} 次")
        if h.get("followingErrorOver"):
            add("review", "following_error", f"{hw} 跟随误差超限 {h['followingErrorOver']} 个样本"
                f"（最大 {max(h.get('maxFollowingError') or [0.0]):.4f}）")
    for hw, g in (health.get("grippers") or {}).items():
        if g.get("thermalSamples"):
            add("review", "gripper_thermal", f"{hw} 夹爪录制中处于降力 / 过热保护（最高 {g.get('maxTemperatureC')} ℃）")
        if g.get("unusable"):
            add("rerecord", "gripper_unusable", f"{hw} 夹爪录制中不可用 {g['unusable']} 个样本")

    tq = ep.get("trainingQuality") or {}
    if tq:
        active = tq.get("activeDatasetSides") or []
        if not active:
            add("review", "active_side_unknown", "未识别出明显活动侧，请确认本条是否完整执行任务")
        exp = cfg.start_gripper_mm
        tol = cfg.gripper_tolerance_mm
        for op in active:
            m = (tq.get("sides") or {}).get(op) or {}
            label = f"操作者{'左' if op == 'left' else '右'} / 硬件{m.get('hardwareSide', '')}"
            o = m.get("startTranslationNormUm")
            if o is not None:
                if o > cfg.origin_rerecord_um:
                    add("rerecord", "start_origin", f"{label} 起点偏离工作原点 {o / 1000.0:.2f} mm")
                elif o > cfg.origin_review_um:
                    add("review", "start_origin", f"{label} 起点偏离工作原点 {o / 1000.0:.2f} mm")
            if exp is None:
                continue
            sa, ss = float(m.get("startActionGripperMm", 0.0)), float(m.get("startStateGripperMm", 0.0))
            ea, es = float(m.get("endActionGripperMm", 0.0)), float(m.get("endStateGripperMm", 0.0))
            fsec = m.get("firstSecondMinActionGripperMm")
            if abs(sa - exp) > tol:
                add("rerecord", "start_gripper_action", f"{label} 起始夹爪目标 {sa:.2f} mm，协议要求接近 {exp:g} mm")
            if abs(ss - exp) > 2 * tol:
                add("rerecord", "start_gripper_state", f"{label} 起始夹爪反馈仅 {ss:.2f} mm")
            elif abs(ss - exp) > tol:
                add("review", "start_gripper_state", f"{label} 起始夹爪反馈 {ss:.2f} mm，尚未完全张开")
            if fsec is not None and float(fsec) < exp - 2 * tol:
                add("review", "early_gripper_change", f"{label} 前 1 秒夹爪目标最低 {float(fsec):.2f} mm")
            if ea < exp - tol:
                add("review", "end_gripper_action", f"{label} 保存时夹爪目标仅 {ea:.2f} mm")
            if es < exp - 2 * tol:
                add("review", "end_gripper_state", f"{label} 保存时夹爪反馈仅 {es:.2f} mm")

    return {"version": VERSION, "recommendation": rec, "reasons": reasons, "lateRate": 0.0,
            "alignmentRates": rates, "cameraDropRates": cam_rates}


def warnings_of(ep: dict[str, Any]) -> list[str]:
    """旧平台风格的原始告警字符串（列表页只显示前 20 条）。"""
    out = [f"{k} alignment exceptions: {v}" for k, v in sorted((ep.get("alignmentCounts") or {}).items()) if v]
    if ep.get("forceAlarmFrames"):
        out.append(f"force alarm frames: {ep['forceAlarmFrames']}")
    return out


def quality_score(assessment: dict[str, Any], ep: dict[str, Any]) -> int:
    """列表用的 0–99 分（旧平台 _episode_quality：96 起扣分，下限 40）。"""
    frames = max(1, int(ep.get("frames", 0) or 0))
    exc = sum(int(v or 0) for v in (ep.get("alignmentCounts") or {}).values())
    score = 96 - round(100 * exc / frames) * 2
    score -= 10 * sum(1 for r in assessment.get("reasons", []) if r.get("severity") == "review")
    score -= 25 * sum(1 for r in assessment.get("reasons", []) if r.get("severity") == "rerecord")
    return max(40, min(99, score))
