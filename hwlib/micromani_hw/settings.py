"""网页“硬件设置”（B-31）：可在线修改的参数白名单、校验、持久化（config/overrides.yaml）与参数快照。

每个参数对应 sides.yaml 里的一条路径（如 nodes.teleop_mapper.translation_gain、arms.hw_left.soft_min）。
  live      ：可热更新的目标 [(节点名, ROS 参数名)]，网关调 /<节点>/set_parameters；节点里有对应的处理
  local     ：网关自己用（手动面板、力警告色）——改完网关立即生效
  restart   ：要重启哪些节点才生效（空 = 不需要）
写入 overrides.yaml 的只是与 sides.yaml 不同的项；sides.yaml 本身不动（仍是“出厂值”，界面可一键恢复）。
"""
from __future__ import annotations

import math
import os
import re
import tempfile
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import yaml

from micromani_hw.config import (AXES, HW_SIDES, ConfigError, StationConfig, deep_merge, overrides_path, parse,
                                 read_yaml, use_overrides)

AX = ["X", "Y", "Z", "Roll", "Pitch", "Yaw"]
GEARS = ["档 1（粗）", "档 2", "档 3（细）"]
F3 = ["Fx", "Fy", "Fz"]
M3 = ["Mx", "My", "Mz"]
F6 = F3 + M3
HW_LABEL = {"hw_left": "硬件左臂", "hw_right": "硬件右臂"}

GROUPS = [
    ("teleop", "遥操作", "档位增益、死区、限速、滤波、夹爪开合映射。改动后离合会重新取参考（松开再捏不需要）。"),
    ("safety", "安全", "跟随误差、心跳超时、力 / 力矩警告阈值。"),
    ("force", "六维力", "低通截止频率、各通道方向（标定后填写）。"),
    ("manual", "手动", "网页手动面板的单步上限与速度。"),
    ("motion", "运动与轴映射", "语义轴 → MC600 物理轴、方向、启用、软限位（语义轴，mm / °）。改完需重启站点。"),
    ("arm", "滑台驱动", "MC600 驱动默认速度等。"),
    ("gripper", "夹爪驱动", "PGEA 温度降额、看门狗。改完需重启夹爪节点。"),
    ("recording", "录制", "数据集根目录、帧率、是否录力、视频编码。改完需重启录制节点。"),
]


@dataclass(frozen=True)
class Setting:
    key: str
    group: str
    label: str
    kind: str                                   # float | int | bool | str | floats | ints | bools | choice
    length: int = 0                             # 向量长度（0 = 标量）
    lo: float | None = None
    hi: float | None = None
    unit: str = ""
    labels: tuple[str, ...] = ()                # 向量各元素名
    choices: tuple[str, ...] = ()
    live: tuple[tuple[str, str], ...] = ()
    local: bool = False
    restart: tuple[str, ...] = ()
    help: str = ""
    default: Any = None                         # sides.yaml 与节点都没写时的默认值（节点内置默认）
    ros_kind: str = ""                          # 节点里声明的 ROS 参数类型与 kind 不同时（如方向 ±1 声明为浮点数组）

    def ros_value(self, value: Any) -> Any:
        k = self.ros_kind or self.kind
        if k == "floats":
            return [float(v) for v in value]
        if k == "float":
            return float(value)
        return value

    def describe(self) -> dict[str, Any]:
        return {"key": self.key, "group": self.group, "label": self.label, "kind": self.kind, "length": self.length,
                "lo": self.lo, "hi": self.hi, "unit": self.unit, "labels": list(self.labels),
                "choices": list(self.choices), "live": bool(self.live) or self.local,
                "restart": list(self.restart), "help": self.help}


def _schema() -> list[Setting]:
    T = "teleop_mapper"
    tm = lambda name: ((T, name),)                                 # noqa: E731
    out = [
        Setting(f"nodes.{T}.translation_gain", "teleop", "平移增益", "floats", 3, 0.0005, 5.0, "mm/mm", tuple(GEARS),
                live=tm("translation_gain"), help="臂位移 / 手位移；A 键切档", default=[0.5, 0.15, 0.03]),
        Setting(f"nodes.{T}.rotation_gain", "teleop", "旋转增益", "floats", 3, 0.0005, 5.0, "°/°", tuple(GEARS),
                live=tm("rotation_gain"), default=[0.5, 0.2, 0.05]),
        Setting(f"nodes.{T}.deadband_mm", "teleop", "平移死区（手）", "float", 0, 0.0, 5.0, "mm", live=tm("deadband_mm"),
                default=0.02),
        Setting(f"nodes.{T}.deadband_deg", "teleop", "旋转死区（手）", "float", 0, 0.0, 10.0, "°", live=tm("deadband_deg"),
                default=0.3),
        Setting(f"nodes.{T}.max_step", "teleop", "单周期步长上限", "floats", 6, 0.0001, 5.0, "mm / °", tuple(AX),
                live=tm("max_step"), help="每个控制周期（50 Hz）目标最多前进多少", default=[0.2, 0.2, 0.2, 0.5, 0.5, 0.2]),
        Setting(f"nodes.{T}.max_velocity", "teleop", "下发速度上限", "floats", 6, 0.001, 50.0, "mm/s / °/s", tuple(AX),
                live=tm("max_velocity"), default=[8.0, 8.0, 8.0, 12.0, 12.0, 5.0]),
        Setting(f"nodes.{T}.hysteresis", "teleop", "输出回差", "floats", 6, 0.0, 1.0, "mm / °", tuple(AX),
                live=tm("hysteresis"), help="目标变化小于此值不下发（抑制抖动）",
                default=[0.0005, 0.0005, 0.0005, 0.005, 0.005, 0.005]),
        Setting(f"nodes.{T}.one_euro_min_cutoff", "teleop", "滤波最小截止（One Euro）", "float", 0, 0.0, 30.0, "Hz",
                live=tm("one_euro_min_cutoff"), help="越小越平滑、越滞后；0 = 关闭滤波", default=1.0),
        Setting(f"nodes.{T}.one_euro_beta", "teleop", "滤波速度系数（One Euro β）", "float", 0, 0.0, 100.0, "",
                live=tm("one_euro_beta"), help="越大快速运动时越跟手", default=5.0),
        Setting(f"nodes.{T}.joystick_speed", "teleop", "摇杆点动速度", "floats", 3, 0.0, 5.0, "mm/s", tuple(GEARS),
                live=tm("joystick_speed"), default=[0.2, 0.05, 0.01]),
        Setting(f"nodes.{T}.gripper_open_mm", "teleop", "扳机松开 → 夹爪开口", "float", 0, 0.0, 10.0, "mm",
                live=tm("gripper_open_mm"), default=10.0),
        Setting(f"nodes.{T}.gripper_closed_mm", "teleop", "扳机到底 → 夹爪开口", "float", 0, 0.0, 10.0, "mm",
                live=tm("gripper_closed_mm"), default=0.0),
        Setting(f"nodes.{T}.gripper_force_pct", "teleop", "遥操作夹持力", "int", 0, 20, 100, "%",
                live=tm("gripper_force_pct"), help="PGEA 力百分比（20–100）", default=20),
        Setting(f"nodes.{T}.gripper_speed_pct", "teleop", "遥操作夹爪速度", "int", 0, 1, 100, "%",
                live=tm("gripper_speed_pct"), default=50),
    ]
    S = "safety_supervisor"
    sv = lambda name: ((S, name),)                                 # noqa: E731
    out += [
        Setting(f"nodes.{S}.following_error_limit", "safety", "跟随误差上限", "floats", 6, 0.001, 50.0, "mm / °", tuple(AX),
                live=sv("following_error_limit"), help="连续超限 N 帧 → 急停", default=[0.1, 0.1, 0.1, 1.0, 1.0, 1.0]),
        Setting(f"nodes.{S}.following_error_ticks", "safety", "跟随误差连续帧数", "int", 0, 1, 50, "帧",
                live=sv("following_error_ticks"), default=3),
        Setting(f"nodes.{S}.heartbeat_timeout_s", "safety", "设备心跳超时", "float", 0, 0.1, 5.0, "s",
                live=sv("heartbeat_timeout_s"), default=0.5),
        Setting(f"nodes.{S}.require_xr", "safety", "遥操作必须有 PICO 心跳", "bool", live=sv("require_xr"), default=True),
        Setting(f"nodes.{S}.xr_timeout_s", "safety", "PICO 心跳超时", "float", 0, 0.1, 5.0, "s",
                live=sv("xr_timeout_s"), default=1.0),
        Setting(f"nodes.{S}.force_warn_n", "safety", "力警告阈值", "floats", 3, 0.001, 100.0, "N", tuple(F3), local=True,
                restart=("recorder",), help="只提醒不急停；录制质检的“超力”帧也用它（录制节点重启后生效）",
                default=[2.0, 2.0, 3.0]),
        Setting(f"nodes.{S}.moment_warn_nm", "safety", "力矩警告阈值", "floats", 3, 0.0001, 10.0, "N·m", tuple(M3),
                local=True, restart=("recorder",), default=[0.02, 0.02, 0.02]),
    ]
    hk_live = tuple((f"hkvl_{hw}", "lowpass_cutoff_hz") for hw in HW_SIDES)
    out += [Setting("nodes.hkvl_node.lowpass_cutoff_hz", "force", "低通截止频率（两侧）", "float", 0, 0.0, 500.0, "Hz",
                    live=hk_live, help="1 kHz 采样后的一阶低通；0 = 不滤波", default=10.0)]
    for hw in HW_SIDES:
        out.append(Setting(f"arms.{hw}.hkvl.axis_sign", "force", f"{HW_LABEL[hw]} 通道方向", "ints", 6, -1, 1, "",
                           tuple(F6), live=((f"hkvl_{hw}", "axis_sign"),), help="±1；传感器坐标 → 语义坐标（B-20 标定）",
                           default=[1] * 6, ros_kind="floats"))
    out += [
        Setting("nodes.manual.max_step", "manual", "单次点动上限", "floats", 6, 0.0001, 50.0, "mm / °", tuple(AX),
                local=True, default=[1.0, 1.0, 1.0, 10.0, 10.0, 1.0]),
        Setting("nodes.manual.default_speed", "manual", "点动默认速度", "floats", 6, 0.001, 50.0, "mm/s / °/s", tuple(AX),
                local=True, default=[0.5, 0.5, 0.5, 2.0, 2.0, 1.0]),
        Setting("nodes.manual.max_speed", "manual", "点动速度上限", "floats", 6, 0.001, 50.0, "mm/s / °/s", tuple(AX),
                local=True, default=[5.0, 5.0, 5.0, 10.0, 10.0, 5.0]),
    ]
    whole = ("mc600_node", "teleop_mapper", "recorder", "web_gateway")
    for hw in HW_SIDES:
        L = HW_LABEL[hw]
        out += [
            Setting(f"arms.{hw}.axis_map", "motion", f"{L} 物理轴号", "ints", 6, 0, 5, "", tuple(AX), restart=whole,
                    help="语义轴 → MC600 物理轴号（0–5 的排列）"),
            Setting(f"arms.{hw}.axis_sign", "motion", f"{L} 方向", "ints", 6, -1, 1, "", tuple(AX), restart=whole,
                    help="±1"),
            Setting(f"arms.{hw}.enabled_axes", "motion", f"{L} 启用轴", "bools", 6, labels=tuple(AX), restart=whole),
            Setting(f"arms.{hw}.soft_min", "motion", f"{L} 软限位下限", "floats", 6, -1000.0, 1000.0, "mm / °",
                    tuple(AX), restart=whole),
            Setting(f"arms.{hw}.soft_max", "motion", f"{L} 软限位上限", "floats", 6, -1000.0, 1000.0, "mm / °",
                    tuple(AX), restart=whole),
        ]
    mc_live = tuple((f"mc600_{hw}", "default_velocity") for hw in HW_SIDES)
    out += [
        Setting("nodes.mc600_node.default_velocity", "arm", "驱动默认速度（两侧）", "floats", 6, 0.001, 50.0,
                "mm/s / °/s", tuple(f"物理轴 {i}" for i in range(AXES)), live=mc_live,
                help="下发目标没带速度时使用（物理轴序）", default=[1.0] * 6),
        Setting("nodes.mc600_node.watchdog_s", "arm", "遥操作看门狗", "float", 0, 0.05, 2.0, "s",
                restart=("mc600_node",), help="遥操作中超过此时间没有新目标 → 缓停", default=0.2),
        Setting("nodes.pgea_node.derate_c", "gripper", "降额温度", "float", 0, 40.0, 90.0, "°C", restart=("pgea_node",),
                default=70.0),
        Setting("nodes.pgea_node.release_c", "gripper", "过热释放温度", "float", 0, 50.0, 100.0, "°C",
                restart=("pgea_node",), default=82.0),
        Setting("nodes.pgea_node.derate_force_pct", "gripper", "降额后夹持力", "int", 0, 20, 100, "%",
                restart=("pgea_node",), default=20),
        Setting("nodes.pgea_node.watchdog_s", "gripper", "夹爪看门狗", "float", 0, 0.05, 5.0, "s", restart=("pgea_node",),
                default=0.2),
        Setting("nodes.recorder.dataset_root", "recording", "数据集根目录", "str", restart=("recorder",),
                default="~/micromani_datasets"),
        Setting("nodes.recorder.fps", "recording", "录制帧率", "int", 0, 1, 120, "Hz", restart=("recorder",), default=30),
        Setting("nodes.recorder.record_force", "recording", "录制六维力", "bool", restart=("recorder",), default=True),
        Setting("nodes.recorder.video_codec", "recording", "视频编码", "choice", choices=("h264", "h264_nvenc", "libsvtav1"),
                restart=("recorder",), help="4K 显微建议 h264_nvenc（需 NVIDIA 驱动）", default="h264"),
    ]
    return out


SCHEMA: list[Setting] = _schema()
BY_KEY: dict[str, Setting] = {s.key: s for s in SCHEMA}
SNAPSHOT_RE = re.compile(r"^[\w一-鿿.-]{1,40}$")


def get_path(d: dict, key: str) -> Any:
    cur: Any = d
    for part in key.split("."):
        if not isinstance(cur, dict) or part not in cur:
            return None
        cur = cur[part]
    return cur


def set_path(d: dict, key: str, value: Any) -> None:
    parts = key.split(".")
    cur = d
    for part in parts[:-1]:
        nxt = cur.get(part)
        if not isinstance(nxt, dict):
            nxt = cur[part] = {}
        cur = nxt
    cur[parts[-1]] = value


def del_path(d: dict, key: str) -> None:
    """删除并清理空映射。"""
    parts = key.split(".")
    chain = [d]
    for part in parts[:-1]:
        nxt = chain[-1].get(part)
        if not isinstance(nxt, dict):
            return
        chain.append(nxt)
    chain[-1].pop(parts[-1], None)
    for i in range(len(parts) - 2, -1, -1):
        if not chain[i + 1]:
            chain[i].pop(parts[i], None)


def coerce(s: Setting, value: Any) -> Any:
    """按白名单类型与范围校验；返回规范化值（浮点就是 float、整数就是 int），不合法抛 ValueError。"""
    def scalar(kind: str, v: Any, where: str) -> Any:
        if kind in ("float", "floats"):
            if isinstance(v, bool):
                raise ValueError(f"{where} 须为数字")
            try:
                x = float(v)
            except (TypeError, ValueError):
                raise ValueError(f"{where} 须为数字：{v!r}") from None
            if not math.isfinite(x):
                raise ValueError(f"{where} 须为有限数")
        elif kind in ("int", "ints"):
            if isinstance(v, bool) or (isinstance(v, float) and not v.is_integer()):
                raise ValueError(f"{where} 须为整数：{v!r}")
            try:
                x = int(v)
            except (TypeError, ValueError):
                raise ValueError(f"{where} 须为整数：{v!r}") from None
        elif kind in ("bool", "bools"):
            if not isinstance(v, bool):
                raise ValueError(f"{where} 须为 true / false")
            return v
        elif kind == "str":
            if not isinstance(v, str) or not v.strip() or len(v) > 300:
                raise ValueError(f"{where} 须为非空字符串")
            return v.strip()
        elif kind == "choice":
            if v not in s.choices:
                raise ValueError(f"{where} 只能是 {'、'.join(s.choices)}")
            return v
        else:
            raise ValueError(f"未知类型 {kind}")
        if s.lo is not None and x < s.lo or s.hi is not None and x > s.hi:
            raise ValueError(f"{where} 须在 [{s.lo:g}, {s.hi:g}] {s.unit}".rstrip())
        return x

    if s.length:
        if not isinstance(value, (list, tuple)) or len(value) != s.length:
            raise ValueError(f"{s.label} 须为 {s.length} 个值")
        out = [scalar(s.kind, v, f"{s.label}·{s.labels[i] if i < len(s.labels) else i}") for i, v in enumerate(value)]
        if s.kind == "ints" and s.lo == -1 and s.hi == 1 and any(v == 0 for v in out):
            raise ValueError(f"{s.label} 只能是 ±1")
        return out
    return scalar(s.kind, value, s.label)


@dataclass
class ApplyResult:
    ok: bool
    message: str
    values: dict[str, Any] = field(default_factory=dict)        # 规范化后的新值
    live: dict[str, list[tuple[str, str]]] = field(default_factory=dict)   # 节点 → [键]（ROS 热更新）
    local: list[str] = field(default_factory=list)
    restart: list[str] = field(default_factory=list)


class SettingsStore:
    """sides.yaml（出厂值）+ overrides.yaml（网页改过的）。网关单实例使用，调用方负责串行化。"""

    def __init__(self, cfg_path: str | Path, snapshot_dir: str | Path | None = None) -> None:
        self.cfg_path = Path(cfg_path)
        self.path = overrides_path(self.cfg_path)
        self.snapshot_dir = Path(snapshot_dir) if snapshot_dir else self.path.with_name("snapshots")
        self.enabled = use_overrides(None)
        self.base = read_yaml(self.cfg_path)
        self.overrides = read_yaml(self.path) if self.enabled else {}

    # ------------------------------------------------------------ 读
    def merged(self, overrides: dict | None = None) -> dict:
        return deep_merge(self.base, self.overrides if overrides is None else overrides)

    def config(self) -> StationConfig:
        return parse(self.merged())

    def value(self, key: str, raw: dict | None = None) -> Any:
        v = get_path(raw if raw is not None else self.merged(), key)
        return BY_KEY[key].default if v is None and key in BY_KEY else v

    def describe(self) -> dict[str, Any]:
        merged = self.merged()
        items = []
        for s in SCHEMA:
            hw = s.key.split(".")[1] if s.key.startswith("arms.") else None
            if hw is not None and hw not in (self.base.get("arms") or {}):
                continue
            d = s.describe()
            d["value"] = self.value(s.key, merged)
            d["base"] = self.value(s.key, self.base)
            d["overridden"] = get_path(self.overrides, s.key) is not None
            items.append(d)
        return {"groups": [{"key": k, "label": lab, "help": h} for k, lab, h in GROUPS], "items": items,
                "snapshots": self.snapshots(), "overrides_file": str(self.path), "overrides_enabled": self.enabled}

    # ------------------------------------------------------------ 改
    def plan(self, changes: dict[str, Any]) -> ApplyResult:
        """校验（含整份配置能否通过 parse 的交叉检查），不落盘。"""
        if not changes:
            return ApplyResult(False, "没有改动")
        values: dict[str, Any] = {}
        for key, v in changes.items():
            s = BY_KEY.get(key)
            if s is None:
                return ApplyResult(False, f"不允许修改：{key}")
            try:
                values[key] = coerce(s, v)
            except ValueError as exc:
                return ApplyResult(False, str(exc))
        cand = copy_overrides(self.overrides)
        for key, v in values.items():
            set_path(cand, key, v)
        try:
            parse(self.merged(cand))
        except ConfigError as exc:
            return ApplyResult(False, f"配置不成立：{exc}")
        res = ApplyResult(True, "", values)
        for key in values:
            s = BY_KEY[key]
            for node, param in s.live:
                res.live.setdefault(node, []).append(key)
            if s.local:
                res.local.append(key)
            for n in s.restart:
                if n not in res.restart:
                    res.restart.append(n)
        return res

    def commit(self, values: dict[str, Any]) -> None:
        """写 overrides：与 sides.yaml 相同的值不记（等于恢复出厂）。"""
        if not self.enabled:
            raise RuntimeError("MICROMANI_NO_OVERRIDES=1：本次运行不读写 overrides.yaml")
        cand = copy_overrides(self.overrides)
        for key, v in values.items():
            base_v = get_path(self.base, key)
            if base_v is None and key in BY_KEY:
                base_v = BY_KEY[key].default
            if base_v is not None and _same(base_v, v):
                del_path(cand, key)
            else:
                set_path(cand, key, v)
        self._write(self.path, cand)
        self.overrides = cand

    def base_values(self, keys: list[str]) -> dict[str, Any]:
        """恢复出厂：sides.yaml 的值（没写的用节点默认）。"""
        return {k: self.value(k, self.base) for k in keys if k in BY_KEY}

    @staticmethod
    def _write(path: Path, data: dict) -> None:
        path.parent.mkdir(parents=True, exist_ok=True)
        text = ("# 网页“硬件设置”保存的参数（B-31），合并在 sides.yaml 之上；删除本文件 = 全部恢复 sides.yaml。\n"
                + yaml.safe_dump(data, allow_unicode=True, sort_keys=True, default_flow_style=None))
        fd, tmp = tempfile.mkstemp(dir=path.parent, prefix=".overrides.", suffix=".tmp")
        with os.fdopen(fd, "w", encoding="utf-8") as f:
            f.write(text)
        os.replace(tmp, path)

    # ------------------------------------------------------------ 快照
    def snapshots(self) -> list[dict[str, Any]]:
        if not self.snapshot_dir.is_dir():
            return []
        out = []
        for p in sorted(self.snapshot_dir.glob("*.yaml")):
            out.append({"name": p.stem, "mtime": p.stat().st_mtime, "keys": len(_flat_keys(read_yaml(p)))})
        return out

    def _snap(self, name: str) -> Path:
        if not SNAPSHOT_RE.match(name or ""):
            raise ValueError("快照名只能用中英文、数字、. _ -，最长 40 字")
        return self.snapshot_dir / f"{name}.yaml"

    def save_snapshot(self, name: str) -> str:
        p = self._snap(name)
        self._write(p, copy_overrides(self.overrides))
        return f"快照 {name} 已保存（{len(_flat_keys(self.overrides))} 项与出厂值不同）"

    def snapshot_changes(self, name: str) -> dict[str, Any]:
        """加载快照 = 把所有白名单参数设为“出厂值 + 快照”的结果。返回需要改的键值。"""
        p = self._snap(name)
        if not p.exists():
            raise ValueError(f"没有快照 {name}")
        target = deep_merge(self.base, read_yaml(p))
        cur = self.merged()
        return {s.key: self.value(s.key, target) for s in SCHEMA
                if get_path(target, s.key) is not None or get_path(cur, s.key) is not None
                if not _same(self.value(s.key, target), self.value(s.key, cur))}

    def delete_snapshot(self, name: str) -> None:
        p = self._snap(name)
        if not p.exists():
            raise ValueError(f"没有快照 {name}")
        p.unlink()


def copy_overrides(d: dict) -> dict:
    return deep_merge({}, d)


def _same(a: Any, b: Any) -> bool:
    if isinstance(a, (list, tuple)) and isinstance(b, (list, tuple)):
        return len(a) == len(b) and all(_same(x, y) for x, y in zip(a, b))
    if isinstance(a, bool) or isinstance(b, bool):
        return a is b
    if isinstance(a, (int, float)) and isinstance(b, (int, float)):
        return math.isclose(float(a), float(b), rel_tol=0, abs_tol=1e-12)
    return a == b


def _flat_keys(d: Any, prefix: str = "") -> list[str]:
    if not isinstance(d, dict):
        return [prefix] if prefix else []
    out: list[str] = []
    for k, v in d.items():
        out += _flat_keys(v, f"{prefix}.{k}" if prefix else str(k))
    return out
