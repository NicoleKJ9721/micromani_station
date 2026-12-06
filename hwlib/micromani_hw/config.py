"""读取并校验 config/sides.yaml，生成各节点的 ROS 参数。

左右映射、轴映射、软限位只在 sides.yaml 定义一次（docs/坐标与轴序契约.md §2）；
launch 文件和以后的 recorder / gateway 都通过这里取值，不各自硬编码。

网页“硬件设置”改过的参数存在同目录的 overrides.yaml（不进 git），load() 时深度合并在 sides.yaml 之上
（B-31）；环境变量 MICROMANI_NO_OVERRIDES=1 时忽略，MICROMANI_OVERRIDES=<文件> 改位置（测试用）。
"""
from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import copy
import math
import os

import yaml

HW_SIDES = ("hw_left", "hw_right")
OPERATOR_SIDES = ("left", "right")
AXES = 6
CONTRACT = "appstation.dual_arm.operator_sides.v2"


class ConfigError(ValueError):
    pass


@dataclass
class PortConfig:
    port: str
    baud: int = 115200
    codec: str = "auto"
    slave: int = 1


@dataclass
class ArmConfig:
    hw_side: str
    mc600: PortConfig
    pgea: PortConfig | None
    axis_map: list[int]
    axis_sign: list[float]
    enabled_axes: list[bool]
    soft_min: list[float]
    soft_max: list[float]
    hkvl: PortConfig | None = None          # 六维力传感器（HKVL-36A，1 Mbps 主动上传）
    force_axis_sign: list[float] = field(default_factory=lambda: [1.0] * AXES)   # 传感器 → 语义方向（待标定 B-20）


CAMERA_KEYS = ("microscope", "global", "wrist_left", "wrist_right")       # 与旧平台 observation.images.* 一致


@dataclass
class StationConfig:
    operator_to_hw: dict[str, str]
    arms: dict[str, ArmConfig]
    nodes: dict[str, dict[str, Any]] = field(default_factory=dict)
    cameras: dict[str, Any] = field(default_factory=dict)          # key → micromani_hw.camera.source.CameraConfig

    def recorded_cameras(self) -> list[Any]:
        """进数据集的相机：已接入（device 非空）且 record 为真，顺序固定为 CAMERA_KEYS。"""
        return [self.cameras[k] for k in CAMERA_KEYS if k in self.cameras and self.cameras[k].connected
                and self.cameras[k].record]

    # -------------------------------------------------------------- 各节点参数
    def mc600_params(self, hw: str) -> dict[str, Any]:
        a = self.arms[hw]
        return {"side": hw, "port": a.mc600.port, "baud": a.mc600.baud, "codec": a.mc600.codec,
                **self.nodes.get("mc600_node", {})}

    def pgea_params(self, hw: str) -> dict[str, Any]:
        a = self.arms[hw]
        if a.pgea is None:
            raise ConfigError(f"{hw} 没有配置夹爪")
        return {"side": hw, "port": a.pgea.port, "baud": a.pgea.baud, "slave": a.pgea.slave,
                **self.nodes.get("pgea_node", {})}

    def hkvl_params(self, hw: str) -> dict[str, Any]:
        a = self.arms[hw]
        if a.hkvl is None:
            raise ConfigError(f"{hw} 没有配置六维力传感器")
        return {"side": hw, "port": a.hkvl.port, "baud": a.hkvl.baud, "axis_sign": a.force_axis_sign,
                **self.nodes.get("hkvl_node", {})}

    def safety_params(self) -> dict[str, Any]:
        arms = list(self.arms)
        grippers = [hw for hw, a in self.arms.items() if a.pgea is not None]
        return {"arms": arms, "grippers": grippers or [""], **self.nodes.get("safety_supervisor", {})}

    def teleop_params(self) -> dict[str, Any]:
        p: dict[str, Any] = {}
        for op in OPERATOR_SIDES:
            hw = self.operator_to_hw.get(op, "")
            p[f"{op}_hand_arm"] = hw
            if hw:
                a = self.arms[hw]
                p.update({f"{op}_axis_map": a.axis_map, f"{op}_axis_sign": a.axis_sign,
                          f"{op}_enabled_axes": a.enabled_axes, f"{op}_soft_min": a.soft_min,
                          f"{op}_soft_max": a.soft_max})
        p.update(self.nodes.get("teleop_mapper", {}))
        return p


def _vec(raw: dict, key: str, hw: str, cast) -> list:
    v = raw.get(key)
    if not isinstance(v, list) or len(v) != AXES:
        raise ConfigError(f"{hw}.{key} 必须是长度 {AXES} 的列表")
    try:
        return [cast(x) for x in v]
    except (TypeError, ValueError) as exc:
        raise ConfigError(f"{hw}.{key} 含非法值：{exc}") from exc


def _port(raw: Any, where: str) -> PortConfig:
    if not isinstance(raw, dict) or not raw.get("port"):
        raise ConfigError(f"{where} 缺少 port")
    return PortConfig(port=str(raw["port"]), baud=int(raw.get("baud", 115200)), codec=str(raw.get("codec", "auto")),
                      slave=int(raw.get("slave", 1)))


def parse(data: dict) -> StationConfig:
    if not isinstance(data, dict):
        raise ConfigError("顶层必须是映射")
    if data.get("contract") != CONTRACT:
        raise ConfigError(f"contract 必须是 {CONTRACT}（录制契约不一致会污染数据集）")
    arms_raw = data.get("arms") or {}
    if not arms_raw or not set(arms_raw) <= set(HW_SIDES):
        raise ConfigError(f"arms 只能包含 {HW_SIDES}，且至少一侧")
    arms: dict[str, ArmConfig] = {}
    for hw in HW_SIDES:
        if hw not in arms_raw:
            continue
        r = arms_raw[hw] or {}
        axis_map = _vec(r, "axis_map", hw, int)
        if sorted(axis_map) != list(range(AXES)):
            raise ConfigError(f"{hw}.axis_map 必须是 0–5 的排列：{axis_map}")
        sign = _vec(r, "axis_sign", hw, float)
        if any(s not in (1.0, -1.0) for s in sign):
            raise ConfigError(f"{hw}.axis_sign 只能是 ±1：{sign}")
        lo, hi = _vec(r, "soft_min", hw, float), _vec(r, "soft_max", hw, float)
        bad = [i for i in range(AXES) if not lo[i] < hi[i]]
        if bad:
            raise ConfigError(f"{hw} 软限位 min 必须小于 max（轴 {bad}）")
        hk = r.get("hkvl")
        fsign = [1.0] * AXES
        if hk:
            fsign = _vec(hk, "axis_sign", f"{hw}.hkvl", float) if "axis_sign" in hk else fsign
            if any(x not in (1.0, -1.0) for x in fsign):
                raise ConfigError(f"{hw}.hkvl.axis_sign 只能是 ±1：{fsign}")
            hk = {"baud": 1_000_000, **hk}
        arms[hw] = ArmConfig(hw, _port(r.get("mc600"), f"{hw}.mc600"),
                             _port(r["pgea"], f"{hw}.pgea") if r.get("pgea") else None,
                             axis_map, sign, _vec(r, "enabled_axes", hw, bool), lo, hi,
                             _port(hk, f"{hw}.hkvl") if hk else None, fsign)
    # R-09：全站串口查重（6 路：两臂 × mc600 / pgea / hkvl）；两个节点抢同一个串口只会互相打断
    seen: dict[str, str] = {}
    for hw, a in arms.items():
        for kind, pc in (("mc600", a.mc600), ("pgea", a.pgea), ("hkvl", a.hkvl)):
            if pc is None:
                continue
            where = f"{hw}.{kind}"
            if pc.port in seen:
                raise ConfigError(f"串口 {pc.port} 重复：{seen[pc.port]} 与 {where}")
            seen[pc.port] = where
    op = data.get("operator_to_hw") or {}
    if not set(op) <= set(OPERATOR_SIDES):
        raise ConfigError("operator_to_hw 只能有 left / right")
    used = [hw for hw in op.values() if hw]
    if len(used) != len(set(used)):
        raise ConfigError("两只手不能映射到同一只臂")
    for o, hw in op.items():
        if hw and hw not in arms:
            raise ConfigError(f"operator_to_hw.{o} = {hw}，但 arms 里没有这一侧")
    nodes = data.get("nodes") or {}
    if not isinstance(nodes, dict):
        raise ConfigError("nodes 必须是映射")
    tm = nodes.get("teleop_mapper") or {}
    for key in ("left_frame", "right_frame"):
        if key in tm:
            _check_rotation(tm[key], f"nodes.teleop_mapper.{key}")
    return StationConfig({o: op.get(o, "") or "" for o in OPERATOR_SIDES}, arms, nodes, _cameras(data.get("cameras")))


def _check_rotation(raw: Any, where: str, tol: float = 1e-3) -> None:
    """R-09：left_frame / right_frame 同时作用于平移和旋转向量，必须是真旋转 R ∈ SO(3)（RᵀR = I，det R = +1）。
    旋转向量是轴向量：镜像阵（det = −1）作用到它上面要多乘 det，单轴反向写进 frame 会让三轴旋转全部反号；
    单轴反向请写在 arms.*.axis_sign。"""
    try:
        m = [float(x) for x in raw]
    except (TypeError, ValueError):
        raise ConfigError(f"{where} 须为 9 个数（行优先 3×3）") from None
    if len(m) != 9 or not all(math.isfinite(x) for x in m):
        raise ConfigError(f"{where} 须为 9 个有限数（行优先 3×3）：{raw}")
    r = [m[0:3], m[3:6], m[6:9]]
    for i in range(3):
        for j in range(3):
            dot = sum(r[k][i] * r[k][j] for k in range(3))
            if abs(dot - (1.0 if i == j else 0.0)) > tol:
                raise ConfigError(f"{where} 不是正交阵（RᵀR ≠ I）：{raw}")
    det = (r[0][0] * (r[1][1] * r[2][2] - r[1][2] * r[2][1]) - r[0][1] * (r[1][0] * r[2][2] - r[1][2] * r[2][0])
           + r[0][2] * (r[1][0] * r[2][1] - r[1][1] * r[2][0]))
    if abs(det - 1.0) > tol:
        raise ConfigError(f"{where} 行列式为 {det:+.3f}，须为 +1（镜像阵会让旋转反号；单轴反向请用 axis_sign）")


def _cameras(raw: Any) -> dict[str, Any]:
    from micromani_hw.camera.source import CameraConfig      # noqa: PLC0415
    if raw is None:
        return {}
    if not isinstance(raw, dict) or not set(raw) <= set(CAMERA_KEYS):
        raise ConfigError(f"cameras 只能包含 {CAMERA_KEYS}")
    out = {}
    for k in CAMERA_KEYS:
        if k not in raw:
            continue
        r = raw[k] or {}
        try:
            c = CameraConfig(key=k, device=str(r.get("device", "") or ""), width=int(r["width"]), height=int(r["height"]),
                             fps=float(r.get("fps", 30.0)), fourcc=str(r.get("fourcc", "MJPG") or ""),
                             record=bool(r.get("record", True)), ring_slots=int(r.get("ring_slots", 0)))
        except (KeyError, TypeError, ValueError) as exc:
            raise ConfigError(f"cameras.{k} 配置有误：{exc}") from exc
        if c.width <= 0 or c.height <= 0 or c.fps <= 0:
            raise ConfigError(f"cameras.{k} 尺寸 / 帧率必须为正")
        out[k] = c
    return out


OVERRIDES_NAME = "overrides.yaml"


def overrides_path(path: str | Path) -> Path:
    """默认与 sides.yaml 同目录；环境变量 MICROMANI_OVERRIDES 可指定别处（测试用临时目录）。"""
    env = os.environ.get("MICROMANI_OVERRIDES", "")
    return Path(env).expanduser() if env else Path(path).with_name(OVERRIDES_NAME)


def deep_merge(base: Any, over: Any) -> Any:
    """映射逐键合并；其余（含列表）整体替换。不改动输入。"""
    if isinstance(base, dict) and isinstance(over, dict):
        out = copy.deepcopy(base)
        for k, v in over.items():
            out[k] = deep_merge(base[k], v) if k in base else copy.deepcopy(v)
        return out
    return copy.deepcopy(over)


def read_yaml(path: str | Path) -> dict:
    p = Path(path)
    if not p.exists():
        return {}
    with open(p, encoding="utf-8") as f:
        data = yaml.safe_load(f)
    return data if isinstance(data, dict) else {}


def use_overrides(overrides: bool | None) -> bool:
    return overrides if overrides is not None else os.environ.get("MICROMANI_NO_OVERRIDES", "") not in ("1", "true")


def load_raw(path: str | Path, overrides: bool | None = None) -> dict:
    base = read_yaml(path)
    if not base:
        raise ConfigError(f"配置文件为空或不存在：{path}")
    return deep_merge(base, read_yaml(overrides_path(path))) if use_overrides(overrides) else base


def load(path: str | Path, overrides: bool | None = None) -> StationConfig:
    return parse(load_raw(path, overrides))
