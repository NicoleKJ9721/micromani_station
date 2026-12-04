"""数据集契约：与旧平台 appstation.dual_arm.operator_sides.v2 完全一致（特征名、维度、侧序、单位）。

来源：旧平台 backend/core/data_contract.py、backend/services/dataset_recorder.py（STATE/PULSE/FORCE 名称、_native_features）。
只改“新硬件导致的数值语义”，写进 meta/appstation_info.json（需求与设计决策 #8）：
  - observation.pulses 为 MC600 指令脉冲（语义轴 = axis_sign × 物理轴[axis_map]）；
  - observation.gripper_current_raw 为 PGEA 电流寄存器原值；
  - 夹爪开口 0–10 mm（PGEA-2-10）。
"""
from __future__ import annotations

import math
from copy import deepcopy
from typing import Any, Sequence

DATA_CONTRACT_VERSION = "appstation.dual_arm.operator_sides.v2"
RECORDING_FORMAT_VERSION = "appstation.recording.gripper_current.v1"
CODEBASE_VERSION = "v3.0"
ROBOT_TYPE = "dual_arm_micro_assembly"
OPERATOR_SIDES = ("left", "right")          # 数据集侧序：操作者左在前

_AXES = ("x", "y", "z", "roll", "pitch", "yaw")
_UNITS = ("um", "um", "um", "mdeg", "mdeg", "mdeg")
STATE_FEATURE_NAMES: tuple[str, ...] = tuple(
    [f"{s}_{a}_{u}" for s in OPERATOR_SIDES for a, u in [*zip(_AXES, _UNITS), ("gripper_gap", "mm")]])
PULSE_FEATURE_NAMES: tuple[str, ...] = tuple(f"{s}_{a}_pulse" for s in OPERATOR_SIDES for a in _AXES)
FORCE_FEATURE_NAMES: tuple[str, ...] = ("fx", "fy", "fz", "mx", "my", "mz")
GRIPPER_CURRENT_FEATURE_NAMES: tuple[str, ...] = ("operator_left.gcu_raw", "operator_right.gcu_raw")      # 名称沿用旧平台
GRIPPER_CURRENT_VALID_FEATURE_NAMES: tuple[str, ...] = ("operator_left.gcu_valid", "operator_right.gcu_valid")

CAMERA_FEATURE_KEYS = {
    "global": "observation.images.global",
    "wrist_left": "observation.images.wrist_left",
    "wrist_right": "observation.images.wrist_right",
    "microscope": "observation.images.microscope",
}
CAMERA_CAPTURE_SIZES = {"global": (640, 480), "wrist_left": (640, 480), "wrist_right": (640, 480),
                        "microscope": (3840, 2160)}          # (宽, 高)

DATASET_CONTRACT_METADATA: dict[str, Any] = {
    "version": DATA_CONTRACT_VERSION,
    "sideOrder": "operator_left_then_operator_right",
    "hardwareSideForDatasetSide": {"left": "right", "right": "left"},
    "stateOrder": [f"operator_{s}.{a}_{u}" for s in OPERATOR_SIDES for a, u in [*zip(_AXES, _UNITS), ("gripper_gap", "mm")]],
    "actionOrder": [f"operator_{s}.{a}_{u}" for s in OPERATOR_SIDES for a, u in [*zip(_AXES, _UNITS), ("gripper_gap", "mm")]],
    "pulsesOrder": [f"operator_{s}.{a}_pulse" for s in OPERATOR_SIDES for a in _AXES],
    "forceOrder": ["operator_left", "operator_right"],
    "forceSideSemantics": "observation.force_left/right use dataset operator side names",
    "units": {"translation": "um", "rotation": "mdeg", "gripper": "mm", "force": "SI"},
}
RECORDING_FORMAT_METADATA: dict[str, Any] = {
    "version": RECORDING_FORMAT_VERSION,
    "baseDataContract": DATA_CONTRACT_VERSION,
    "extraFeatures": {
        "observation.gripper_current_raw": {
            "order": ["operator_left", "operator_right"],
            "unit": "pgea_current_register_raw",
            "meaning": "PGEA 电流寄存器原值（0x0204），未换算为牛顿；对应侧无有效读数时为 0",
        },
        "observation.gripper_current_valid": {
            "order": ["operator_left", "operator_right"],
            "meaning": "1 表示该帧对齐到的读数有效，0 表示无读数、读数无效或该侧未参与",
        },
    },
    "sidecars": {
        "encoder_raw/episode_XXXXXX.parquet": "每条 ArmState 一行：编码器原始计数、编码器位置、指令位置、跟随误差（硬件侧物理轴序）",
        "gripper_raw/episode_XXXXXX.parquet": "每条 GripperState 一行：位置千分比、开口、电流、温度、夹持状态（硬件侧）",
    },
}


def features(cameras: Sequence[Any] = (), use_videos: bool = True) -> dict[str, Any]:
    """LeRobotDataset.create 的 features（与旧平台 _native_features 相同；shape 用列表以便 JSON 传输）。"""
    f: dict[str, Any] = {
        "observation.state": {"dtype": "float32", "shape": [14], "names": list(STATE_FEATURE_NAMES)},
        "observation.pulses": {"dtype": "float32", "shape": [12], "names": list(PULSE_FEATURE_NAMES)},
        "observation.force_left": {"dtype": "float32", "shape": [6], "names": list(FORCE_FEATURE_NAMES)},
        "observation.force_right": {"dtype": "float32", "shape": [6], "names": list(FORCE_FEATURE_NAMES)},
        "action": {"dtype": "float32", "shape": [14], "names": list(STATE_FEATURE_NAMES)},
        "observation.gripper_current_raw": {"dtype": "float32", "shape": [2], "names": list(GRIPPER_CURRENT_FEATURE_NAMES)},
        "observation.gripper_current_valid": {"dtype": "float32", "shape": [2],
                                              "names": list(GRIPPER_CURRENT_VALID_FEATURE_NAMES)},
    }
    for cam in cameras:                       # "global" 用旧平台默认尺寸；(key, 宽, 高) 用相机配置的尺寸
        cam, w, h = (cam, *CAMERA_CAPTURE_SIZES[cam]) if isinstance(cam, str) else cam
        f[CAMERA_FEATURE_KEYS[cam]] = {"dtype": "video" if use_videos else "image", "shape": [h, w, 3],
                                       "names": ["height", "width", "channels"]}
    return f


def contract_metadata() -> dict[str, Any]:
    return deepcopy(DATASET_CONTRACT_METADATA)


def recording_format_metadata() -> dict[str, Any]:
    return deepcopy(RECORDING_FORMAT_METADATA)


# ------------------------------------------------------------------ 数值换算
def _finite(v: float | None) -> float:
    return float(v) if v is not None and math.isfinite(v) else 0.0


def semantic(phys: Sequence[float] | None, axis_map: Sequence[int], axis_sign: Sequence[float]) -> list[float]:
    """物理轴序 → 语义轴序（X Y Z Roll Pitch Yaw）：语义[i] = axis_sign[i] × 物理[axis_map[i]]；缺失 / NaN 记 0。"""
    if phys is None:
        return [0.0] * 6
    return [_finite(phys[axis_map[i]]) * axis_sign[i] for i in range(6)]


def to_dataset_units(sem: Sequence[float]) -> list[float]:
    """控制器单位（mm、deg）→ 数据集单位（µm、mdeg）。"""
    return [v * 1000.0 for v in sem]


def side_motion(phys: Sequence[float] | None, axis_map: Sequence[int], axis_sign: Sequence[float]) -> list[float]:
    return to_dataset_units(semantic(phys, axis_map, axis_sign))
