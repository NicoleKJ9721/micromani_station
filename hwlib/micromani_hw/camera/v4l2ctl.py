"""UVC 相机控件（曝光、增益、白平衡……）：经 v4l2-ctl 读写（B-31，对应旧平台 CameraCard“曝光 / 增益”）。

用 v4l2-ctl 而不是 OpenCV 的 CAP_PROP_*：控件名、范围、菜单、inactive 标志都能原样拿到，且相机在采集中
也能改（V4L2 允许另一个进程设控件）。保存的值存在 overrides.yaml 同目录的 camera_controls.json，
camera_node 打开相机后按保存顺序重新下发（先 auto_exposure 这类开关，再 exposure_time_absolute）。
"""
from __future__ import annotations

import json
import os
import re
import subprocess
import tempfile
import threading
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Callable

Runner = Callable[[list[str], float], tuple[int, str, str]]

LINE = re.compile(r"^\s*(\w+)\s+0x([0-9a-fA-F]+)\s+\((\w+)\)\s*:\s*(.*)$")
MENU = re.compile(r"^\s*(-?\d+):\s*(.+?)\s*$")
KV = re.compile(r"(\w+)=(-?\w+)")
FLAGS = re.compile(r"flags=([\w-]+(?:\s*,\s*[\w-]+)*)")     # R-07：“flags=read-only, inactive”整段取出
# 先下发“开关 / 模式”类控件，再下发依赖它们的数值控件
FIRST = ("auto_exposure", "exposure_auto", "white_balance_automatic", "white_balance_temperature_auto",
         "focus_automatic_continuous", "focus_auto", "exposure_dynamic_framerate")


def _run(cmd: list[str], timeout: float) -> tuple[int, str, str]:
    p = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout, check=False)
    return p.returncode, p.stdout, p.stderr


def device_path(device: str) -> str:
    return f"/dev/video{device}" if device.isdigit() else device


@dataclass
class Control:
    name: str
    type: str                                   # int | bool | menu | intmenu | button | int64 | ...
    min: int | None = None
    max: int | None = None
    step: int | None = None
    default: int | None = None
    value: int | None = None
    inactive: bool = False
    read_only: bool = False
    menu: dict[int, str] = field(default_factory=dict)

    def as_dict(self) -> dict[str, Any]:
        return {"name": self.name, "type": self.type, "min": self.min, "max": self.max, "step": self.step,
                "default": self.default, "value": self.value, "inactive": self.inactive, "read_only": self.read_only,
                "menu": [{"value": k, "label": v} for k, v in sorted(self.menu.items())]}


def parse_controls(text: str) -> list[Control]:
    out: list[Control] = []
    for line in text.splitlines():
        m = LINE.match(line)
        if m:
            name, _cid, typ, rest = m.groups()
            kv = dict(KV.findall(rest))
            fm = FLAGS.search(rest)
            flags = {f.strip() for f in fm.group(1).split(",")} if fm else set()
            num = lambda k: int(kv[k]) if k in kv and re.fullmatch(r"-?\d+", kv[k]) else None   # noqa: E731
            c = Control(name, typ, num("min"), num("max"), num("step"), num("default"), num("value"),
                        "inactive" in flags, "read-only" in flags)
            if typ == "bool":
                c.min, c.max, c.step = 0, 1, 1
            out.append(c)
            continue
        mm = MENU.match(line)
        if mm and out and out[-1].type in ("menu", "intmenu"):
            out[-1].menu[int(mm.group(1))] = mm.group(2)
    return [c for c in out if c.type in ("int", "bool", "menu", "intmenu", "int64")]


def list_controls(device: str, run: Runner = _run) -> list[Control]:
    code, out, err = run(["v4l2-ctl", "-d", device_path(device), "--list-ctrls-menus"], 3.0)
    if code != 0:
        raise RuntimeError((err or out).strip() or f"v4l2-ctl 退出码 {code}")
    return parse_controls(out)


def ordered(values: dict[str, int]) -> list[tuple[str, int]]:
    return sorted(values.items(), key=lambda kv: (0 if kv[0] in FIRST else 1, FIRST.index(kv[0]) if kv[0] in FIRST else 0))


def set_controls(device: str, values: dict[str, int], run: Runner = _run) -> list[str]:
    """逐个下发（顺序：开关类在前）；返回失败信息列表（空 = 全部成功）。"""
    errors = []
    for name, v in ordered(values):
        code, out, err = run(["v4l2-ctl", "-d", device_path(device), "-c", f"{name}={int(v)}"], 3.0)
        if code != 0:
            errors.append(f"{name}={v}：{(err or out).strip() or code}")
    return errors


class CameraControlStore:
    """camera_controls.json：{相机键: {控件名: 值}}（插入顺序即下发顺序）。"""

    def __init__(self, path: str | Path) -> None:
        self.path = Path(path)
        self._lock = threading.Lock()
        try:
            raw = json.loads(self.path.read_text(encoding="utf-8"))
            self.data: dict[str, dict[str, int]] = {k: dict(v) for k, v in raw.items() if isinstance(v, dict)}
        except (OSError, ValueError):
            self.data = {}

    def get(self, key: str) -> dict[str, int]:
        with self._lock:
            return dict(self.data.get(key, {}))

    def update(self, key: str, values: dict[str, int]) -> None:
        with self._lock:
            d = self.data.setdefault(key, {})
            for k, v in values.items():
                d.pop(k, None)
                d[k] = int(v)
            self._save()

    def clear(self, key: str) -> None:
        with self._lock:
            self.data.pop(key, None)
            self._save()

    def _save(self) -> None:
        self.path.parent.mkdir(parents=True, exist_ok=True)
        fd, tmp = tempfile.mkstemp(dir=self.path.parent, prefix=".camera_controls.", suffix=".tmp")
        with os.fdopen(fd, "w", encoding="utf-8") as f:
            json.dump(self.data, f, ensure_ascii=False, indent=1)
        os.replace(tmp, self.path)


class CameraControls:
    """网关用：按相机键读写控件并持久化。devices：相机键 → 设备（sides.yaml cameras.*.device）。"""

    def __init__(self, store: CameraControlStore, devices: dict[str, str], run: Runner = _run) -> None:
        self.store, self.devices, self.run = store, devices, run

    def _device(self, key: str) -> str:
        dev = self.devices.get(key, "")
        if not dev:
            raise LookupError(f"相机 {key} 未接入")
        if dev == "sim":
            raise LookupError(f"相机 {key} 是合成画面，没有控件")
        return dev

    def describe(self, key: str) -> dict[str, Any]:
        dev = self._device(key)
        return {"key": key, "device": dev, "controls": [c.as_dict() for c in list_controls(dev, self.run)],
                "saved": self.store.get(key)}

    def apply(self, key: str, values: dict[str, int], save: bool = True) -> tuple[list[str], dict[str, Any]]:
        dev = self._device(key)
        known = {c.name: c for c in list_controls(dev, self.run)}
        errors: list[str] = []
        good: dict[str, int] = {}
        for name, v in values.items():
            c = known.get(name)
            if c is None:
                errors.append(f"{name}：没有这个控件")
            elif c.min is not None and c.max is not None and not c.min <= int(v) <= c.max:
                errors.append(f"{name}={v}：须在 [{c.min}, {c.max}]")
            elif c.menu and int(v) not in c.menu:
                errors.append(f"{name}={v}：不在菜单 {sorted(c.menu)} 里")
            else:
                good[name] = int(v)
        errors += set_controls(dev, good, self.run)
        failed = {e.split("=")[0].split("：")[0] for e in errors}
        if save:
            self.store.update(key, {k: v for k, v in good.items() if k not in failed})
        return errors, self.describe(key)

    def reset(self, key: str) -> tuple[list[str], dict[str, Any]]:
        dev = self._device(key)
        # R-07：只读控件写不进去；inactive 的数值控件受自动开关控制（自动曝光开着时写曝光会报错），一并跳过
        defaults = {c.name: c.default for c in list_controls(dev, self.run)
                    if c.default is not None and not c.read_only and not c.inactive}
        errors = set_controls(dev, defaults, self.run)
        self.store.clear(key)
        return errors, self.describe(key)
