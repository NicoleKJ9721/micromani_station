"""工作原点（B-31，对应旧平台“工作原点记录 / 恢复上个工作原点 / 相对工作原点位置”）。

每臂一个原点（语义轴 mm / deg，即记录时刻的指令位置），另存上一个原点便于撤回。
存放在 overrides.yaml 同目录的 work_origin.json（不进 git）；只是操作数据，不改任何控制参数。
"""
from __future__ import annotations

import json
import os
import tempfile
import threading
import time
from pathlib import Path
from typing import Any

AXES = 6


class OriginStore:
    def __init__(self, path: str | Path) -> None:
        self.path = Path(path)
        self._lock = threading.Lock()
        self.data: dict[str, dict[str, Any]] = {}
        try:
            raw = json.loads(self.path.read_text(encoding="utf-8"))
            if isinstance(raw, dict):
                self.data = {k: v for k, v in raw.items() if isinstance(v, dict)}
        except (OSError, ValueError):
            pass

    def get(self, hw: str) -> dict[str, Any]:
        with self._lock:
            d = self.data.get(hw) or {}
            return {"current": d.get("current"), "previous": d.get("previous"), "t": d.get("t")}

    def all(self, arms) -> dict[str, dict[str, Any]]:
        return {hw: self.get(hw) for hw in arms}

    def record(self, hw: str, position: list[float]) -> None:
        if len(position) != AXES:
            raise ValueError("原点须为 6 个语义轴值")
        with self._lock:
            d = self.data.setdefault(hw, {})
            d["previous"], d["previous_t"] = d.get("current"), d.get("t")
            d["current"], d["t"] = [round(float(v), 6) for v in position], time.time()
            self._save()

    def restore(self, hw: str) -> None:
        with self._lock:
            d = self.data.get(hw) or {}
            if not d.get("previous"):
                raise ValueError("没有上一个工作原点")
            d["current"], d["previous"] = d["previous"], d.get("current")
            d["t"], d["previous_t"] = d.get("previous_t"), d.get("t")
            self._save()

    def clear(self, hw: str) -> None:
        with self._lock:
            d = self.data.get(hw) or {}
            if d.get("current"):
                d["previous"], d["previous_t"] = d.get("current"), d.get("t")
            d["current"], d["t"] = None, None
            self.data[hw] = d
            self._save()

    def _save(self) -> None:
        self.path.parent.mkdir(parents=True, exist_ok=True)
        fd, tmp = tempfile.mkstemp(dir=self.path.parent, prefix=".work_origin.", suffix=".tmp")
        with os.fdopen(fd, "w", encoding="utf-8") as f:
            json.dump(self.data, f, ensure_ascii=False, indent=1)
        os.replace(tmp, self.path)
