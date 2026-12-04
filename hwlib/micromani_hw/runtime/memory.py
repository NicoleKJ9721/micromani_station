"""动作记忆与回放（B-31，对应旧平台 ManualControlPanel“动作记忆与回放”）。

记录网页端下发成功的手动动作，一律存成**绝对**目标（点动记成点动后的目标位置），回放时逐条经同一套
规划与门控执行（只在 ARMED、越软限位拒绝、驱动再查一次），每条等到位（或超时）再下一条；任何一条被拒
或超时即中止。存放在 overrides.yaml 同目录的 action_memory.json（不进 git）。

步骤格式：
  {"op": "goto",     "hw": "hw_left", "axis": 2, "target": 1.25, "speed": 0.5}
  {"op": "move_all", "hw": "hw_left", "targets": [x, y, z, r, p, yaw|None…], "speed_scale": 0.5}
  {"op": "home",     "hw": "hw_left", "axes": 4}
  {"op": "gripper",  "hw": "hw_left", "opening_mm": 3.0, "force_pct": 30, "speed_pct": 50}
"""
from __future__ import annotations

import json
import os
import tempfile
import threading
import time
from pathlib import Path
from typing import Any

OPS = ("goto", "move_all", "home", "gripper")


class MemoryStore:
    def __init__(self, path: str | Path) -> None:
        self.path = Path(path)
        self._lock = threading.Lock()
        try:
            raw = json.loads(self.path.read_text(encoding="utf-8"))
            self.items: list[dict[str, Any]] = [m for m in raw if isinstance(m, dict) and "steps" in m]
        except (OSError, ValueError, TypeError):
            self.items = []
        self.recording: dict[str, Any] | None = None

    # ------------------------------------------------------------ 记录
    def start(self, name: str) -> None:
        name = name.strip()
        if not name or len(name) > 60:
            raise ValueError("名称须为 1–60 字")
        with self._lock:
            if self.recording is not None:
                raise ValueError(f"正在记录“{self.recording['name']}”")
            self.recording = {"name": name, "steps": [], "t0": time.time()}

    def add(self, step: dict[str, Any]) -> bool:
        if step.get("op") not in OPS:
            raise ValueError(f"未知动作 {step.get('op')}")
        with self._lock:
            if self.recording is None:
                return False
            self.recording["steps"].append(dict(step))
            return True

    def stop(self, save: bool = True) -> dict[str, Any] | None:
        with self._lock:
            rec, self.recording = self.recording, None
            if rec is None:
                raise ValueError("没有在记录")
            if not save or not rec["steps"]:
                return None
            item = {"id": max((m["id"] for m in self.items), default=0) + 1, "name": rec["name"],
                    "created": time.time(), "steps": rec["steps"]}
            self.items.append(item)
            self._save()
            return item

    # ------------------------------------------------------------ 查 / 删
    def get(self, mid: int) -> dict[str, Any]:
        with self._lock:
            for m in self.items:
                if m["id"] == mid:
                    return json.loads(json.dumps(m))
        raise KeyError(mid)

    def delete(self, mid: int) -> None:
        with self._lock:
            n = len(self.items)
            self.items = [m for m in self.items if m["id"] != mid]
            if len(self.items) == n:
                raise KeyError(mid)
            self._save()

    def describe(self) -> dict[str, Any]:
        with self._lock:
            rec = None if self.recording is None else {"name": self.recording["name"],
                                                       "steps": len(self.recording["steps"])}
            return {"memories": [{"id": m["id"], "name": m["name"], "created": m["created"], "steps": len(m["steps"]),
                                  "arms": sorted({s["hw"] for s in m["steps"]})} for m in self.items],
                    "recording": rec}

    def _save(self) -> None:
        self.path.parent.mkdir(parents=True, exist_ok=True)
        fd, tmp = tempfile.mkstemp(dir=self.path.parent, prefix=".action_memory.", suffix=".tmp")
        with os.fdopen(fd, "w", encoding="utf-8") as f:
            json.dump(self.items, f, ensure_ascii=False, indent=1)
        os.replace(tmp, self.path)


class Replay:
    """一次回放的状态（网关后台线程推进）。"""

    def __init__(self, memory: dict[str, Any]) -> None:
        self.memory = memory
        self.index = 0
        self.state = "running"                  # running | paused | done | stopped | aborted
        self.message = ""
        self.stop_req = threading.Event()
        self.resume = threading.Event()
        self.resume.set()
        self.t0 = time.time()

    def describe(self) -> dict[str, Any]:
        return {"id": self.memory["id"], "name": self.memory["name"], "index": self.index,
                "total": len(self.memory["steps"]), "state": self.state, "message": self.message}
