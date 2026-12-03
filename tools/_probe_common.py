"""探底脚本公用：计时统计、报告输出、安全确认。"""
from __future__ import annotations

import datetime as _dt
import json
import statistics
import sys
import time
from pathlib import Path
from typing import Any, Callable

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "hwlib"))


def bench(fn: Callable[[], Any], n: int) -> dict[str, float]:
    """重复调用 fn n 次，返回耗时统计（毫秒）与可达频率。失败次数单独计数。"""
    times: list[float] = []
    failures = 0
    for _ in range(n):
        t0 = time.perf_counter()
        try:
            fn()
        except Exception:  # noqa: BLE001 —— 探底时只统计，不中断
            failures += 1
            continue
        times.append((time.perf_counter() - t0) * 1000.0)
    if not times:
        return {"n": n, "failures": failures}
    times.sort()
    mean = statistics.fmean(times)
    return {
        "n": n,
        "failures": failures,
        "mean_ms": round(mean, 3),
        "p50_ms": round(times[len(times) // 2], 3),
        "p95_ms": round(times[min(len(times) - 1, int(len(times) * 0.95))], 3),
        "max_ms": round(times[-1], 3),
        "max_rate_hz": round(1000.0 / mean, 1),
    }


def confirm(message: str, assume_yes: bool) -> bool:
    if assume_yes:
        return True
    print(message)
    return input("输入 yes 继续：").strip().lower() == "yes"


class Report:
    def __init__(self, kind: str, out: str | None) -> None:
        stamp = _dt.datetime.now().strftime("%Y%m%d_%H%M%S")
        self.path = Path(out) if out else Path("reports") / f"{kind}_{stamp}.json"
        self.data: dict[str, Any] = {"kind": kind, "started": stamp, "verdicts": {}}

    def section(self, name: str, value: Any) -> None:
        self.data[name] = value
        print(f"\n== {name} ==")
        print(json.dumps(value, ensure_ascii=False, indent=2, default=str)[:4000])

    def verdict(self, key: str, value: str) -> None:
        self.data["verdicts"][key] = value
        print(f"[结论] {key}: {value}")

    def save(self) -> Path:
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.path.write_text(json.dumps(self.data, ensure_ascii=False, indent=2, default=str), encoding="utf-8")
        print(f"\n报告已写入 {self.path}")
        return self.path
