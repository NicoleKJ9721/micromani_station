"""数据集的 episode 清单 meta/episodes.jsonl（沿用旧平台格式：每行一条 episode 记录，含质检、状态、软删除标记）。

写入进程保存 episode 时追加，网关修改状态 / 名称 / 软删除时改写；两边都经 meta/.episodes.lock 的 flock 互斥，
写法为“临时文件 + os.replace”，任何时刻读到的都是完整文件。
LeRobot v3 本身不读这个文件（v3 的 episode 元数据在 meta/episodes/*.parquet），训练前按 status 过滤用。
"""
from __future__ import annotations

import contextlib
import fcntl
import json
import os
import tempfile
from pathlib import Path
from typing import Any, Callable, Iterator

NAME = "episodes.jsonl"


def path_of(dataset_dir: str | Path) -> Path:
    return Path(dataset_dir) / "meta" / NAME


@contextlib.contextmanager
def locked(dataset_dir: str | Path) -> Iterator[None]:
    meta = Path(dataset_dir) / "meta"
    meta.mkdir(parents=True, exist_ok=True)
    with open(meta / ".episodes.lock", "a+") as f:
        fcntl.flock(f, fcntl.LOCK_EX)
        try:
            yield
        finally:
            fcntl.flock(f, fcntl.LOCK_UN)


def _read(p: Path) -> list[dict[str, Any]]:
    if not p.exists():
        return []
    out = []
    for line in p.read_text(encoding="utf-8").splitlines():
        try:
            item = json.loads(line)
        except ValueError:
            continue
        if isinstance(item, dict):
            out.append(item)
    return out


def write_json_atomic(p: str | Path, data: Any) -> None:
    """临时文件 + os.replace：读者任何时刻都只看到完整的旧文件或新文件（R-06：appstation_info.json）。"""
    p = Path(p)
    p.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp = tempfile.mkstemp(dir=p.parent, prefix=f".{p.name}.", suffix=".tmp")
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as f:
            json.dump(data, f, ensure_ascii=False, indent=2)
        os.replace(tmp, p)
    except BaseException:
        Path(tmp).unlink(missing_ok=True)
        raise


def _write(p: Path, items: list[dict[str, Any]]) -> None:
    fd, tmp = tempfile.mkstemp(dir=p.parent, prefix=".episodes.", suffix=".tmp")
    with os.fdopen(fd, "w", encoding="utf-8") as f:
        for item in items:
            f.write(json.dumps(item, ensure_ascii=False, separators=(",", ":")) + "\n")
    os.replace(tmp, p)


def read(dataset_dir: str | Path) -> list[dict[str, Any]]:
    with locked(dataset_dir):
        return _read(path_of(dataset_dir))


def append(dataset_dir: str | Path, record: dict[str, Any]) -> None:
    p = path_of(dataset_dir)
    with locked(dataset_dir):
        items = _read(p)
        if any(str(i.get("id")) == str(record.get("id")) for i in items):
            raise ValueError(f"片段编号 {record.get('id')} 已存在，拒绝覆盖历史记录")
        items.append(record)
        _write(p, items)


def update(dataset_dir: str | Path, episode_id: str, fn: Callable[[dict[str, Any]], None]) -> dict[str, Any]:
    """对指定 episode 调 fn 原地修改并写回；不存在则 KeyError。"""
    p = path_of(dataset_dir)
    with locked(dataset_dir):
        items = _read(p)
        for item in items:
            if str(item.get("id")) == episode_id:
                fn(item)
                _write(p, items)
                return item
    raise KeyError(episode_id)


def update_many(dataset_dir: str | Path, fn: Callable[[list[dict[str, Any]]], None]) -> list[dict[str, Any]]:
    p = path_of(dataset_dir)
    with locked(dataset_dir):
        items = _read(p)
        fn(items)
        _write(p, items)
        return items
