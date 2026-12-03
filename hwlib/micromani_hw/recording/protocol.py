"""recorder（ROS，Python 3.10）与 lerobot_writer（Python 3.12）之间的消息协议。只用标准库，两边共用。

一条消息 = 4 字节大端头长度 + UTF-8 JSON 头 + 若干二进制块（头里 "blobs" 给出每块字节数）。
数值特征放在 JSON 里（每帧几十个 float），图像放二进制块（4K 显微一帧约 24.9 MB），两边都不依赖对方的 numpy 版本。
"""
from __future__ import annotations

import json
import struct
from typing import Any, BinaryIO

_LEN = struct.Struct(">I")
MAX_HEADER = 64 * 1024 * 1024


def write_msg(stream: BinaryIO, header: dict[str, Any], blobs: list[bytes] | None = None) -> None:
    blobs = blobs or []
    h = dict(header, blobs=[len(b) for b in blobs])
    raw = json.dumps(h, ensure_ascii=False, allow_nan=False).encode("utf-8")
    stream.write(_LEN.pack(len(raw)))
    stream.write(raw)
    for b in blobs:
        stream.write(b)
    stream.flush()


def _read_exact(stream: BinaryIO, n: int) -> bytes:
    buf = bytearray()
    while len(buf) < n:
        chunk = stream.read(n - len(buf))
        if not chunk:
            raise EOFError("管道已关闭")
        buf += chunk
    return bytes(buf)


def read_msg(stream: BinaryIO) -> tuple[dict[str, Any], list[bytes]]:
    (n,) = _LEN.unpack(_read_exact(stream, _LEN.size))
    if n > MAX_HEADER:
        raise ValueError(f"消息头过大：{n} 字节")
    header = json.loads(_read_exact(stream, n).decode("utf-8"))
    blobs = [_read_exact(stream, int(k)) for k in header.pop("blobs", [])]
    return header, blobs
