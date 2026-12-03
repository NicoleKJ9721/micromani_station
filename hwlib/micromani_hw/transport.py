"""串口传输层：真实串口与测试用内存回环。

所有协议库只依赖 Transport 接口（write / read_exact / reset_input），
因此同一套协议代码可以接真实设备、pty 虚拟串口或进程内模拟器。
"""
from __future__ import annotations

import threading
import time
from typing import Callable, Protocol


class TransportTimeout(TimeoutError):
    """在超时时间内没有收到足够字节。"""


class Transport(Protocol):
    def write(self, data: bytes) -> None: ...
    def read_exact(self, n: int, timeout_s: float) -> bytes: ...
    def reset_input(self) -> None: ...
    def close(self) -> None: ...


class SerialTransport:
    """pyserial 封装。默认 115200 8N1（MC600 与 PGEA 出厂设置均为此值）。"""

    def __init__(self, port: str, baudrate: int = 115200, *, bytesize: int = 8,
                 parity: str = "N", stopbits: int = 1) -> None:
        import serial  # 延迟导入，纯协议测试不需要 pyserial

        self.port = port
        self._ser = serial.Serial(port=port, baudrate=baudrate, bytesize=bytesize,
                                  parity=parity, stopbits=stopbits, timeout=0)
        self._lock = threading.Lock()

    def write(self, data: bytes) -> None:
        with self._lock:
            self._ser.write(data)
            self._ser.flush()

    def read_exact(self, n: int, timeout_s: float) -> bytes:
        deadline = time.monotonic() + timeout_s
        buf = bytearray()
        while len(buf) < n:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TransportTimeout(f"{self.port}: expected {n} bytes, got {len(buf)}: {bytes(buf).hex(' ')}")
            self._ser.timeout = min(remaining, 0.05)
            chunk = self._ser.read(n - len(buf))
            if chunk:
                buf.extend(chunk)
        return bytes(buf)

    def reset_input(self) -> None:
        self._ser.reset_input_buffer()

    def close(self) -> None:
        self._ser.close()


class LoopbackTransport:
    """进程内回环：把写入的字节交给 responder，响应字节放入接收缓冲。

    responder(bytes) -> bytes，用于把协议库直接接到模拟器上做单元测试。
    """

    def __init__(self, responder: Callable[[bytes], bytes]) -> None:
        self._responder = responder
        self._rx = bytearray()
        self.tx_log: list[bytes] = []

    def write(self, data: bytes) -> None:
        self.tx_log.append(bytes(data))
        self._rx.extend(self._responder(bytes(data)))

    def read_exact(self, n: int, timeout_s: float) -> bytes:
        if len(self._rx) < n:
            got = bytes(self._rx)
            self._rx.clear()
            raise TransportTimeout(f"loopback: expected {n} bytes, got {len(got)}: {got.hex(' ')}")
        out = bytes(self._rx[:n])
        del self._rx[:n]
        return out

    def reset_input(self) -> None:
        self._rx.clear()

    def close(self) -> None:
        pass


def open_transport(port: str, baudrate: int = 115200) -> Transport:
    """按端口名打开传输层；'sim:mc600-m4' 这类名字由调用方自行处理。"""
    return SerialTransport(port, baudrate)


__all__ = ["Transport", "TransportTimeout", "SerialTransport", "LoopbackTransport", "open_transport"]
