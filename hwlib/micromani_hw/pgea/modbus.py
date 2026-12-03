"""最小 Modbus-RTU 主站编解码（0x03 / 0x06 / 0x10），够 PGEA 使用。"""
from __future__ import annotations

import struct


def crc16(data: bytes) -> int:
    """Modbus CRC16（多项式 0xA001，初值 0xFFFF）。结果按低字节在前写入帧尾。"""
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc


def with_crc(body: bytes) -> bytes:
    return body + struct.pack("<H", crc16(body))


def check_crc(frame: bytes) -> bool:
    return len(frame) >= 4 and crc16(frame[:-2]) == struct.unpack("<H", frame[-2:])[0]


def read_holding(slave: int, addr: int, count: int = 1) -> bytes:
    return with_crc(struct.pack(">BBHH", slave, 0x03, addr, count))


def write_single(slave: int, addr: int, value: int) -> bytes:
    return with_crc(struct.pack(">BBHH", slave, 0x06, addr, value & 0xFFFF))


def write_multiple(slave: int, addr: int, values: list[int]) -> bytes:
    body = struct.pack(">BBHHB", slave, 0x10, addr, len(values), 2 * len(values))
    body += b"".join(struct.pack(">H", v & 0xFFFF) for v in values)
    return with_crc(body)


class ModbusError(RuntimeError):
    pass


EXCEPTION_TEXT = {1: "非法功能码", 2: "非法数据地址", 3: "非法数据值", 4: "从站设备故障"}


def expected_response_len(request: bytes) -> int:
    """正常回包长度（异常回包固定 5 字节，读取时先读 5 字节再判断）。"""
    func = request[1]
    if func == 0x03:
        count = struct.unpack(">H", request[4:6])[0]
        return 5 + 2 * count
    if func in (0x06, 0x10):
        return 8
    raise ValueError(f"unsupported function 0x{func:02X}")


def parse_response(request: bytes, response: bytes) -> list[int]:
    """校验回包并返回寄存器值（0x03）或空列表（0x06/0x10）。"""
    if not check_crc(response):
        raise ModbusError(f"CRC 错误: {response.hex(' ')}")
    if response[0] != request[0]:
        raise ModbusError(f"从站地址不符: 期望 {request[0]}, 收到 {response[0]}")
    func = request[1]
    if response[1] == (func | 0x80):
        code = response[2]
        raise ModbusError(f"异常回包 0x{code:02X}（{EXCEPTION_TEXT.get(code, '未知')}）")
    if response[1] != func:
        raise ModbusError(f"功能码不符: {response.hex(' ')}")
    if func == 0x03:
        n = response[2] // 2
        return list(struct.unpack(f">{n}H", response[3:3 + 2 * n]))
    if func == 0x06 and response[:6] != request[:6]:
        raise ModbusError(f"写入回显不一致: {response.hex(' ')}")
    if func == 0x10 and response[:6] != request[:6]:
        raise ModbusError(f"批量写回包不一致: {response.hex(' ')}")
    return []


def to_signed(v: int) -> int:
    return v - 0x10000 if v & 0x8000 else v
