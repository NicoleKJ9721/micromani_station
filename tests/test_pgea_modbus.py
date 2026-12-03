"""PGEA Modbus 帧：逐字节对照《PGEA 操作手册 V4.0》示例。"""
from __future__ import annotations

import pytest

from micromani_hw.pgea import modbus
from micromani_hw.pgea.registers import Reg


def hx(s: str) -> bytes:
    return bytes.fromhex(s.replace(" ", ""))


@pytest.mark.parametrize("frame, expected", [
    (modbus.write_single(1, Reg.INIT, 0x01), "01 06 01 00 00 01 49 F6"),       # 初始化
    (modbus.write_single(1, Reg.INIT, 0xA5), "01 06 01 00 00 A5 48 4D"),       # 完全初始化
    (modbus.write_single(1, Reg.FORCE, 30), "01 06 01 01 00 1E 59 FE"),        # 力 30%
    (modbus.read_holding(1, Reg.FORCE), "01 03 01 01 00 01 D4 36"),
    (modbus.write_single(1, Reg.POSITION, 500), "01 06 01 03 01 F4 78 21"),    # 位置 500‰
    (modbus.read_holding(1, Reg.POSITION), "01 03 01 03 00 01 75 F6"),
    (modbus.read_holding(1, Reg.POSITION_FB), "01 03 02 02 00 01 24 72"),
    (modbus.write_single(1, Reg.SPEED, 50), "01 06 01 04 00 32 48 22"),        # 速度 50%
    (modbus.read_holding(1, Reg.SPEED), "01 03 01 04 00 01 C4 37"),
    (modbus.read_holding(1, Reg.INIT_STATE), "01 03 02 00 00 01 85 B2"),
    (modbus.read_holding(1, Reg.GRIP_STATE), "01 03 02 01 00 01 D4 72"),
    (modbus.write_single(1, Reg.SAVE, 1), "01 06 03 00 00 01 48 4E"),
    (modbus.write_single(1, Reg.INIT_DIR, 1), "01 06 03 01 00 01 19 8E"),
    (modbus.write_single(1, Reg.DEVICE_ID, 1), "01 06 03 02 00 01 E9 8E"),
    (modbus.write_single(1, Reg.BAUD, 0), "01 06 03 03 00 00 79 8E"),
    (modbus.write_single(1, Reg.STOP_BITS, 0), "01 06 03 04 00 00 C8 4F"),
    (modbus.write_single(1, Reg.PARITY, 0), "01 06 03 05 00 00 99 8F"),
    (modbus.write_single(1, Reg.IO_MODE, 0), "01 06 04 02 00 00 29 3A"),
    (modbus.write_single(1, Reg.AUTO_INIT, 1), "01 06 05 04 00 01 09 07"),
    (modbus.write_single(1, Reg.POSITION, 1000), "01 06 01 03 03 E8 78 88"),
    (modbus.write_multiple(1, 0x0100, [0, 100, 0, 500, 30]), "01 10 01 00 00 05 0A 00 00 00 64 00 00 01 F4 00 1E 25 38"),
])
def test_manual_examples(frame, expected):
    assert frame == hx(expected)


def test_response_examples():
    req = modbus.read_holding(1, Reg.INIT_STATE)
    assert modbus.parse_response(req, hx("01 03 02 00 00 B8 44")) == [0]
    req = modbus.read_holding(1, Reg.GRIP_STATE)
    assert modbus.parse_response(req, hx("01 03 02 00 02 39 85")) == [2]
    req = modbus.read_holding(1, Reg.POSITION)
    assert modbus.parse_response(req, hx("01 03 02 03 E8 B8 FA")) == [1000]
    req = modbus.write_multiple(1, 0x0100, [0, 100, 0, 500, 30])
    assert modbus.parse_response(req, hx("01 10 01 00 00 05 01 F6")) == []


def test_bad_crc_and_exception():
    req = modbus.read_holding(1, Reg.POSITION)
    with pytest.raises(modbus.ModbusError, match="CRC"):
        modbus.parse_response(req, hx("01 03 02 03 E8 B8 FB"))
    with pytest.raises(modbus.ModbusError, match="异常回包"):
        modbus.parse_response(req, modbus.with_crc(bytes([1, 0x83, 2])))
