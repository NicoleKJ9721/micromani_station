"""MC600 协议编解码：逐字节对照厂家文档中的示例帧。"""
from __future__ import annotations

import struct

import pytest

from micromani_hw.mc600 import protocol as p


def hx(s: str) -> bytes:
    return bytes.fromhex(s.replace(" ", ""))


# ------------------------------------------------------------ M4 版文档示例
def test_m4_abs_move_example():
    # 《串口通讯格式说明M4版本》3.3：0 号轴以 10 速度、0.5 加速度绝对运动到 123.456
    frame = p.M4Codec().encode(p.req_manual(p.ManualSub.ABS, 0, 123.456, 10.0, 0.5))
    assert frame == hx("AA 55 45 00 F4 04 10 00  04 00 00 00 79 E9 F6 42 00 00 20 41 00 00 00 3F")


def test_m4_query_example():
    # 4.3 查询 X 轴指令位置
    assert p.M4Codec().encode(p.req_query(0, p.Query.POS)) == hx("AA 55 F7 00 F6 00 02 00 00 00")


@pytest.mark.parametrize("payload_kwargs, expected", [
    # 文档代码写 ChannelIndx=1，但示例字节实为 AxisId=1（Y 轴）
    (dict(sub=0x00, axis=1, target=1), "AA 55 8E 00 81 00 0C 00 00 01 00 01 00 00 00 00 00 00 00 00"),
    (dict(sub=0x02, n_channels=1, sample_tick=1, sample_count=100), "AA 55 F6 00 81 02 0C 00 02 00 00 00 01 01 00 00 64 00 00 00"),
    (dict(sub=0x01), "AA 55 8E 00 81 01 0C 00 01 00 00 00 00 00 00 00 00 00 00 00"),
    (dict(sub=0x03), "AA 55 92 00 81 03 0C 00 03 00 00 00 00 00 00 00 00 00 00 00"),
])
def test_m4_scope_examples(payload_kwargs, expected):
    sub = payload_kwargs["sub"]
    req = p.Request(p.Cmd.SCOPE, sub, p.pack_scope(**payload_kwargs))
    assert p.M4Codec().encode(req) == hx(expected)


def test_m4_sine_examples():
    start = p.Request(p.Cmd.SINE, 0x01, p.pack_sine(0x01, 0, rel=False, cycles=0, amp=10.0, omega=2.0, phase=0.0))
    assert p.M4Codec().encode(start) == hx("AA 55 43 00 8D 01 14 00 01 00 00 00 00 00 00 00 00 00 20 41 00 00 00 40 00 00 00 00")
    stop = p.Request(p.Cmd.SINE, 0x02, p.pack_sine(0x02))
    assert p.M4Codec().encode(stop) == hx("AA 55 A4 00 8D 02 14 00 02" + " 00" * 19)
    change = p.Request(p.Cmd.SINE, 0x03, p.pack_sine(0x03, omega=1.0))
    assert p.M4Codec().encode(change) == hx("AA 55 65 00 8D 03 14 00 03 00 00 00 00 00 00 00 00 00 00 00 00 00 80 3F 00 00 00 00")


def test_m4_move_and_pulse_example():
    payload = struct.pack("<BBbBBBBB6f", 0, 0, 0, 1, 0, 0, 0x0A, 1, 100.0, 10.0, 0.0, 1.0, 1.0, 20.0)
    # 文档示例字段排布与结构体注释不完全一致，这里只验证帧头/校验和算法对真实字节有效
    raw = hx("AA 55 81 00 8C 00 20 00 00 00 00 01 00 00 0A 01 00 00 C8 42 00 00 20 41 00 00 00 00 00 00 80 3F 00 00 80 3F 00 00 A0 41")
    assert p.M4Codec().encode(p.Request(p.Cmd.MOVE_AND_PULSE, 0, raw[8:])) == raw
    assert len(payload) == 0x20


# ------------------------------------------------------------ 旧版文档示例
def test_legacy_abs_move_example():
    # 《串口通讯格式说明》3.3：0 号轴以 100 速度、10 加速度运动到 123.456，指令编号 0x02
    frame = p.LegacyCodec().encode(p.req_manual(p.ManualSub.ABS, 0, 123.456, 100.0, 10.0), cmd_no=0x02)
    assert frame == hx("AA 14 00 EB 13 F4 14 02 04 00 00 00 79 E9 F6 42 00 00 C8 42 00 00 20 41")


def test_legacy_query_example():
    frame = p.LegacyCodec().encode(p.req_query(0, p.Query.POS), cmd_no=0x2C)
    assert frame == hx("AA 06 00 F9 28 F6 06 2C 00 00")


def test_legacy_scope_example():
    req = p.Request(p.Cmd.SCOPE, 0, p.pack_scope(0x00, channel=0, target=1))
    # 文档示例：AA 10 00 EF | 10 81 10 7D 00 01 00 01 00...（文档中数据区字段与 M4 版略有出入，只校验帧格式/校验和）
    raw = hx("AA 10 00 EF 10 81 10 7D 00 01 00 01 00 00 00 00 00 00 00 00")
    assert p.LegacyCodec().encode(p.Request(p.Cmd.SCOPE, 0, raw[8:]), cmd_no=0x7D) == raw
    assert len(req.payload) == 12


# ------------------------------------------------------------ 回传帧
@pytest.mark.parametrize("raw, value", [
    ("F6 00 04 00 F0 A1 BC C0 07", -5.895),   # M4 示例
    ("F6 00 04 00 00 00 20 41 5B", 10.0),     # 旧版示例
])
def test_query_responses(raw, value):
    resp = p.parse_response(hx(raw))
    assert resp.ok and resp.cmd == p.Cmd.QUERY
    assert p.unpack_floats(resp.data)[0] == pytest.approx(value, abs=1e-3)


def test_ack_response_and_errors():
    assert p.parse_response(hx("F4 04 00 00 F8")).ok
    assert p.parse_response(hx("81 00 00 00 81")).ok
    with pytest.raises(p.ResponseError):
        p.parse_response(hx("F4 04 00 00 F9"))
    rejected = p.parse_response(p.build_response(0xF4, 0x04, 0x01))
    assert not rejected.ok and "运行" in rejected.describe()


def test_set_para_layouts():
    assert len(p.pack_set_para(0, 5, 0.001)) == 8
    assert len(p.pack_set_para_packed(0, 5, 0.001)) == 6
