"""MC600 六轴运动控制器串口协议（纯编解码，无 IO）。

依据：Drive「新平台控制sdk」中的《串口通讯格式说明.docx》（旧版帧）与
《串口通讯格式说明M4版本.docx》（M4 帧）。两种帧格式的数据区结构相同，只是帧头不同；
控制器实际使用哪一种，需用 tools/mc600_probe.py 在实机上识别。

所有多字节数据均为小端。浮点为 IEEE754 单精度。
"""
from __future__ import annotations

import enum
import struct
from dataclasses import dataclass

AXIS_NAMES = ("X", "Y", "Z", "A", "B", "C")
NUM_AXES = 6


class Cmd(enum.IntEnum):
    SET_PARA = 0xF2      # 设置轴参数
    GCODE = 0xF3         # G 指令（4 轴插补结构）
    MANUAL = 0xF4        # 手动操作（单轴运动、停止、回零……）
    READ_PARA = 0xF5     # 读参数
    QUERY = 0xF6         # 查询
    RESET_POS = 0xF8     # 轴位置清零/重置
    SET_OUTPUT = 0xF9    # 置/清输出
    SET_ENCODER = 0xFC   # 设置编码器值
    SAVE_PARA = 0xFE     # 参数保存到 ROM
    SCOPE = 0x81         # 示波器
    MOVE_AND_PULSE = 0x8C  # 触发脉冲运动（M4）
    SINE = 0x8D          # 简谐运动


class ManualSub(enum.IntEnum):
    MOVE_MAN_DIST = 0x00   # 按轴参数规定距离移动
    REL_PARAM = 0x01       # 增量移动，速度/加速度用轴参数
    REL = 0x03             # 增量移动，速度/加速度用下传参数
    ABS = 0x04             # 绝对移动，速度/加速度用下传参数
    CHANGE_MOTION = 0x05   # 修改当前运动参数（速度、加速度）
    ESTOP = 0x80           # 急停
    SLOW_STOP = 0x81       # 缓停
    PAUSE = 0x82
    RESUME = 0x90
    QUIT = 0x91            # 退出轴运动
    HOME = 0xA1            # 回零（用下传参数）
    CANCEL_HOME = 0xA2


class Query(enum.IntEnum):
    POS = 0x00
    SPD = 0x01
    ANALOG = 0x02
    ENCODER = 0x03
    HOME_STATE = 0x04
    INPUT_LO = 0x05
    INPUT_HI = 0x06
    OUTPUT_LO = 0x07
    OUTPUT_HI = 0x08
    INT_INPUT_LO = 0x09
    INT_INPUT_HI = 0x0A
    RUN_STATE = 0x0B
    ALL_POS = 0x80
    ALL_SPD = 0x81
    ALL_ANALOG = 0x82
    ALL_ENCODER = 0x83
    CPU_ID0 = 0xE0
    CPU_ID1 = 0xE1
    CPU_ID2 = 0xE2


class Para(enum.IntEnum):
    """轴参数号（《MCC6DLL说明》SendPara/ReadPara）。"""
    MAN_DIST = 0
    HIGH_SPD = 1
    LOW_SPD = 2
    HOME_SPD = 3
    ACC = 4
    PULSE_EQUIV = 5        # 脉冲当量
    BACKLASH = 6           # 反向间隙（键盘说明中为“回零摆正距离”，以实机为准）
    SIGNAL_LEVEL = 7       # bit6 闭环补偿使能；bit2 原点；bit1 正限位；bit0 负限位
    ANALOG_EN = 8
    ANALOG_ZERO = 9
    COMP_SPEED = 10        # 闭环补偿速度 / 补偿脉冲宽度
    COMP_ZERO = 11         # 闭环补偿零速区间
    ENCODER_EQUIV = 12     # 编码器脉冲当量
    RESERVED = 13
    SOFT_NEG_LIMIT = 14
    SOFT_POS_LIMIT = 15


SIGNAL_LEVEL_CLOSED_LOOP_BIT = 1 << 6

# 回传执行结果（M4 文档错误码表；旧版文档为其子集）
STATUS_TEXT = {
    0x00: "无错误",
    0x01: "系统正在运行中",
    0x02: "参数索引值有误",
    0x03: "指令不支持",
    0x04: "输出序号有误",
    0x05: "手动操作子指令有误",
    0x06: "校验和有误",
    0x07: "G代码指令模式有误/重置位置子指令有误",
    0x09: "G代码轴ID错误",
    0x0A: "G代码指令编号超限",
    0x0B: "脱机运动对象ID有误",
    0x0C: "启动脱机运动失败",
    0x0D: "有效指令数目有误",
    0x0E: "调试信息子指令码错误",
    0x0F: "调试停止点序号错误",
    0x10: "轴序号错误",
    0x11: "当前宏定义下的非法指令",
    0x15: "SPI FLASH 写失败",
    0x16: "SPI FLASH 读失败",
    0x20: "LUA 文件 CRC 校验失败",
    0x21: "LUA 文件号错误",
    0x22: "LUA 指令执行中",
    0x31: "左限位状态",
    0x32: "右限位状态",
    0x33: "Table 补偿有误",
    0x34: "回零错误",
    0x35: "回零中异常正限位",
    0x36: "回零中异常负限位",
    0x37: "回零模式错误",
}


def status_text(code: int) -> str:
    return STATUS_TEXT.get(code, f"未知错误码 0x{code:02X}")


# ---------------------------------------------------------------- 数据区结构
def pack_manual(sub: int, axis: int, pos: float = 0.0, vel: float = 0.0, acc: float = 0.0,
                spd_dir: int = 0) -> bytes:
    """stMcCmnd_ManulOpTyp：uint8 SubCmnd, uint8 AxisID, int8 SpdDir, uint8 dummy, float Pos, Vel, Acc。"""
    return struct.pack("<BBbBfff", sub, axis, spd_dir, 0, pos, vel, acc)


def pack_query(axis: int, idx: int) -> bytes:
    return struct.pack("<BB", axis, idx)


def pack_read_para(axis: int, para: int) -> bytes:
    return struct.pack("<BB", axis, para)


def pack_set_para(axis: int, para: int, value: float) -> bytes:
    """stSetSysParaCmdTyp：uint8 AxisID, uint8 ParaIndx, float fPara。

    M4 文档注明“4 字节对齐”，因此 float 前补 2 字节（共 8 字节）。
    旧版文档未注明；实机若报 0x02/0x06，用 tools/mc600_probe.py --set-para-layout packed 再试。
    """
    return struct.pack("<BBxxf", axis, para, value)


def pack_set_para_packed(axis: int, para: int, value: float) -> bytes:
    return struct.pack("<BBf", axis, para, value)


def pack_reset_pos(axis: int, pos: float = 0.0) -> bytes:
    return struct.pack("<BBHf", 0, axis, 0, pos)


def pack_set_output(index: int, on: bool) -> bytes:
    return struct.pack("<BBH", 1 if on else 2, index, 0)


def pack_set_encoder(axis: int, value: int) -> bytes:
    return struct.pack("<BBHi", axis, 0, 0, value)


def pack_scope(sub: int, axis: int = 0, channel: int = 0, target: int = 0, n_channels: int = 0,
               sample_tick: int = 0, sample_count: int = 0) -> bytes:
    return struct.pack("<8BI", sub, axis, channel, target, n_channels, sample_tick, 0, 0, sample_count)


def pack_sine(sub: int, axis: int = 0, rel: bool = False, cycles: int = 0, amp: float = 0.0,
              omega: float = 0.0, phase: float = 0.0) -> bytes:
    return struct.pack("<BBBBIfff", sub, axis, 1 if rel else 0, 0, cycles, amp, omega, phase)


def pack_gcode(interp_type: int, axis_en: int, pos: tuple[float, float, float, float],
               vel: tuple[float, float, float, float], acc: tuple[float, float, float, float],
               radius: float = 0.0, delay: float = 0.0) -> bytes:
    """stGCodeCmmndType（文档结构只有 X/Y/Z/T 四轴）。"""
    return struct.pack("<HH14f", interp_type, axis_en, *pos, *vel, *acc, radius, delay)


# ---------------------------------------------------------------- 帧编解码
def _sum8(data: bytes) -> int:
    return sum(data) & 0xFF


@dataclass(frozen=True)
class Request:
    cmd: int
    sub: int
    payload: bytes


class M4Codec:
    """M4 帧：AA 55 checksum card cmd sub len(u16 LE) | payload。checksum = 全帧字节和（校验位置 0）。"""

    name = "m4"

    def __init__(self, card_no: int = 0) -> None:
        self.card_no = card_no

    def encode(self, req: Request) -> bytes:
        frame = bytearray(struct.pack("<BBBBBBH", 0xAA, 0x55, 0, self.card_no, req.cmd, req.sub, len(req.payload)))
        frame += req.payload
        frame[2] = _sum8(frame)
        return bytes(frame)


class LegacyCodec:
    """旧版帧：AA len card ~len | checksum cmdType len cmdNo payload。

    len = 4 + len(payload)；checksum = 数据区（从 checksum 字节起，共 len 字节）字节和，校验位置 0。
    旧版没有独立子指令字段，子指令写在 payload 第一个字节里。
    """

    name = "legacy"

    def __init__(self, card_no: int = 0) -> None:
        self.card_no = card_no
        self._cmd_no = 0

    def next_cmd_no(self) -> int:
        self._cmd_no = (self._cmd_no + 1) & 0xFF
        return self._cmd_no

    def encode(self, req: Request, cmd_no: int | None = None) -> bytes:
        length = 4 + len(req.payload)
        if length > 0xFF:
            raise ValueError("legacy frame payload too long")
        no = self.next_cmd_no() if cmd_no is None else cmd_no
        data = bytearray([0, req.cmd, length, no]) + req.payload
        data[0] = _sum8(data)
        return bytes([0xAA, length, self.card_no, (~length) & 0xFF]) + bytes(data)


Codec = M4Codec | LegacyCodec


@dataclass(frozen=True)
class Response:
    cmd: int
    sub: int
    status: int
    data: bytes

    @property
    def ok(self) -> bool:
        return self.status == 0

    def describe(self) -> str:
        return f"cmd=0x{self.cmd:02X} sub=0x{self.sub:02X} status=0x{self.status:02X}({status_text(self.status)}) data={self.data.hex(' ')}"


class ResponseError(ValueError):
    pass


RESPONSE_HEADER_LEN = 4


def parse_response(raw: bytes) -> Response:
    """上传帧：cmd sub len status | data(len) | checksum(前面全部字节和)。两种帧格式相同。"""
    if len(raw) < RESPONSE_HEADER_LEN + 1:
        raise ResponseError(f"response too short: {raw.hex(' ')}")
    cmd, sub, length, status = raw[:4]
    if len(raw) != RESPONSE_HEADER_LEN + length + 1:
        raise ResponseError(f"length mismatch (len={length}): {raw.hex(' ')}")
    if _sum8(raw[:-1]) != raw[-1]:
        raise ResponseError(f"checksum mismatch: {raw.hex(' ')}")
    return Response(cmd, sub, status, bytes(raw[4:4 + length]))


def build_response(cmd: int, sub: int, status: int = 0, data: bytes = b"") -> bytes:
    body = bytes([cmd, sub, len(data), status]) + data
    return body + bytes([_sum8(body)])


# ---------------------------------------------------------------- 请求构造（与帧格式无关）
def req_manual(sub: int, axis: int, pos: float = 0.0, vel: float = 0.0, acc: float = 0.0, spd_dir: int = 0) -> Request:
    return Request(Cmd.MANUAL, sub, pack_manual(sub, axis, pos, vel, acc, spd_dir))


def req_query(axis: int, idx: int) -> Request:
    return Request(Cmd.QUERY, 0, pack_query(axis, idx))


def req_read_para(axis: int, para: int) -> Request:
    return Request(Cmd.READ_PARA, 0, pack_read_para(axis, para))


def req_set_para(axis: int, para: int, value: float, *, packed: bool = False) -> Request:
    payload = pack_set_para_packed(axis, para, value) if packed else pack_set_para(axis, para, value)
    return Request(Cmd.SET_PARA, 0, payload)


def req_save_para() -> Request:
    return Request(Cmd.SAVE_PARA, 0, b"")


def req_reset_pos(axis: int, pos: float = 0.0) -> Request:
    return Request(Cmd.RESET_POS, 0, pack_reset_pos(axis, pos))


def req_set_encoder(axis: int, value: int) -> Request:
    return Request(Cmd.SET_ENCODER, 0, pack_set_encoder(axis, value))


def req_set_output(index: int, on: bool) -> Request:
    return Request(Cmd.SET_OUTPUT, 1 if on else 2, pack_set_output(index, on))


# ---------------------------------------------------------------- 回传数据解析
def unpack_floats(data: bytes) -> list[float]:
    n = len(data) // 4
    return list(struct.unpack(f"<{n}f", data[: n * 4]))


def unpack_int32s(data: bytes) -> list[int]:
    n = len(data) // 4
    return list(struct.unpack(f"<{n}i", data[: n * 4]))


def unpack_uint32(data: bytes) -> int:
    return struct.unpack("<I", data[:4])[0]
