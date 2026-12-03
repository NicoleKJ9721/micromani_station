"""MC600 六轴运动控制器串口协议（纯编解码，无 IO）。

依据：Drive「新平台控制sdk」中的《串口通讯格式说明.docx》（旧版帧）、
《串口通讯格式说明M4版本.docx》（M4 帧），以及评审方对 6 轴 MCC6DLL.dll（2020-01-11）的反编译
（docs/MCC6DLL_decompile.md，其中引用的厂家抓包原文已与 Drive 原文件逐字核对一致）。
两种帧格式的数据区结构相同，只是帧头不同；控制器实际使用哪一种，需用 tools/mc600_probe.py 在实机上识别。

文档与 DLL 冲突处一律以 6 轴 DLL 为准，并在实机探底时确认（见 ManualSub 注释）。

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
    SET_FUNCTION = 0xFB  # 功能使能（硬限位/软限位/闭环补偿），见 DLL EnableCompensateFunction
    SAVE_PARA = 0xFE     # 参数保存到 ROM
    SCOPE = 0x81         # 示波器
    MOVE_AND_PULSE = 0x8C  # 触发脉冲运动（M4）
    SINE = 0x8D          # 简谐运动


class ManualSub(enum.IntEnum):
    """0xF4 手动操作子指令。命名取自 6 轴 MCC6DLL.dll 常量表（MANOP_*）。

    ⚠️ 两份 Word 文档把 0x05 写成“修改当前运动参数”，但 6 轴 DLL 中 0x05/0x06 是**无终点的持续速度运动**，
    改速是 0x07。本项目任何地方都不自动发送 0x05/0x06/0x08（见 FORBIDDEN_AUTO_SUBS）。
    """
    MOVE_INNER_DIST = 0x00    # 按轴参数“手动距离”移动（SpdDir 给方向）
    REL_NO_PARA = 0x01        # 增量移动，速度/加速度用轴参数
    ABS_NO_PARA = 0x02        # 绝对移动，速度/加速度用轴参数
    REL = 0x03                # 增量移动，速度/加速度用下传参数
    ABS = 0x04                # 绝对移动，速度/加速度用下传参数
    SPD_MOVE_NO_PARA = 0x05   # 持续速度运动（内部高速参数，无终点）——文档误写为“改运动参数”
    SPD_MOVE = 0x06           # 持续速度运动（下传速度/加速度，无终点）
    CHANGE_VEL = 0x07         # 运动中修改速度/加速度（DLL ChangeMotionPara）
    SPD_MOVE_WITHIN_TIME = 0x08
    ABS_SYNC_EXIN = 0x09
    REL_SYNC_EXIN = 0x0A
    UPDATE_COMPENSATE = 0x20
    ESTOP = 0x80              # 急停
    SLOW_STOP = 0x81          # 缓停
    PAUSE = 0x82
    RESUME = 0x90
    QUIT = 0x91               # 退出轴运动
    HOME = 0xA1               # 回零（用下传参数）
    CANCEL_HOME = 0xA2


# 无终点运动：只允许在明确的人工操作或速度跟随模式中显式调用，绝不作为默认/兼容路径
FORBIDDEN_AUTO_SUBS = frozenset({ManualSub.SPD_MOVE_NO_PARA, ManualSub.SPD_MOVE, ManualSub.SPD_MOVE_WITHIN_TIME})


class ResetPosSub(enum.IntEnum):
    ABS = 0x01                # 把位置设为给定值（DLL ResetCoordinate）
    REL = 0x02


class FunctionType(enum.IntEnum):
    """0xFB 功能使能的 FunType。"""
    HARD_LIMIT = 1
    SOFT_LIMIT = 2
    CLOSED_LOOP = 3


class GroupCode(enum.IntEnum):
    """0xF3 群组运动 GCode（DLL FillGCodeCmndByCmndInfo）。"""
    ABS_PTP = 0x00            # 六轴各自独立 PTP 绝对运动（同启不同停）
    REL_PTP = 0x80
    ABS_LINEAR = 0x01         # 直线插补（同启同停）
    REL_LINEAR = 0x81
    SPEED = 0x8A              # 六轴同步速度运动（无终点，需显式停止）


GROUP_MODE_NORMAL = 0x30      # 所有在线群组运动固定 0x30（外部同步输入触发为 0xB0）
ALL_AXES = 0xFF               # 批量查询的轴号（DLL 与 C# 说明“255：所有轴”）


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


# SIGNAL_LEVEL（参数 7）是 uint32 位掩码（DLL: union{float fVal; uint IVal}，有 SendPara(uint)/ReadPara(uint[]) 重载）
SIGNAL_LEVEL_NEG_LIMIT_BIT = 1 << 0
SIGNAL_LEVEL_POS_LIMIT_BIT = 1 << 1
SIGNAL_LEVEL_HOME_BIT = 1 << 2
SIGNAL_LEVEL_SOFT_LIMIT_BIT = 1 << 5
SIGNAL_LEVEL_CLOSED_LOOP_BIT = 1 << 6
SIGNAL_LEVEL_HARD_LIMIT_BIT = 1 << 7
U32_PARAS = frozenset({7})      # 按 uint32 读写的参数号

# 运行状态（0xF6/0x0B）位定义：每轴 4 位
RUN_BIT_SEG_TOGGLE = 0x01     # 每段插补完成后翻转——不是“运行中”，不能用来判断运动
RUN_BIT_DELAY_TOGGLE = 0x02
RUN_BIT_RUNNING = 0x04
GROUP_RUNNING_BIT = 0x04000000
GROUP_CONTROL_BIT = 0x10000000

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


def pack_set_para_u32(axis: int, para: int, value: int) -> bytes:
    """SendPara(byte, byte, uint)：同一 8 字节结构，+4 偏移写 uint32。"""
    return struct.pack("<BBxxI", axis, para, value & 0xFFFFFFFF)


def pack_reset_pos(axis: int, pos: float = 0.0, sub: int = ResetPosSub.ABS) -> bytes:
    """stMcCmnd_ResetPosTyp：SubCmnd(1=绝对,2=相对), AxisID, dummy, float Pos。"""
    return struct.pack("<BBHf", sub, axis, 0, pos)


def pack_enable_function(axis: int, fun_type: int, enabled: bool) -> bytes:
    """stMcCmnd_EnableSomeFunctionTyp：AxisId, FunType, bEnOrNot, dummy。"""
    return struct.pack("<BBBB", axis, fun_type, 1 if enabled else 0, 0)


def pack_group(code: int, axis_mask: int, pos: list[float] | tuple[float, ...], vel: list[float] | tuple[float, ...],
               acc: list[float] | tuple[float, ...], mode: int = GROUP_MODE_NORMAL) -> bytes:
    """6 轴 DLL 的 stGCodeCmmndTyp（84 字节）：GCode, AxisEn, CmndIndx=0, CmndMode, pos6, vel6, acc6, Radius, Delay。"""
    if not (len(pos) == len(vel) == len(acc) == NUM_AXES):
        raise ValueError("pos/vel/acc 必须各 6 个")
    return struct.pack("<BBBB6f6f6fff", code, axis_mask & 0x3F, 0, mode, *pos, *vel, *acc, 0.0, 0.0)


GROUP_LAYOUT_DLL84 = "dll84"   # 6 轴 DLL 结构（评审反编译）
GROUP_LAYOUT_DOC60 = "doc60"   # Word 文档中的 4 轴结构（uint16 IntrpltType, uint16 AxisEn, 14 float）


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


def req_set_para_u32(axis: int, para: int, value: int) -> Request:
    return Request(Cmd.SET_PARA, 0, pack_set_para_u32(axis, para, value))


def req_reset_pos(axis: int, pos: float = 0.0, sub: int = ResetPosSub.ABS) -> Request:
    return Request(Cmd.RESET_POS, sub, pack_reset_pos(axis, pos, sub))


def req_enable_function(axis: int, fun_type: int, enabled: bool) -> Request:
    # M4 帧的 subCmndNo 对 0xFB 无文档说明；按 M4 文档“无子指令的指令写 0”的惯例填 0（待实机确认）
    return Request(Cmd.SET_FUNCTION, 0, pack_enable_function(axis, fun_type, enabled))


def req_group(code: int, axis_mask: int, pos, vel, acc, *, layout: str = GROUP_LAYOUT_DLL84) -> Request:
    if layout == GROUP_LAYOUT_DLL84:
        return Request(Cmd.GCODE, 0, pack_group(code, axis_mask, pos, vel, acc))
    if layout == GROUP_LAYOUT_DOC60:
        if axis_mask & 0x30:
            raise ValueError("doc60 布局只有 X/Y/Z/T 四轴")
        return Request(Cmd.GCODE, 0, pack_gcode(code, axis_mask & 0x0F, tuple(pos[:4]), tuple(vel[:4]), tuple(acc[:4])))
    raise ValueError(f"unknown group layout {layout}")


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
