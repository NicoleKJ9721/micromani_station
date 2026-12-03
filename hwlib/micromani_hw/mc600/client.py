"""MC600 同步客户端：一问一答，带超时、校验和重同步。

事务锁契约：**一个串口只挂一个 MC600Client**；“清接收缓冲 → 写 → 读回包”整段在本客户端的锁内完成，
传输层不再单独加锁。上层 ROS 节点按固定周期调用 read_state()，并在同一周期里下发运动指令。

重试策略：只读查询遇到坏帧/超时会清缓冲重试一次；**运动与参数写入指令绝不自动重试**（避免重复执行）。
"""
from __future__ import annotations

import threading
import time
from dataclasses import dataclass, field

from ..transport import Transport, TransportTimeout
from . import protocol as p


class MC600Error(RuntimeError):
    def __init__(self, message: str, response: p.Response | None = None) -> None:
        super().__init__(message)
        self.response = response


@dataclass
class AxisState:
    cmd_pos: list[float] = field(default_factory=lambda: [0.0] * p.NUM_AXES)   # 指令位置（物理单位）
    encoder: list[int] = field(default_factory=lambda: [0] * p.NUM_AXES)       # 编码器计数
    run_state: int = 0
    stamp_monotonic: float = 0.0

    def axis_running(self, axis: int) -> bool:
        """每轴 4 位：bit2(0x04) 为“正在运行”。bit0/bit1 是每段完成后翻转的标志，不能当作运行判断。"""
        return bool(self.run_state & (p.RUN_BIT_RUNNING << (4 * axis)))

    @property
    def group_running(self) -> bool:
        return bool(self.run_state & p.GROUP_RUNNING_BIT)

    @property
    def any_running(self) -> bool:
        return self.group_running or any(self.axis_running(a) for a in range(p.NUM_AXES))


class MC600Client:
    def __init__(self, transport: Transport, codec: p.M4Codec | p.LegacyCodec | None = None,
                 timeout_s: float = 0.1) -> None:
        self.t = transport
        self.codec = codec or p.M4Codec()
        self.timeout_s = timeout_s
        self._lock = threading.Lock()
        self.stats = {"requests": 0, "timeouts": 0, "bad_frames": 0, "query_retries": 0}

    # ------------------------------------------------------------ 底层收发
    def transact(self, req: p.Request, *, check: bool = True) -> p.Response:
        frame = self.codec.encode(req)
        with self._lock:
            self.stats["requests"] += 1
            self.t.reset_input()
            self.t.write(frame)
            try:
                header = self.t.read_exact(p.RESPONSE_HEADER_LEN, self.timeout_s)
                rest = self.t.read_exact(header[2] + 1, self.timeout_s)
            except TransportTimeout:
                self.stats["timeouts"] += 1
                raise
            try:
                resp = p.parse_response(header + rest)
            except p.ResponseError:
                self.stats["bad_frames"] += 1
                raise
        if resp.cmd != req.cmd:
            self.stats["bad_frames"] += 1
            raise MC600Error(f"response cmd mismatch: sent 0x{req.cmd:02X}, got {resp.describe()}", resp)
        if check and not resp.ok:
            raise MC600Error(f"controller rejected 0x{req.cmd:02X}/0x{req.sub:02X}: {resp.describe()}", resp)
        return resp

    def _read_only(self, req: p.Request) -> p.Response:
        """只读事务：坏帧/超时清缓冲后重试一次。"""
        try:
            return self.transact(req)
        except (TransportTimeout, p.ResponseError):
            self.stats["query_retries"] += 1
            time.sleep(0.005)
            return self.transact(req)

    # ------------------------------------------------------------ 查询
    def query(self, axis: int, idx: int) -> p.Response:
        return self._read_only(p.req_query(axis, idx))

    def read_positions(self) -> list[float]:
        return p.unpack_floats(self.query(p.ALL_AXES, p.Query.ALL_POS).data)[: p.NUM_AXES]

    def read_encoders(self) -> list[int]:
        return p.unpack_int32s(self.query(p.ALL_AXES, p.Query.ALL_ENCODER).data)[: p.NUM_AXES]

    def read_speeds(self) -> list[float]:
        return p.unpack_floats(self.query(p.ALL_AXES, p.Query.ALL_SPD).data)[: p.NUM_AXES]

    def read_run_state(self) -> int:
        return p.unpack_uint32(self.query(0, p.Query.RUN_STATE).data)

    def read_inputs(self) -> int:
        return p.unpack_uint32(self.query(0, p.Query.INPUT_LO).data)

    def read_cpu_id(self) -> tuple[int, int, int]:
        return tuple(p.unpack_uint32(self.query(0, q).data) for q in (p.Query.CPU_ID0, p.Query.CPU_ID1, p.Query.CPU_ID2))  # type: ignore[return-value]

    def read_state(self, *, with_encoder: bool = True, with_run_state: bool = True) -> AxisState:
        st = AxisState(cmd_pos=self.read_positions())
        if with_encoder:
            st.encoder = self.read_encoders()
        if with_run_state:
            st.run_state = self.read_run_state()
        st.stamp_monotonic = time.monotonic()
        return st

    # ------------------------------------------------------------ 参数
    def read_para_raw(self, axis: int, para: int) -> bytes:
        return self._read_only(p.req_read_para(axis, para)).data[:4]

    def read_para(self, axis: int, para: int) -> float:
        """按 float 读取。参数 7（SIGNAL_LEVEL）请用 read_signal_level()。"""
        return p.unpack_floats(self.read_para_raw(axis, para))[0]

    def read_para_u32(self, axis: int, para: int) -> int:
        return p.unpack_uint32(self.read_para_raw(axis, para))

    def set_para(self, axis: int, para: int, value: float, *, packed: bool = False) -> None:
        if para in p.U32_PARAS:
            raise ValueError(f"参数 {para} 是 uint32 位掩码，请用 set_para_u32()")
        self.transact(p.req_set_para(axis, para, value, packed=packed))

    def set_para_u32(self, axis: int, para: int, value: int) -> None:
        self.transact(p.req_set_para_u32(axis, para, value))

    def read_signal_level(self, axis: int) -> tuple[int, str]:
        """返回 (位掩码, 表示方式)。

        DLL 按 uint32 读写；但万一固件按 float 存（例如 71.0），原始 u32 会是 0x428E0000 这类大数。
        判定：原始 u32 ≤ 0xFFFF → "u32"；否则若按 float 解释是 0–65535 的整数 → "float"；都不像则抛错，
        绝不在不确定时写回（避免抹掉限位/原点极性位）。
        """
        raw = self.read_para_raw(axis, p.Para.SIGNAL_LEVEL)
        as_u32 = p.unpack_uint32(raw)
        if as_u32 <= 0xFFFF:
            return as_u32, "u32"
        as_float = p.unpack_floats(raw)[0]
        if as_float == as_float and 0 <= as_float <= 0xFFFF and float(as_float).is_integer():
            return int(as_float), "float"
        raise MC600Error(f"SIGNAL_LEVEL 原始值无法识别: {raw.hex(' ')}")

    def write_signal_level(self, axis: int, value: int, representation: str) -> None:
        if representation == "u32":
            self.set_para_u32(axis, p.Para.SIGNAL_LEVEL, value)
        elif representation == "float":
            self.transact(p.req_set_para(axis, p.Para.SIGNAL_LEVEL, float(value)))
        else:
            raise ValueError(representation)

    def enable_function(self, axis: int, fun_type: int, enabled: bool) -> None:
        """0xFB 功能使能（DLL EnableCompensateFunction 等）。"""
        self.transact(p.req_enable_function(axis, fun_type, enabled))

    def save_params(self) -> None:
        self.transact(p.req_save_para())

    def dump_params(self) -> tuple[dict[str, dict[str, float | None]], list[str]]:
        """读取 6 轴全部参数；读失败的参数记为 None，并返回错误列表。"""
        out: dict[str, dict[str, float | None]] = {}
        errors: list[str] = []
        for axis, name in enumerate(p.AXIS_NAMES):
            out[name] = {}
            for para in p.Para:
                try:
                    out[name][para.name] = (float(self.read_signal_level(axis)[0]) if para in p.U32_PARAS
                                            else self.read_para(axis, para))
                except (MC600Error, TransportTimeout, p.ResponseError) as exc:
                    out[name][para.name] = None
                    errors.append(f"{name}.{para.name}: {exc}")
        return out, errors

    def set_closed_loop(self, axis: int, enabled: bool, *, method: str = "function") -> int:
        """闭环补偿开关，返回写后回读的 SIGNAL_LEVEL。

        method="function"：0xFB 功能使能（DLL 的做法，默认）；
        method="param"：读-改-写参数 7 的 bit6，保留其余位，按回读到的表示方式写回。
        改后需 save_params() 才能掉电保持。
        """
        if method == "function":
            self.enable_function(axis, p.FunctionType.CLOSED_LOOP, enabled)
        elif method == "param":
            level, rep = self.read_signal_level(axis)
            level = level | p.SIGNAL_LEVEL_CLOSED_LOOP_BIT if enabled else level & ~p.SIGNAL_LEVEL_CLOSED_LOOP_BIT
            self.write_signal_level(axis, level, rep)
        else:
            raise ValueError(method)
        return self.read_signal_level(axis)[0]

    # ------------------------------------------------------------ 运动（单位与控制器脉冲当量一致）
    def move_abs(self, axis: int, pos: float, vel: float, acc: float = 0.0, *, check: bool = True) -> p.Response:
        return self.transact(p.req_manual(p.ManualSub.ABS, axis, pos, vel, acc), check=check)

    def move_rel(self, axis: int, dist: float, vel: float, acc: float = 0.0, *, check: bool = True) -> p.Response:
        return self.transact(p.req_manual(p.ManualSub.REL, axis, dist, vel, acc), check=check)

    def change_velocity(self, axis: int, vel: float, acc: float = 0.0, *, check: bool = True) -> p.Response:
        """运动中改速度/加速度：0xF4/0x07（DLL ChangeMotionPara）。不会使用 0x05。"""
        return self.transact(p.req_manual(p.ManualSub.CHANGE_VEL, axis, 0.0, vel, acc), check=check)

    def group_move(self, code: int, axis_mask: int, pos, vel, acc, *, layout: str = p.GROUP_LAYOUT_DLL84,
                   check: bool = True) -> p.Response:
        """0xF3 群组运动（一帧下发多轴）。SPEED 模式无终点，调用方必须负责停止。"""
        return self.transact(p.req_group(code, axis_mask, pos, vel, acc, layout=layout), check=check)

    def group_move_abs_ptp(self, pos, vel, acc=None, *, axis_mask: int = 0x3F, check: bool = True) -> p.Response:
        return self.group_move(p.GroupCode.ABS_PTP, axis_mask, pos, vel, acc or [0.0] * p.NUM_AXES, check=check)

    def group_move_rel_ptp(self, dist, vel, acc=None, *, axis_mask: int = 0x3F, check: bool = True) -> p.Response:
        return self.group_move(p.GroupCode.REL_PTP, axis_mask, dist, vel, acc or [0.0] * p.NUM_AXES, check=check)

    def home(self, axis: int, vel: float, acc: float = 0.0) -> None:
        self.transact(p.req_manual(p.ManualSub.HOME, axis, 0.0, vel, acc))

    def slow_stop(self, axis: int, acc: float = 0.0) -> None:
        self.transact(p.req_manual(p.ManualSub.SLOW_STOP, axis, 0.0, 0.0, acc), check=False)

    def estop(self, axis: int) -> None:
        self.transact(p.req_manual(p.ManualSub.ESTOP, axis), check=False)

    def estop_all(self) -> list[str]:
        """对 6 轴逐一急停；单轴失败不影响其余轴，返回失败信息。"""
        errors = []
        for axis in range(p.NUM_AXES):
            try:
                self.estop(axis)
            except Exception as exc:  # noqa: BLE001 —— 急停必须尽量覆盖所有轴
                errors.append(f"{p.AXIS_NAMES[axis]}: {exc}")
        return errors

    def reset_position(self, axis: int, pos: float = 0.0) -> None:
        self.transact(p.req_reset_pos(axis, pos, p.ResetPosSub.ABS))

    def set_encoder(self, axis: int, value: int) -> None:
        self.transact(p.req_set_encoder(axis, value))


def detect_codec(transport: Transport, timeout_s: float = 0.2) -> p.M4Codec | p.LegacyCodec | None:
    """分别用 M4 / 旧版帧发“查询 X 轴位置”，哪种有合法回包就用哪种。"""
    for codec in (p.M4Codec(), p.LegacyCodec()):
        client = MC600Client(transport, codec, timeout_s=timeout_s)
        try:
            client.query(0, p.Query.POS)
            return codec
        except (TransportTimeout, p.ResponseError, MC600Error):
            time.sleep(0.05)
            transport.reset_input()
    return None
