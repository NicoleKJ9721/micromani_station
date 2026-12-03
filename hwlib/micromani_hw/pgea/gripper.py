"""PGEA 电爪客户端。

与旧平台 Jodell 驱动的关键区别（对应旧平台“断使能无效、夹爪发烫”问题）：
1. 断使能是**锁存**状态：disable() 之后，一切运动指令直接抛 GripperDisabledError，
   不会像旧驱动那样在下一条运动指令前自动重新使能；只有显式 enable() 才解锁。
2. 读取状态绝不会顺带使能。
3. move_to() 只在目标/力/速度变化时才下发（去重），避免跟手循环持续刷指令。
"""
from __future__ import annotations

import threading
import time
from dataclasses import dataclass

from ..transport import Transport, TransportTimeout
from . import modbus
from .registers import ERROR_TEXT, STROKE_MM, GripState, InitState, Reg


class GripperDisabledError(RuntimeError):
    pass


class GripperConfigError(RuntimeError):
    """电爪配置不允许 Modbus 运动控制（例如 IO 模式已打开）或行程标定异常。"""


@dataclass
class GripperState:
    init_state: int
    grip_state: int
    position_permille: int
    current_raw: int
    error_code: int
    temperature_raw: int | None   # 0x020F 原始值，单位待实机确认（推测 ℃）
    stroke_mm: float
    stamp_monotonic: float

    @property
    def opening_mm(self) -> float:
        return self.position_permille / 1000.0 * self.stroke_mm

    @property
    def error_text(self) -> str:
        return ERROR_TEXT.get(self.error_code, f"错误码 {self.error_code}")

    @property
    def grasped(self) -> bool:
        return self.grip_state == GripState.GRASPED

    @property
    def initialized(self) -> bool:
        return self.init_state == InitState.OK and self.grip_state != GripState.NOT_INITIALIZED

    @property
    def stroke_fault(self) -> bool:
        return self.init_state == InitState.STROKE_FAULT

    @property
    def settled(self) -> bool:
        """已停止运动（到位 / 夹住 / 掉落）。未初始化时为 False。"""
        return self.grip_state in (GripState.ARRIVED, GripState.GRASPED, GripState.DROPPED)


class PGEAGripper:
    def __init__(self, transport: Transport, slave: int = 1, *, model: str = "PGEA-2-10",
                 timeout_s: float = 0.1) -> None:
        self.t = transport
        self.slave = slave
        self.stroke_mm = STROKE_MM.get(model, 10.0)
        self.timeout_s = timeout_s
        self._lock = threading.Lock()
        self._disabled_latched = False
        self._last_cmd: tuple[int, int, int] | None = None   # (position‰, force%, speed%)
        self.stats = {"requests": 0, "timeouts": 0, "errors": 0, "skipped_duplicates": 0}

    # ------------------------------------------------------------ 底层
    def _transact(self, request: bytes) -> list[int]:
        with self._lock:
            self.stats["requests"] += 1
            self.t.reset_input()
            self.t.write(request)
            try:
                head = self.t.read_exact(5, self.timeout_s)
                if head[1] & 0x80:
                    raw = head
                else:
                    raw = head + self.t.read_exact(modbus.expected_response_len(request) - 5, self.timeout_s)
            except TransportTimeout:
                self.stats["timeouts"] += 1
                raise
        try:
            return modbus.parse_response(request, raw)
        except modbus.ModbusError:
            self.stats["errors"] += 1
            raise

    def read(self, addr: int, count: int = 1) -> list[int]:
        return self._transact(modbus.read_holding(self.slave, addr, count))

    def write(self, addr: int, value: int) -> None:
        self._transact(modbus.write_single(self.slave, addr, value))

    def write_many(self, addr: int, values: list[int]) -> None:
        self._transact(modbus.write_multiple(self.slave, addr, values))

    # ------------------------------------------------------------ 初始化 / 使能
    def preflight(self) -> dict:
        """运动前检查：IO 模式必须关闭（否则 Modbus 运动被禁止）；不自动改写夹爪 Flash 配置。"""
        io_mode = self.read(Reg.IO_MODE)[0]
        init_state = self.read(Reg.INIT_STATE)[0]
        info = {"io_mode": io_mode, "init_state": init_state}
        if io_mode != 0:
            raise GripperConfigError(f"IO 模式已打开（0x0402={io_mode}），Modbus 运动控制被禁止；请人工确认后关闭并保存")
        if init_state == InitState.STROKE_FAULT:
            raise GripperConfigError("行程标定异常（0x0200=0xFFFF），需人工检查指尖后做完全初始化（0xA5）")
        return info

    def start_initialize(self, *, full_calibration: bool = False) -> None:
        """非阻塞初始化：只做预检并下发初始化指令；完成与否由调用方轮询 INIT_STATE（驱动循环照常发状态）。"""
        self._require_enabled()
        self.preflight()
        self.write(Reg.INIT, 0xA5 if full_calibration else 0x01)
        self._last_cmd = None

    def initialize(self, *, full_calibration: bool = False, wait_s: float = 5.0) -> bool:
        """阻塞版（探底工具用）：下发后轮询到完成或超时。驱动节点请用 start_initialize。"""
        self.start_initialize(full_calibration=full_calibration)
        deadline = time.monotonic() + wait_s
        while time.monotonic() < deadline:
            state = self.read(Reg.INIT_STATE)[0]
            if state == InitState.OK:
                self._last_cmd = None
                return True
            if state == InitState.STROKE_FAULT:
                raise GripperConfigError("初始化结果：行程标定异常（0xFFFF）")
            time.sleep(0.05)
        return False

    def sync_enable_state(self) -> bool:
        """读 0x050F 同步本端断使能锁存：节点重启而夹爪未断电时，保证软硬件使能状态一致。返回是否使能。"""
        enabled = self.read(Reg.SYSTEM_ENABLE)[0] == 1
        if not enabled:
            self._disabled_latched = True
            self._last_cmd = None
        return enabled

    @property
    def disabled_latched(self) -> bool:
        return self._disabled_latched

    def disable(self) -> None:
        """断使能并锁存。先置锁存再发指令：即使通信失败，本端也不再下发运动指令。"""
        self._disabled_latched = True
        self._last_cmd = None
        self.write(Reg.SYSTEM_ENABLE, 0)

    def enable(self) -> None:
        self.write(Reg.SYSTEM_ENABLE, 1)
        self._disabled_latched = False
        self._last_cmd = None

    def _require_enabled(self) -> None:
        if self._disabled_latched:
            raise GripperDisabledError("夹爪已断使能（锁存），需先 enable()")

    # ------------------------------------------------------------ 运动
    def move_to(self, position_permille: int, force_pct: int = 20, speed_pct: int = 50, *,
                force_resend: bool = False) -> bool:
        """一次 0x10 写入 力/位置/速度（0x0101–0x0104）。返回是否真的下发了。"""
        self._require_enabled()
        cmd = (int(min(max(position_permille, 0), 1000)), int(min(max(force_pct, 20), 100)),
               int(min(max(speed_pct, 1), 100)))
        if not force_resend and cmd == self._last_cmd:
            self.stats["skipped_duplicates"] += 1
            return False
        pos, force, speed = cmd
        # 0x0101 力, 0x0102 保留(写0), 0x0103 位置, 0x0104 速度
        self.write_many(Reg.FORCE, [force, 0, pos, speed])
        self._last_cmd = cmd
        return True

    def move_to_mm(self, opening_mm: float, force_pct: int = 20, speed_pct: int = 50) -> bool:
        return self.move_to(round(opening_mm / self.stroke_mm * 1000.0), force_pct, speed_pct)

    def stop(self) -> None:
        self.write(Reg.BRAKE_STOP, 1)
        self._last_cmd = None

    def clear_error(self) -> None:
        self.write(Reg.CLEAR_ERROR, 1)

    # ------------------------------------------------------------ 反馈
    def read_state(self, *, with_temperature: bool = True) -> GripperState:
        block = self.read(Reg.INIT_STATE, 6)     # 0x0200–0x0205
        temp = None
        if with_temperature:
            temp = modbus.to_signed(self.read(Reg.MOTOR_TEMP)[0])
        return GripperState(init_state=block[0], grip_state=block[1], position_permille=block[2],
                            current_raw=modbus.to_signed(block[4]), error_code=block[5],
                            temperature_raw=temp, stroke_mm=self.stroke_mm,
                            stamp_monotonic=time.monotonic())
