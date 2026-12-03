"""PGEA 寄存器表（《驱控一体式PGEA系列操作手册_V4.0》第 2.3、7 章）。

PGEA-2-10 未列入手册适用型号表，默认按同一套寄存器处理；
到货后先用 tools/pgea_probe.py 读一遍核对。
"""
from __future__ import annotations

import enum

STROKE_MM = {"PGEA-2-10": 10.0, "PGEA-15-10": 10.0, "PGEA-15-26": 26.0, "PGEA-50-26": 26.0,
             "PGEA-100-26": 26.0, "PGEA-15-40": 40.0, "PGEA-50-40": 40.0, "PGEA-100-40": 40.0}


# 0x0303 波特率编码（手册第 40 页新增 6–8 高速档）
BAUD_CODES = {0: 115200, 1: 57600, 2: 38400, 3: 19200, 4: 9600, 5: 4800, 6: 230400, 7: 460800, 8: 921600}


class Reg(enum.IntEnum):
    # 基础控制
    INIT = 0x0100            # 写 1：单向回零；写 0xA5：完全重新标定
    FORCE = 0x0101           # 20–100 %
    POSITION = 0x0103        # 0–1000 ‰（或 0x0501=1 时单位 0.01 mm）
    SPEED = 0x0104           # 1–100 %
    JOG = 0x010A             # -1 / 0 / 1
    # 反馈
    INIT_STATE = 0x0200      # 0 未初始化 1 成功 2 进行中 0xFFFF 行程标定异常
    GRIP_STATE = 0x0201      # 0 运动中 1 到位 2 夹住 3 掉落
    POSITION_FB = 0x0202
    SPEED_FB = 0x0203
    CURRENT_FB = 0x0204
    ERROR = 0x0205
    RESET_STATE = 0x0206
    MOTOR_TEMP = 0x020F
    # 用户参数
    SAVE = 0x0300
    INIT_DIR = 0x0301
    DEVICE_ID = 0x0302
    BAUD = 0x0303
    STOP_BITS = 0x0304
    PARITY = 0x0305
    IO_MODE = 0x0402
    # 特殊功能
    DIR_SWITCH = 0x0500
    UNIT = 0x0501            # 0 千分比；1 0.01 mm
    BRAKE_STOP = 0x0502      # 1 规划性停转；2 恢复到刹车前目标
    CLEAR_ERROR = 0x0503
    AUTO_INIT = 0x0504
    SYSTEM_ENABLE = 0x050F   # 0 失能（可自由推动）；1 使能
    BUS_VOLTAGE = 0x0600
    MOTOR_TEMP2 = 0x0602


class InitState(enum.IntEnum):
    NOT_INIT = 0
    OK = 1
    RUNNING = 2
    STROKE_FAULT = 0xFFFF     # 行程标定异常（手册第 39 页）


class GripState(enum.IntEnum):
    MOVING = 0
    ARRIVED = 1
    GRASPED = 2
    DROPPED = 3
    NOT_INITIALIZED = 0xFFFF  # 初始化未完成（手册第 39 页）


ERROR_TEXT = {0: "无", 1: "欠压", 2: "过压", 3: "过流", 4: "过热", 5: "电机断线", 8: "过载",
              10: "电机缺相", 11: "过速", 15: "启动异常", 32: "编码器状态异常", 33: "编码器通讯异常",
              34: "采样电路异常", 35: "驱动IC异常", 36: "FLASH异常", 37: "参数异常"}

# 探底脚本整段读取的寄存器块（起始地址, 数量）
PROBE_BLOCKS = [(0x0100, 5), (0x0200, 7), (0x020F, 1), (0x0300, 6), (0x0402, 1),
                (0x0500, 6), (0x050F, 1), (0x0600, 3)]
