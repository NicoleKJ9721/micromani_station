#!/usr/bin/env python3
"""列出所有串口及其 USB 序列号 / 物理路径，用于填写 udev 规则。"""
from serial.tools import list_ports

for p in sorted(list_ports.comports(), key=lambda x: x.device):
    print(f"{p.device:16s} vid:pid={p.vid and f'{p.vid:04x}:{p.pid:04x}'}  serial={p.serial_number}  "
          f"location={p.location}  desc={p.description}")
