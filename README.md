# micromani_station：双臂微纳操作平台（新平台）上位机

Ubuntu 22.04 + ROS 2 Humble。旧平台（Windows，ccoxo/E2EAPP_MicroMani）的替代，
设计决策见项目文档《新平台上位机_需求与设计决策_20261202》。

## 目录

| 路径 | 内容 | 状态 |
| --- | --- | --- |
| `hwlib/micromani_hw/` | 纯 Python 硬件协议库（不依赖 ROS）：MC600 串口协议、PGEA Modbus、模拟器 | ✅ 第一版 |
| `tools/` | 硬件探底脚本、虚拟串口模拟器、串口列表、udev 模板 | ✅ 第一版 |
| `tests/` | 单元测试（厂家示例帧逐字节核对）+ pty 端到端测试 | ✅ |
| `ros2_ws/src/` | ROS 2 驱动/控制/录制节点 | 待开发 |
| `web/` | Web 操作界面 | 待开发 |

## 环境

```bash
cd ~/Projects/micromani_station
source .venv/bin/activate          # uv 建的虚拟环境，继承系统包（rclpy 可用）
python -m pytest                   # 全部测试，约 20 s
```

## 硬件到位后的第一步

```bash
# 0. 串口权限（只需一次，之后重新登录）
sudo usermod -aG dialout $USER

# 1. 查看串口和序列号，填 tools/udev/99-micromani.rules.template
python tools/list_serial.py

# 2. MC600：先只读探底，再做单轴小行程运动测试
python tools/mc600_probe.py --port /dev/ttyUSB0
python tools/mc600_probe.py --port /dev/ttyUSB0 --allow-motion --axis 0 --dist 0.05

# 3. PGEA：寄存器核对 + 开合/断使能/扳机映射测试
python tools/pgea_probe.py --port /dev/ttyUSB1
python tools/pgea_probe.py --port /dev/ttyUSB1 --allow-motion
```

报告写在 `reports/`，每项都有一行“结论”。MC600 最关键的是“运动中改目标”这一条：
它决定能否按旧平台方式做增量位置跟随。

## 无硬件时

```bash
python tools/sim_serial.py mc600 --codec m4 --busy-policy reject --link /tmp/sim_mc600 &
python tools/mc600_probe.py --port /tmp/sim_mc600 --allow-motion --yes
```

模拟器的 `--busy-policy` 用来分别模拟“运动中可改目标 / 回 0x01 拒收”两种情况；它不代表真机行为。

## 已知待核实项（需实机）

- MC600 实际使用旧版帧还是 M4 帧（探底脚本自动识别）
- 0xF4 子指令以 6 轴 DLL 为准：0x07 改速，0x05/0x06 为无终点速度运动（项目内禁止自动发送）；固件是否一致需实机确认
- SIGNAL_LEVEL（参数 7）按 uint32 位掩码读写，同时兼容 float 表示（探底报告给出实际表示）
- 0xF3 群组帧：6 轴 DLL 的 84 字节布局 vs 文档 60 字节四轴布局，用 `--test-group-frame` 识别
- 0xFB 功能使能在 M4 帧中的 subCmndNo（当前填 0）
- PGEA-2-10 是否完全沿用手册寄存器表（温度 0x020F 单位为 ℃，已由手册确认）

厂家协议依据与反编译证据见 `docs/MCC6DLL_decompile.md`（评审方提供；其中引用的厂家抓包原文已与 Drive 原文件逐字核对）。
