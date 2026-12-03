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

## 已知待核实项

- MC600 实际使用旧版帧还是 M4 帧（探底脚本自动识别）
- MC600 设置参数（0xF2）数据区是否 4 字节对齐（当前按对齐处理）
- MC600 六轴同步运动的帧格式：协议文档未写，需反编译 .NET 版 MCC6DLL 获取
- PGEA-2-10 是否完全沿用手册寄存器表；0x020F 温度单位
