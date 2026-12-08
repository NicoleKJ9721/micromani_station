# micromani_station：双臂微纳操作平台上位机

面向双臂微纳操作平台（新平台）的新一代上位机控制系统，基于 **Ubuntu 22.04 + ROS 2 Humble + React Web UI** 构建，用于替代旧平台 Windows 上位机（`E2EAPP_MicroMani`）。系统支持双臂微纳零件的 VR 遥操作、手动控制、多路视觉监控、力觉与安全联锁，以及兼容旧平台特征契约的 30 Hz LeRobot 数据集采集与管理。

## 项目简介与核心特性

- **硬件协议层解耦（`hwlib`）**：纯 Python 实现，不依赖 ROS 2 即可独立单测与真机探底，覆盖：
  - **2 × MC600 六轴运动控制器**：自研 RS232 串口协议（兼容旧版帧与 M4 帧）、指令/编码器位置与跟随误差监控、软限位、闭环与反向间隙参数读写、手动点动/绝对定位/回零/工作原点/动作记忆。
  - **2 × 大寰 PGEA-2-10 电动夹爪**：Modbus-RTU 通信、断使能锁存（避免旧平台自动覆盖使能）、温度监控与热保护、遥操作对位接管。
  - **2 × HKVL-36A 六维力传感器**：RS485 通信、去皮、10 Hz 低通滤波、多通道阈值告警与统计导出。
  - **4 路相机（显微 4K + 全局 + 双腕部）**：UVC 参数读写与持久化、MJPEG 实时预览，高分辨率显微原图经共享内存环形缓冲零拷贝传输给录制节点。
  - **PICO 4 遥操作接入**：基于 XRoboToolkit，支持离合（握持键）、粗/中/精分档缩放、One Euro 自适应滤波、死区与回差、旋转独立开关、摇杆微动以及扳机连续控爪。
- **ROS 2 控制与安全层（`ros2_ws`）**：
  - 统一 `config/sides.yaml` 作为左右映射与轴序唯一配置源（驱动层按硬件侧命名，录制与界面显式区分硬件侧与操作者视角）。
  - `safety_supervisor` 安全状态机（`OFFLINE → READY → ARMED → TELEOP / RECORDING`，任意状态可触发 `ESTOP_LATCHED` 急停锁存，需人工确认复位），集成心跳看门狗、跟随误差/软限位/温度联锁。
- **数据采集与质检（LeRobot v3）**：
  - 统一 30 Hz 时间对齐录制，保持与旧平台 `appstation.dual_arm.operator_sides.v2` 特征定义一致（便于新旧数据混合训练），并旁路保存 `encoder_raw/` 等原始记录与 episode 质检结果。
- **Web 操作界面（`web`）**：
  - React 18 + TypeScript + FastAPI 原生网关（默认端口 `8080`），提供总览、数据录制、数据集查看与管理、系统与设备设置（运动控制、安全与力觉、遥操作、视觉、系统连接）等页面；已预构建静态资源至 `web/dist`，部署机无需安装 Node.js。
- **无硬件全栈仿真**：内置串口虚拟模拟器与假 PICO 信号源，可在无真机环境下启动完整 ROS 2 节点与 Web 界面进行联调和演示。

## 版本更新说明（V20261209，基于 V20261206）

在 `V20261206` 基线版本上，本次主要完成了本地一键启动封装以及面向高分工业屏（含 4K 原生缩放）的前端全屏适配与多页排版重构：

- **一键启动脚本与桌面快捷按键**：
  - 项目根目录新增 `start_station.sh`（默认以无硬件仿真模式启动并自动打开浏览器，支持 `--real` 切换真机模式、`--port` 指定端口、`--no-browser` 静默启动；已运行时直接打开网页避免端口冲突，退出时向子进程组广播 `SIGINT` 干净关闭全部 ROS 2 节点）以及图形界面快捷启动文件 `一键启动_MicroMani.desktop`（右键支持直接以真机模式启动）。
- **主界面全部 4 路相机预览**：
  - 首页「全局硬件状态」改为并排显示 **显微相机（`microscope`）+ 全局相机（`global`）** 两路预览，下方双臂卡片各自保留 **左腕 / 右腕相机** 预览，打开首页即可同时查看全部 4 路画面。
  - `CameraPreview` 新增全屏预览切换（显微全屏自动切至 `1920` 宽高清流）、后端 `camera_info` 真实分辨率读取及未连接/无信号时的兜底占位，避免未接硬件时画面区域消失。
- **全屏最大化适配与消除子区域滚动条**：
  - 主页与录制页在桌面最大化窗口下按 `100dvh` 弹性铺满整个视口，轴位置与六维力曲线支持自适应容器高度重绘，兼容 `1080p`、`2K` 与 `4K（3840×2160）` 屏幕。
  - 移除顶栏状态、左侧导航、底部状态栏、数据集浏览栏、参数表及日志筛选等子区域的内部滚动条，提升工控操作稳定性。
- **工业级字号放大与录制 / 数据集 / 设置页排版重构**：
  - 全站采用响应式 `clamp()` 统一放大标题、导航、标签页、按钮、输入框、表格及实时读数字号，提升远距离可读性。
  - **录制页**：4 路相机统一 `16:9` 比例并底边齐平、放宽右侧监控栏并自动撑满高度、增大数据集输入栏、流程步进条、主操作按钮及大号统计卡片。
  - **数据集页**：拉宽左侧数据集列表栏并使左右工作区撑满视口高度，优化无数据时的空态引导。
  - **设置页**：重构「系统连接」（左节点表 + 右快照与录制参数）、「运动控制」（左手动控制 + 右动作记忆，手动控制底部工作原点与夹爪并排）、「遥操作」（映射参数与夹爪驱动参数双栏）的宽屏布局，消除超宽单列空白，并将参数表改为整宽排版。
- **测试与静态产物同步**：
  - 新增主界面 4 路相机预览与跳转单测（前端 37 个测试文件 / 245 项测试全通过），重新构建并同步更新 `web/dist/`。

## 目录结构

| 路径 | 说明 |
| --- | --- |
| `start_station.sh` & `一键启动_MicroMani.desktop` | 一键启动脚本与图形界面快捷按键（默认仿真模式并自动打开 Web 界面，支持 `--real` 切换真机） |
| `hwlib/micromani_hw/` | 纯 Python 硬件协议库、控制/安全/遥操作运行时、相机共享内存与 V4L2 控制、LeRobot 录制核心、FastAPI Web 网关与设备模拟器 |
| `ros2_ws/src/micromani_msgs/` | 自定义 ROS 2 消息（`ArmState`、`GripperState`、`ForceStatus`、`XrState`、`SafetyStatus` 等）与服务定义 |
| `ros2_ws/src/micromani_drivers/` | ROS 2 节点实现（`mc600_node`、`pgea_node`、`hkvl_node`、`camera_node`、`pico_bridge`、`teleop_mapper`、`safety_supervisor`、`recorder`、`web_gateway`）及一键启动脚本 `station.launch.py` |
| `web/frontend/` & `web/dist/` | React + Vite + TypeScript Web 前端源码及构建产物 |
| `config/` | 平台配置文件（`sides.yaml` 等，定义硬件端口、左右映射、轴序、软限位、相机及节点参数） |
| `tools/` | 无硬件整站演示（`sim_station.py`）、虚拟串口模拟器（`sim_serial.py`）、MC600/PGEA 真机探底脚本、串口枚举、udev 规则模板与 LeRobot 写入进程 |
| `tests/` | Python 单元测试、协议黄金帧校验、pty 端到端与 ROS 节点测试 |
| `docs/` | 设计决策、坐标与轴序契约、MC600 协议反编译依据、PICO 4 接入与 Web 界面说明 |

## 快速开始

### 1. 环境与测试

```bash
cd ~/Projects/micromani_station
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash
source .venv/bin/activate

# 运行后端 / 协议 / ROS 节点测试
python -m pytest

# 运行前端类型检查、规范检查与单测（需 Node.js）
cd web/frontend && npm run typecheck && npm run lint && npm test
```

### 2. 无硬件全栈演示

启动 6 个虚拟串口模拟器（MC600×2、PGEA×2、HKVL×2）+ 假 PICO + 全部 ROS 2 节点与 Web 网关：

```bash
# 方式一：一键启动（自动加载 ROS 2 环境并打开浏览器；桌面文件管理器也可直接双击 一键启动_MicroMani.desktop）
./start_station.sh

# 方式二：手动命令启动
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash
.venv/bin/python tools/sim_station.py
```

启动后在浏览器访问 `http://127.0.0.1:8080/`（局域网可访问本机 IP:8080）。可选参数如 `--port 8090`、`--no-browser`（或向 `sim_station.py` 透传 `--no-xr`）；接好真机后可执行 `./start_station.sh --real`。

### 3. 真机运行与硬件探底

```bash
# 0. 首次配置串口权限（配置后需重新登录）
sudo usermod -aG dialout $USER

# 1. 枚举串口与序列号，按需配置 tools/udev/99-micromani.rules.template
python tools/list_serial.py

# 2. MC600 与 PGEA 真机探底（先只读核对，再小行程运动验证，报告输出至 reports/）
python tools/mc600_probe.py --port /dev/ttyUSB0
python tools/mc600_probe.py --port /dev/ttyUSB0 --allow-motion --axis 0 --dist 0.05
python tools/pgea_probe.py --port /dev/ttyUSB1
python tools/pgea_probe.py --port /dev/ttyUSB1 --allow-motion

# 3. 核对并填写 config/sides.yaml 后启动整站
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash
ros2 launch micromani_drivers station.launch.py config:=$(pwd)/config/sides.yaml
```

> **安全提示**：Web 网关无内置鉴权，仅建议在实验室内网使用；远程访问请通过 SSH 端口转发或 VPN。

## 实机联调待核实项

当前软件与全栈仿真基线已完成验证，真机到位后需重点核对：

- MC600 实际固件帧格式（旧版帧 / M4 帧，探底脚本自动识别）及“运动中改目标”能力
- MC600 `0xF4` 子指令与 `0xF3` 群组帧字节布局（使用 `--test-group-frame` 核对）
- `SIGNAL_LEVEL`（参数 7）表示方式与 `0xFB` 功能使能在 M4 帧中的子指令号
- PGEA-2-10 寄存器表实机一致性验证
- `config/sides.yaml` 中的串口 udev 绑定、相机 `/dev/v4l/by-id` 绑定、物理轴序/方向与 PICO 坐标系标定

## 相关文档

- [需求与设计决策](docs/需求与设计决策.md)
- [坐标与轴序契约](docs/坐标与轴序契约.md)
- [MC600 协议反编译依据](docs/MCC6DLL_decompile.md)
- [PICO 4 接入说明（XRoboToolkit）](docs/PICO4_XRoboToolkit.md)
- [Web 操作界面说明](docs/Web界面.md)
