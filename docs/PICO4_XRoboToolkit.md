# PICO 4 接入：XRoboToolkit（现成方案）

新平台不自己写 PICO 端程序，直接用 PICO 官方开源的 **XRoboToolkit**（字节跳动 / PICO，Apache-2.0 / MIT），
已在 NVIDIA GR00T、Teleopit、RoboVerse 等项目中用于 PICO 4 / PICO 4 Ultra 遥操作。

```
PICO 4（XRoboToolkit App） ──同一局域网 Wi-Fi──▶ kj-ubuntu：XRoboToolkit-PC-Service
        ──▶ xrobotoolkit_sdk（Python，pip 包）──▶ pico_bridge 节点 ──▶ /pico/state ──▶ teleop_mapper
```

我们自己的代码只有 `pico_bridge`（读 SDK → 发 `/pico/state`，约 100 行）；离合、档位、滤波、安全都在已有节点里。

## 安装（一次性，需要 KJ 在 kj-ubuntu 本机操作）

1. **PC 服务**（需要 sudo）：下载 Ubuntu 22.04 的 deb 并安装
   - <https://github.com/XR-Robotics/XRoboToolkit-PC-Service/releases> → `XRoboToolkit_PC_Service_1.0.0_ubuntu_22.04_amd64.deb`
   - `sudo dpkg -i XRoboToolkit_PC_Service_1.0.0_ubuntu_22.04_amd64.deb`
   - 运行：`/opt/apps/roboticsservice/runService.sh`（或双击桌面图标）
2. **Python SDK**（装进项目 venv，不需要 sudo）：
   - `cd ~/Projects/micromani_station && .venv/bin/pip install xrobotoolkit-sdk`
   - 自带预编译库（cp310-abi3），不需要编译。
3. **头显 App**：PICO 开发者模式 → 安装 <https://github.com/XR-Robotics/XRoboToolkit-Unity-Client/releases> 的 APK
   - 方式一：PICO 浏览器直接下载 APK 安装；方式二：`adb install XRoboToolkit-PICO-*.apk`（kj-ubuntu 需 `sudo apt install adb`）。
   - 官方测试机型为 PICO 4 Ultra；第三方项目（Teleopit）注明 PICO 4 也可用。**首次在我们的 PICO 4 上验证**（B-22）。
4. 头显与 kj-ubuntu 连同一局域网，先启动 PC 服务，再在头显里打开 XRoboToolkit App（选控制器模式）。

## 运行与自检

```bash
source /opt/ros/humble/setup.bash && source ros2_ws/install/setup.bash && source .venv/bin/activate
ros2 run micromani_drivers pico_bridge                                   # 单独看数据
ros2 topic hz /pico/state && ros2 topic echo /pico/state --once
ros2 launch micromani_drivers station.launch.py config:=$PWD/config/sides.yaml   # 整套
```

不戴头显也能把整条链路跑起来：`ros2 run micromani_drivers pico_bridge --ros-args -p sdk_module:=micromani_hw.xr_sim`
（假 SDK：左手握持键按下、X 方向 ±1 mm 慢摆）。

## 字段对应

| XRoboToolkit | `/pico/state`（XrController） |
| --- | --- |
| `get_{left,right}_controller_pose()` → `[x,y,z,qx,qy,qz,qw]`（OpenXR 世界系，m） | `pose`；四元数模长≈1 才算 `tracked` |
| `get_{left,right}_trigger()` | `trigger`（→ 夹爪开口） |
| `get_{left,right}_grip()` | `grip`（→ 离合） |
| `get_{left,right}_axis()` | `joystick`（→ 点动） |
| `get_X_button()` / `get_A_button()` | 左 / 右 `primary_button`（→ 档位循环） |
| `get_Y_button()` / `get_B_button()` | 左 / 右 `secondary_button`（→ 按住旋转） |
| `get_{left,right}_menu_button()`、`get_{left,right}_axis_click()` | `menu_button`、`joystick_click` |
| `get_time_stamp_ns()` | 只在前进时发布；0.5 s 不前进 → `connected=false` |

OpenXR 世界系为 Y 向上、−Z 向前、右手系；到各臂语义系的旋转矩阵在 `config/sides.yaml` 的 `left_frame / right_frame` 里标定（B-20）。
