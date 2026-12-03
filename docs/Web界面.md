# Web 操作界面（M5）

## 打开方式

- **真机**：`ros2 launch micromani_drivers station.launch.py config:=<仓库>/config/sides.yaml`（默认同时起 `web_gateway`），浏览器打开 `http://<kj-ubuntu 的 IP>:8080/`。端口：`web_port:=8090`；不要网页：`web:=false`。
- **无硬件演示**：`.venv/bin/python tools/sim_station.py`（4 个 pty 模拟器 + 假 PICO + 全部节点 + 网页），同样打开 `:8080`。
- 网关无鉴权，只适合实验室内网；远程查看请走 SSH 端口转发 / VPN，不要直接暴露到公网。

## 架构

```
浏览器（React，web/dist 静态页）
   │  GET /api/config · WS /ws（10 Hz 状态快照） · POST /api/...（白名单 Trigger 服务）
web_gateway 节点（rclpy 薄壳 + micromani_hw.web.gateway 的 FastAPI 应用，uvicorn 跑在独立线程）
   │  订阅 /safety/status /teleop/status /pico/state /<hw>/arm/state /<hw>/gripper/state
   │  调用 /safety/* /<hw>/gripper/* /<hw>/arm/stop
safety_supervisor · mc600_node×2 · pgea_node×2 · pico_bridge · teleop_mapper
```

- 网关**不直接发运动指令**，只调用白名单里的 `std_srvs/Trigger` 服务；状态机约束、急停锁存、限位都仍由 `safety_supervisor` 与驱动执行。界面上的按钮只是这些服务的入口。
- 左右按**操作者视角**排列（左列 = 操作者左手 → 硬件右臂），映射来自 `config/sides.yaml`，前端不硬编码。
- 轴表显示语义轴（X Y Z Roll Pitch Yaw）：`语义值 = axis_sign × 物理轴[axis_map]`；软限位条从 0 向两侧填充，距边界 5% 以内变橙色；跟随误差超过 `safety_supervisor.following_error_limit` 一半变橙、超过变红。
- 状态超过 1 s 未更新标为“数据过期”。

## 功能

| 区域 | 内容 |
| --- | --- |
| 顶栏 | 网关连接、安全状态、按状态出现的操作（使能 / 开始遥操作 / 失能 / 停止遥操作 / 复位急停）、**急停（Esc 键）** |
| 故障横幅 | 急停来源与 `active_faults` |
| 每只手一列 | 遥操作条（离合、旋转、不跟随原因）；滑台六轴（指令 / 编码器 / 跟随误差 / 软限位）、停止；夹爪开口、状态、温度与热保护、夹持力、电流、初始化 / 使能 / 断使能 / 清错、遥操作是否已对位接管 |
| 右栏 | PICO（连接、档位、映射频率、两手跟踪 / 扳机 / 握持 / 按键）、显微画面占位（M2）、事件日志（状态切换、故障出现 / 解除、设备上下线、每次操作结果） |

“开始录制”在录制节点（M4）接入前保持禁用（`web_gateway` 参数 `recording_available`）。

## 开发

```bash
cd web/frontend
npm install --registry=https://registry.npmmirror.com
npm run dev        # http://127.0.0.1:5173/，/api 与 /ws 代理到 8080 的网关
npm run build      # 输出到 web/dist（已提交，运行机器上不需要 node）
```
