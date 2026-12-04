#!/usr/bin/env python3
"""无硬件演示：6 个 pty 模拟器（MC600×2、PGEA×2、HKVL×2，硬件右臂每 15 s 一次 Fz 尖峰）+ 假 PICO + 整套 ROS 节点 + Web 界面。

用法（先 source /opt/ros/humble/setup.bash 和 ros2_ws/install/setup.bash）：
    .venv/bin/python tools/sim_station.py            # 浏览器打开 http://<本机>:8080/
    .venv/bin/python tools/sim_station.py --port 8090 --no-xr
录制：仓库有 .venv-lerobot 时自动起录制节点；模拟数据写到 ~/micromani_datasets_sim（与真机数据分开）。
相机：global 用本机摄像头（--webcam，默认 /dev/video0，不存在则合成画面），其余三路合成画面（显微降到 1280×720）。
Ctrl-C 一次即全部退出。配置取 config/sides.yaml，只把串口换成模拟器、PICO SDK 换成 micromani_hw.xr_sim。
"""
from __future__ import annotations

import argparse
import signal
import subprocess
import sys
import tempfile
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]


def start_sim(*args: str) -> tuple[subprocess.Popen, str]:
    proc = subprocess.Popen([sys.executable, str(ROOT / "tools" / "sim_serial.py"), *args], stdout=subprocess.PIPE, text=True)
    line = proc.stdout.readline()
    if "ready on" not in line:
        raise RuntimeError(f"模拟器启动失败：{line}")
    return proc, line.split("ready on ")[1].split()[0]


def main() -> int:
    signal.signal(signal.SIGINT, signal.default_int_handler)    # 后台启动时 SIGINT 被继承为忽略；恢复，子进程也随之恢复默认
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", type=int, default=8080, help="Web 界面端口")
    ap.add_argument("--no-xr", action="store_true", help="不起假 PICO（teleop:=false）")
    ap.add_argument("--dataset-root", default="~/micromani_datasets_sim", help="模拟录制的数据集根目录")
    ap.add_argument("--webcam", default="/dev/video0", help="global 相机用的本机摄像头（空 = 也用合成画面）")
    args = ap.parse_args()

    sims: list[subprocess.Popen] = []
    work = Path(tempfile.mkdtemp(prefix="micromani_sim_"))
    try:
        cfg = yaml.safe_load((ROOT / "config" / "sides.yaml").read_text(encoding="utf-8"))
        for hw in ("hw_left", "hw_right"):
            p, port = start_sim("mc600")
            sims.append(p)
            cfg["arms"][hw]["mc600"].update(port=port, codec="m4")
            p, port = start_sim("pgea")
            sims.append(p)
            cfg["arms"][hw]["pgea"]["port"] = port
            p, port = start_sim("hkvl", "--seed", str(len(sims)), "--spike-period", "15" if hw == "hw_right" else "0")
            sims.append(p)
            cfg["arms"][hw].setdefault("hkvl", {})["port"] = port
        cfg["nodes"]["pico_bridge"]["sdk_module"] = "micromani_hw.xr_sim"
        cfg["nodes"].setdefault("recorder", {})["dataset_root"] = str(Path(args.dataset_root).expanduser())
        cams = cfg.setdefault("cameras", {})                  # 相机：global 用本机摄像头（有的话），其余合成画面
        for key, (w, h) in {"microscope": (1280, 720), "global": (640, 480), "wrist_left": (640, 480),
                            "wrist_right": (640, 480)}.items():
            cams[key] = {**cams.get(key, {}), "device": "sim", "width": w, "height": h, "fps": 30, "record": True}
        if args.webcam and Path(args.webcam).exists():
            cams["global"]["device"] = args.webcam
        (work / "config").mkdir()
        for d in ("hwlib", "web", ".venv", ".venv-lerobot", "tools"):   # launch 按“配置所在仓库”找这些目录
            if (ROOT / d).exists():
                (work / d).symlink_to(ROOT / d)
        cfg_path = work / "config" / "sides.yaml"
        cfg_path.write_text(yaml.safe_dump(cfg, allow_unicode=True), encoding="utf-8")
        cmd = ["ros2", "launch", "micromani_drivers", "station.launch.py", f"config:={cfg_path}",
               f"web_port:={args.port}", f"teleop:={'false' if args.no_xr else 'true'}"]
        print(f"[sim_station] 模拟器已就绪；Web 界面：http://127.0.0.1:{args.port}/", flush=True)
        launch = subprocess.Popen(cmd)
        try:
            return launch.wait()
        except KeyboardInterrupt:                              # 终端 Ctrl-C 已同时发给 launch，不再重复转发
            try:
                return launch.wait(timeout=20)
            except subprocess.TimeoutExpired:
                launch.send_signal(signal.SIGTERM)
                return launch.wait()
    finally:
        for p in sims:
            p.terminate()


if __name__ == "__main__":
    sys.exit(main())
