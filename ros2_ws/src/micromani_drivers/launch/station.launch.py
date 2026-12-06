"""一键起新平台控制层：mc600_node×N、pgea_node×N、hkvl_node×N、safety_supervisor、pico_bridge、teleop_mapper、camera_node、recorder、web_gateway。

用法（先 source ROS 与 ros2_ws/install，并激活项目 venv）：
    ros2 launch micromani_drivers station.launch.py config:=/home/nkj/Projects/micromani_station/config/sides.yaml
可选：teleop:=false（不起 pico_bridge 与 teleop_mapper，例如只做手动点动 / 探底）；
      web:=false（不起 Web 网关）；web_port:=8080；
      cameras:=false（不起相机节点）；recorder:=auto|true|false（录制节点；auto = 仓库里有 .venv-lerobot 就起）、dataset:=<名称>（启动即打开）。

全部参数来自 config/sides.yaml（左右与轴映射只在那里定义一次）。配置所在仓库的 hwlib 会自动加入
launch 进程与各节点的 PYTHONPATH，不要求把 micromani_hw 装进 venv；仓库 .venv 的 site-packages（xrobotoolkit-sdk、
fastapi、uvicorn）也会加入节点的 PYTHONPATH（ros2 的入口脚本用系统 python3，激活 venv 并不会生效）。
"""
from __future__ import annotations

import os
import sys
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def safety_params(cfg, teleop: bool) -> dict:
    """R-09：teleop:=false（台架：不起 pico_bridge）时不要求 PICO 心跳，免得常驻“PICO 无数据”告警。"""
    p = dict(cfg.safety_params())
    if not teleop:
        p["require_xr"] = False
    return p


def _setup(context, *_args, **_kwargs):
    cfg_path = Path(LaunchConfiguration("config").perform(context) or os.environ.get("MICROMANI_CONFIG", "")).expanduser()
    if not cfg_path.is_file():
        raise RuntimeError(f"找不到配置文件：{cfg_path}（用 config:=<仓库>/config/sides.yaml 或环境变量 MICROMANI_CONFIG）")
    hwlib = cfg_path.resolve().parent.parent / "hwlib"
    if str(hwlib) not in sys.path:
        sys.path.insert(0, str(hwlib))
    from micromani_hw.config import load      # noqa: PLC0415  （依赖上面的 sys.path）

    cfg = load(cfg_path)
    repo = cfg_path.resolve().parent.parent
    venv_site = sorted((repo / ".venv" / "lib").glob(f"python{sys.version_info.major}.{sys.version_info.minor}/site-packages"))
    paths = [str(hwlib), *map(str, venv_site), os.environ.get("PYTHONPATH", "")]
    env = {"PYTHONPATH": os.pathsep.join(p for p in paths if p)}
    actions = []
    for hw, arm in cfg.arms.items():
        actions.append(Node(package="micromani_drivers", executable="mc600_node", name=f"mc600_{hw}",
                            parameters=[cfg.mc600_params(hw)], additional_env=env, output="screen"))
        if arm.pgea is not None:
            actions.append(Node(package="micromani_drivers", executable="pgea_node", name=f"pgea_{hw}",
                                parameters=[cfg.pgea_params(hw)], additional_env=env, output="screen"))
    teleop = LaunchConfiguration("teleop").perform(context).lower() in ("1", "true", "yes")
    actions.append(Node(package="micromani_drivers", executable="safety_supervisor", name="safety_supervisor",
                        parameters=[safety_params(cfg, teleop)], additional_env=env, output="screen"))
    if teleop:
        actions.append(Node(package="micromani_drivers", executable="pico_bridge", name="pico_bridge",
                            parameters=[cfg.nodes.get("pico_bridge", {})], additional_env=env, output="screen"))
        actions.append(Node(package="micromani_drivers", executable="teleop_mapper", name="teleop_mapper",
                            parameters=[cfg.teleop_params()], additional_env=env, output="screen"))
    if LaunchConfiguration("force_sim").perform(context).lower() in ("1", "true", "yes"):
        actions.append(Node(package="micromani_drivers", executable="force_sim", name="force_sim",
                            parameters=[{"sides": list(cfg.arms)}], additional_env=env, output="screen"))
    else:                                                  # 真机 / pty 模拟：HKVL 节点（与 force_sim 二选一，话题相同）
        for hw, arm in cfg.arms.items():
            if arm.hkvl is not None:
                actions.append(Node(package="micromani_drivers", executable="hkvl_node", name=f"hkvl_{hw}",
                                    parameters=[cfg.hkvl_params(hw)], additional_env=env, output="screen"))
    if (LaunchConfiguration("cameras").perform(context).lower() in ("1", "true", "yes")
            and any(c.connected for c in cfg.cameras.values())):
        actions.append(Node(package="micromani_drivers", executable="camera_node", name="camera_node",
                            parameters=[{"config": str(cfg_path.resolve())}], additional_env=env, output="screen"))
    rec = LaunchConfiguration("recorder").perform(context).lower()
    rec_on = rec in ("1", "true", "yes") or (rec == "auto" and (repo / ".venv-lerobot" / "bin" / "python").exists())
    if rec_on:
        params = {"config": str(cfg_path.resolve()), **cfg.nodes.get("recorder", {})}
        for k in ("dataset", "dataset_root"):
            v = LaunchConfiguration(k).perform(context)
            if v:
                params[k] = v
        actions.append(Node(package="micromani_drivers", executable="recorder", name="recorder",
                            parameters=[params], additional_env=env, output="screen"))
    if LaunchConfiguration("web").perform(context).lower() in ("1", "true", "yes"):
        web = {"config": str(cfg_path.resolve()), "static_dir": str(repo / "web" / "dist"),
               "port": int(LaunchConfiguration("web_port").perform(context)), "recording_available": rec_on,
               **cfg.nodes.get("web_gateway", {})}
        actions.append(Node(package="micromani_drivers", executable="web_gateway", name="web_gateway",
                            parameters=[web], additional_env=env, output="screen"))
    return actions


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value="", description="config/sides.yaml 的路径"),
        DeclareLaunchArgument("teleop", default_value="true", description="是否启动 pico_bridge 与 teleop_mapper"),
        DeclareLaunchArgument("web", default_value="true", description="是否启动 Web 网关"),
        DeclareLaunchArgument("web_port", default_value="8080", description="Web 界面端口"),
        DeclareLaunchArgument("force_sim", default_value="false", description="无硬件演示：起六维力模拟节点（代替 hkvl_node）"),
        DeclareLaunchArgument("cameras", default_value="true", description="起相机节点（sides.yaml 里有已接入的相机时）"),
        DeclareLaunchArgument("recorder", default_value="auto", description="录制节点：auto / true / false"),
        DeclareLaunchArgument("dataset", default_value="", description="录制节点启动即打开的数据集名称"),
        DeclareLaunchArgument("dataset_root", default_value="", description="数据集根目录（默认 ~/micromani_datasets）"),
        OpaqueFunction(function=_setup),
    ])
