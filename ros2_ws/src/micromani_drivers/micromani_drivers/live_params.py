"""节点参数热更新（B-31）：网页“硬件设置”经 /<节点>/set_parameters 改参数，这里按白名单应用。

用法（在所有 declare_parameter 之后调用）：
    attach_live_params(self, {"translation_gain": lambda v: ..., ...})
白名单外的参数在运行时修改一律拒绝（“需重启节点生效”），避免改了 ROS 参数但实际没生效的假象。
处理函数抛异常 = 拒绝（整批不生效：先全部校验，再逐个应用）。
"""
from __future__ import annotations

from typing import Any, Callable

from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node

Handler = Callable[[Any], None]


def attach_live_params(node: Node, handlers: dict[str, Handler],
                       validators: dict[str, Callable[[Any], None]] | None = None) -> None:
    validators = validators or {}

    def cb(params) -> SetParametersResult:
        for prm in params:
            if prm.name not in handlers:
                return SetParametersResult(successful=False, reason=f"{prm.name} 不支持在线修改（需重启节点生效）")
            try:
                if prm.name in validators:
                    validators[prm.name](prm.value)
            except Exception as exc:  # noqa: BLE001
                return SetParametersResult(successful=False, reason=f"{prm.name}：{exc}")
        for prm in params:
            try:
                handlers[prm.name](prm.value)
            except Exception as exc:  # noqa: BLE001
                return SetParametersResult(successful=False, reason=f"{prm.name} 应用失败：{exc}")
            node.get_logger().info(f"参数在线修改：{prm.name} = {prm.value}")
        return SetParametersResult(successful=True)

    node.add_on_set_parameters_callback(cb)

def positive6(v) -> None:
    if len(v) != 6 or any(float(x) <= 0 for x in v):
        raise ValueError("须为 6 个正数")


def sign6(v) -> None:
    if len(v) != 6 or any(float(x) not in (1.0, -1.0) for x in v):
        raise ValueError("须为 6 个 ±1")


def in_range(lo: float, hi: float):
    def check(v) -> None:
        if not lo <= float(v) <= hi:
            raise ValueError(f"须在 [{lo:g}, {hi:g}]")
    return check
