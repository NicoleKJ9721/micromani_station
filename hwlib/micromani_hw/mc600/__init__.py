"""MC600 六轴运动控制器（串口）。"""
from . import protocol
from .client import AxisState, MC600Client, MC600Error, detect_codec

__all__ = ["protocol", "AxisState", "MC600Client", "MC600Error", "detect_codec"]
