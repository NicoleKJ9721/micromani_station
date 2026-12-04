"""HKVL-36A 模拟器：按 1 kHz 生成主动上传帧（静态偏置 + 缓变信号 + 噪声，可选周期性 Fz 尖峰）。

供 tools/sim_serial.py hkvl（pty 虚拟串口）与测试使用；输出的是传感器坐标下未去皮的原始值，
所以经过真实节点的去皮 / 方向 / 低通链路后界面上看到的才是“去皮后”的力。
"""
from __future__ import annotations

import math
import random

from micromani_hw.hkvl.protocol import encode_frame


class HkvlSim:
    def __init__(self, seed: int = 0, bias=(0.8, -0.5, 2.1, 0.010, -0.006, 0.003), spike_period_s: float = 0.0,
                 noise: float = 1.0) -> None:
        self.rng = random.Random(seed)
        self.bias = list(bias)
        self.phase = seed * 1.7
        self.spike_period = spike_period_s
        self.noise = noise
        self.still = False                      # True：只有偏置和噪声（去皮测试用）

    def values(self, t: float) -> list[float]:
        g, ph, nz = self.rng.gauss, self.phase, self.noise
        if self.still:
            sig = [0.0] * 6
        else:
            sig = [0.30 * math.sin(0.9 * t + ph), -0.20 + 0.15 * math.sin(0.6 * t + ph),
                   -0.40 + 0.12 * math.sin(1.3 * t + ph), 0.004 * math.sin(1.1 * t + ph),
                   -0.002 + 0.003 * math.sin(0.7 * t + ph), 0.0015 * math.sin(1.9 * t + ph)]
            if self.spike_period > 0:
                d = (t % self.spike_period) - self.spike_period * 0.8
                sig[2] -= 3.2 * math.exp(-(d * d) / (2 * 0.12 ** 2))
        noise = [0.01, 0.01, 0.015, 0.0002, 0.0002, 0.0002]
        return [b + s + g(0, n * nz) for b, s, n in zip(self.bias, sig, noise)]

    def frames(self, t0: float, n: int, dt: float = 0.001) -> bytes:
        return b"".join(encode_frame(self.values(t0 + i * dt)) for i in range(n))
