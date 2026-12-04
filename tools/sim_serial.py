#!/usr/bin/env python3
"""虚拟串口模拟器：创建 pty，把 MC600 / PGEA / HKVL-36A 模拟器挂在上面。

探底脚本和以后的 ROS 驱动节点可以直接打开打印出来的设备路径，像接真机一样测试。

示例：
  python tools/sim_serial.py mc600 --codec m4 --busy-policy reject --link /tmp/sim_mc600
  python tools/sim_serial.py pgea --object-width 400 --link /tmp/sim_pgea
  python tools/sim_serial.py hkvl --seed 1 --spike-period 15        # 1 kHz 主动上传（每 10 ms 一批 10 帧）
"""
from __future__ import annotations

import argparse
import os
import select
import sys
import time
import tty
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "hwlib"))

from micromani_hw.mc600.sim import MC600Sim  # noqa: E402
from micromani_hw.hkvl.sim import HkvlSim  # noqa: E402
from micromani_hw.pgea.sim import PGEASim  # noqa: E402


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("device", choices=["mc600", "pgea", "hkvl"])
    ap.add_argument("--codec", choices=["m4", "legacy"], default="m4")
    ap.add_argument("--busy-policy", choices=["retarget", "reject"], default="retarget",
                    help="MC600 运动中收到新运动指令时的行为（真机待实测）")
    ap.add_argument("--group-layout", choices=["dll84", "doc60", "none"], default="dll84",
                    help="MC600：0xF3 群组帧接受的布局（真机待实测）")
    ap.add_argument("--signal-level-repr", choices=["u32", "float"], default="u32")
    ap.add_argument("--object-width", type=int, default=None, help="PGEA：模拟夹到物体的位置（‰）")
    ap.add_argument("--slave", type=int, default=1)
    ap.add_argument("--latency-ms", type=float, default=1.0, help="每次回包前的模拟处理延迟")
    ap.add_argument("--link", default=None, help="额外创建一个固定路径的符号链接")
    ap.add_argument("--seed", type=int, default=0, help="HKVL：随机种子（左右两侧用不同值）")
    ap.add_argument("--spike-period", type=float, default=0.0, help="HKVL：周期性 Fz 尖峰（s，0 = 无）")
    args = ap.parse_args()

    if args.device == "hkvl":
        return stream_hkvl(args)
    sim = (MC600Sim(codec=args.codec, busy_policy=args.busy_policy, group_layout=args.group_layout,
                    signal_level_repr=args.signal_level_repr) if args.device == "mc600"
           else PGEASim(slave=args.slave, object_width_permille=args.object_width))

    master, slave = os.openpty()
    tty.setraw(slave)
    path = os.ttyname(slave)
    if args.link:
        link = Path(args.link)
        if link.is_symlink() or link.exists():
            link.unlink()
        link.symlink_to(path)
        path = f"{path} -> {link}"
    print(f"[sim] {args.device} ready on {path}", flush=True)

    try:
        while True:
            r, _, _ = select.select([master], [], [], 0.5)
            if not r:
                continue
            data = os.read(master, 4096)
            out = sim.feed(data)
            if out:
                if args.latency_ms > 0:
                    time.sleep(args.latency_ms / 1000.0)
                os.write(master, out)
    except KeyboardInterrupt:
        return 0
    finally:
        if args.link and Path(args.link).is_symlink():
            Path(args.link).unlink()


def stream_hkvl(args) -> int:
    sim = HkvlSim(seed=args.seed, spike_period_s=args.spike_period)
    master, slave = os.openpty()
    tty.setraw(slave)
    path = os.ttyname(slave)
    os.set_blocking(master, False)
    print(f"[sim] hkvl ready on {path}", flush=True)
    t0 = time.monotonic()
    n = 0
    try:
        while True:
            now = time.monotonic() - t0
            due = int(now * 1000) - n                       # 按墙钟补齐到 1 kHz
            if due > 0:
                due = min(due, 200)                         # 读端没在读时不无限堆积
                try:
                    os.write(master, sim.frames(n / 1000.0, due))
                except BlockingIOError:
                    pass
                n += due
            r, _, _ = select.select([master], [], [], 0.01)
            if r:
                try:
                    os.read(master, 4096)                   # 传感器不需要指令；读掉即可
                except OSError:
                    pass
    except KeyboardInterrupt:
        return 0


if __name__ == "__main__":
    raise SystemExit(main())
