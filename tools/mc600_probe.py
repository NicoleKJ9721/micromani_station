#!/usr/bin/env python3
"""MC600 硬件探底脚本。

默认只读：识别帧格式、读 CPU ID / 位置 / 编码器 / 全部轴参数、测通信频率。
加 --allow-motion 后，对指定的单个轴做小行程运动测试（默认 0.05 个控制器单位）：
  1. 单次绝对运动：编码器是否跟随、编码器当量是否与参数一致
  2. 运动中改目标：决定“与旧平台一致的增量跟随”能否直接实现（头号风险）
  3. 运动中改速度（手动子指令 0x05）
  4. 按 30/50/100 Hz 连续下发目标并回读位置：可达频率、被拒次数、跟随滞后
任何异常或 Ctrl-C 都会对该轴急停。

示例：
  python tools/mc600_probe.py --port /dev/ttyUSB0
  python tools/mc600_probe.py --port /dev/ttyUSB0 --allow-motion --axis 0 --dist 0.05
"""
from __future__ import annotations

import argparse
import math
import sys
import time

from _probe_common import Report, bench, confirm

from micromani_hw.mc600 import MC600Client, detect_codec
from micromani_hw.mc600 import protocol as p
from micromani_hw.transport import SerialTransport


def wait_done(c: MC600Client, axis: int, timeout_s: float, trace: list | None = None) -> bool:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        st = c.read_state()
        if trace is not None:
            trace.append((round(time.monotonic(), 4), st.cmd_pos[axis], st.encoder[axis]))
        if not st.axis_running(axis):
            return True
        time.sleep(0.01)
    return False


def single_move(c: MC600Client, axis: int, start: float, dist: float, vel: float, enc_equiv: float) -> dict:
    enc0 = c.read_encoders()[axis]
    t0 = time.monotonic()
    c.move_abs(axis, start + dist, vel)
    trace: list = []
    done = wait_done(c, axis, timeout_s=abs(dist / vel) * 3 + 2, trace=trace)
    st = c.read_state()
    d_pos = st.cmd_pos[axis] - start
    d_enc = st.encoder[axis] - enc0
    return {
        "done": done,
        "elapsed_s": round(time.monotonic() - t0, 3),
        "expected_s": round(abs(dist / vel), 3),
        "delta_cmd_pos": d_pos,
        "delta_encoder_counts": d_enc,
        "encoder_equiv_param": enc_equiv,
        "encoder_implied_equiv": (d_pos / d_enc) if d_enc else None,
        "trace_tail": trace[-5:],
    }


def retarget_test(c: MC600Client, axis: int, start: float, dist: float) -> dict:
    vel = abs(dist) / 1.0                      # 原运动约 1 s
    c.move_abs(axis, start + dist, vel)
    time.sleep(0.3)
    new_target = start + 0.6 * dist
    resp = c.move_abs(axis, new_target, vel, check=False)
    trace: list = []
    done = wait_done(c, axis, timeout_s=4.0, trace=trace)
    final = c.read_positions()[axis]
    tol = max(1e-4, 0.02 * abs(dist))
    if resp.status == 0x01:
        verdict = "拒收：运动中回 0x01（系统正在运行中）→ 增量跟随需改为“等上一段完成”或速度模式"
    elif resp.ok and abs(final - new_target) <= tol:
        verdict = "支持：运动中可直接改目标 → 可按旧平台方式做增量位置跟随"
    elif resp.ok and abs(final - (start + dist)) <= tol:
        verdict = "回包成功但新目标未生效（被忽略）→ 需改用其他指令"
    else:
        verdict = f"异常：status={resp.describe()} final={final:.6f}"
    return {"response": resp.describe(), "new_target": new_target, "final": final, "done": done,
            "trace_tail": trace[-5:], "verdict": verdict}


def change_speed_test(c: MC600Client, axis: int, start: float, dist: float) -> dict:
    vel = abs(dist) / 1.0
    t0 = time.monotonic()
    c.move_abs(axis, start + dist, vel)
    time.sleep(0.2)
    resp = c.change_motion(axis, vel * 3.0, check=False)
    done = wait_done(c, axis, timeout_s=4.0)
    elapsed = time.monotonic() - t0
    # 不改速约 1.0 s；改速生效约 0.2 + 0.8/3 ≈ 0.47 s
    effective = resp.ok and elapsed < 0.8
    return {"response": resp.describe(), "elapsed_s": round(elapsed, 3), "done": done,
            "verdict": "运动中改速度生效" if effective else ("回包成功但耗时未缩短" if resp.ok else "不支持/被拒")}


def stream_test(c: MC600Client, axis: int, start: float, amp: float, hz: float, seconds: float = 2.0) -> dict:
    f = 0.5                                    # 0.5 Hz 余弦往返
    vmax = abs(amp) * math.pi * f
    stream_vel = max(vmax * 3.0, 1e-6)
    period = 1.0 / hz
    statuses: dict[str, int] = {}
    lags: list[float] = []
    ticks = 0
    t0 = time.monotonic()
    next_t = t0
    while True:
        now = time.monotonic()
        t = now - t0
        if t > seconds:
            break
        desired = start + amp * (1 - math.cos(2 * math.pi * f * t)) / 2
        resp = c.move_abs(axis, desired, stream_vel, check=False)
        statuses[f"0x{resp.status:02X}"] = statuses.get(f"0x{resp.status:02X}", 0) + 1
        pos = c.read_positions()[axis]
        lags.append(abs(desired - pos))
        ticks += 1
        next_t += period
        sleep = next_t - time.monotonic()
        if sleep > 0:
            time.sleep(sleep)
    achieved = ticks / (time.monotonic() - t0)
    c.move_abs(axis, start, stream_vel, check=False)
    wait_done(c, axis, timeout_s=3.0)
    return {"target_hz": hz, "achieved_hz": round(achieved, 1), "statuses": statuses,
            "max_tracking_error": max(lags) if lags else None,
            "mean_tracking_error": (sum(lags) / len(lags)) if lags else None}


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", required=True)
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--codec", choices=["auto", "m4", "legacy"], default="auto")
    ap.add_argument("--samples", type=int, default=200, help="通信计时的重复次数")
    ap.add_argument("--out", default=None, help="报告 JSON 路径（默认 reports/mc600_probe_时间.json）")
    ap.add_argument("--allow-motion", action="store_true", help="允许运动测试（会让轴移动）")
    ap.add_argument("--axis", type=int, default=0, help="运动测试轴 0–5 = X Y Z A B C")
    ap.add_argument("--dist", type=float, default=0.05, help="运动测试行程（控制器单位，默认 0.05）")
    ap.add_argument("--max-dist", type=float, default=1.0, help="行程安全上限")
    ap.add_argument("--stream-hz", default="30,50,100")
    ap.add_argument("--yes", action="store_true", help="跳过运动确认（仅用于模拟器/自动测试）")
    args = ap.parse_args()

    rep = Report("mc600_probe", args.out)
    rep.data["args"] = vars(args)
    t = SerialTransport(args.port, args.baud)
    try:
        codec = detect_codec(t) if args.codec == "auto" else (p.M4Codec() if args.codec == "m4" else p.LegacyCodec())
        if codec is None:
            rep.verdict("帧格式", "两种帧格式都没有回包：检查端口、波特率、接线，或控制器是否上电")
            rep.save()
            return 2
        rep.verdict("帧格式", codec.name)
        c = MC600Client(t, codec)

        info = {"cpu_id": [hex(v) for v in c.read_cpu_id()]}
        st = c.read_state()
        info.update(cmd_pos=st.cmd_pos, encoder=st.encoder, run_state=hex(st.run_state), inputs=hex(c.read_inputs()))
        rep.section("当前状态", info)

        params, errors = c.dump_params()
        rep.section("轴参数", params)
        if errors:
            rep.section("参数读取错误", errors)

        timing = {
            "query_all_pos": bench(c.read_positions, args.samples),
            "query_all_encoder": bench(c.read_encoders, args.samples),
            "query_run_state": bench(c.read_run_state, args.samples),
            "read_state_full(位置+编码器+运行状态)": bench(c.read_state, args.samples // 2),
        }
        rep.section("通信计时", timing)
        full = timing["read_state_full(位置+编码器+运行状态)"].get("max_rate_hz", 0)
        rep.verdict("单臂状态回读上限", f"{full} Hz（数据集 30 Hz 需 ≥30；加上运动指令后会再降低）")

        if args.allow_motion:
            axis = args.axis
            if not 0 <= axis < p.NUM_AXES or abs(args.dist) > args.max_dist:
                print("轴号或行程超出安全范围", file=sys.stderr)
                return 2
            start = st.cmd_pos[axis]
            if not confirm(f"将对 {p.AXIS_NAMES[axis]} 轴（当前 {start:.6f}）做 ±{args.dist} 范围内的运动测试，"
                           f"请确认机构周围无干涉、急停可用。", args.yes):
                rep.save()
                return 1
            enc_equiv = params[p.AXIS_NAMES[axis]].get("ENCODER_EQUIV") or 0.0
            try:
                vel = abs(args.dist) / 0.5
                rep.section("1. 单次运动与编码器", single_move(c, axis, start, args.dist, vel, enc_equiv))
                c.move_abs(axis, start, vel); wait_done(c, axis, 5.0)  # noqa: E702
                r = retarget_test(c, axis, start, args.dist)
                rep.section("2. 运动中改目标", r)
                rep.verdict("运动中改目标", r["verdict"])
                c.move_abs(axis, start, vel); wait_done(c, axis, 5.0)  # noqa: E702
                s = change_speed_test(c, axis, start, args.dist)
                rep.section("3. 运动中改速度", s)
                rep.verdict("运动中改速度", s["verdict"])
                c.move_abs(axis, start, vel); wait_done(c, axis, 5.0)  # noqa: E702
                streams = [stream_test(c, axis, start, args.dist, float(h)) for h in args.stream_hz.split(",")]
                rep.section("4. 连续下发目标", streams)
                ok_rates = [s["achieved_hz"] for s in streams if set(s["statuses"]) == {"0x00"}]
                rep.verdict("连续跟随", f"无拒收时最高可达 {max(ok_rates)} Hz" if ok_rates else "各频率下都有拒收，见报告")
            except BaseException:
                c.estop(axis)
                raise
            finally:
                rep.data["final_position"] = c.read_positions()
        rep.save()
        return 0
    finally:
        t.close()


if __name__ == "__main__":
    raise SystemExit(main())
