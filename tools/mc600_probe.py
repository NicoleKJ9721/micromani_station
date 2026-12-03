#!/usr/bin/env python3
"""MC600 硬件探底脚本。

默认只读：识别帧格式、读 CPU ID / 位置 / 编码器 / 全部轴参数（含 SIGNAL_LEVEL 表示方式）、测通信频率。
加 --allow-motion 后，对指定的单个轴做小行程运动测试：
  1. 单次绝对运动：编码器是否跟随、编码器当量是否与参数一致
  2. 运动中改目标：决定“与旧平台一致的增量跟随”能否直接实现（头号风险）
  3. 按 30/50/100 Hz 连续下发目标并回读位置：可达频率、被拒次数、跟随滞后
可选（需显式开启，且仅限直线轴）：
  --test-change-speed   运动中改速度（0xF4/0x07；绝不使用 0x05/0x06，它们在 6 轴 DLL 中是无终点速度运动）
  --test-group-frame    识别固件接受的 0xF3 群组帧布局（dll84 / doc60），各做一次极小相对位移再退回

限程：按轴类型（直线 / 转台 / ±8° 偏转台）设上限，并用控制器软限位参数二次校验；越界直接拒绝。
任何异常或 Ctrl-C 都会对该轴急停。轴类型按 docs/坐标与轴序契约.md 的默认对应（X/Y/Z 直线，A/B 转台，C 偏转台），
硬件接线核对后如有不同用 --axis-kind 指定。

示例：
  python tools/mc600_probe.py --port /dev/ttyUSB0
  python tools/mc600_probe.py --port /dev/ttyUSB0 --allow-motion --axis 0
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


DEFAULT_AXIS_KIND = ("linear", "linear", "linear", "rotary", "rotary", "tilt")
KIND_DEFAULT_DIST = {"linear": 0.05, "rotary": 0.2, "tilt": 0.1}   # 控制器单位（直线按 mm、旋转按度设计）
KIND_MAX_DIST = {"linear": 0.5, "rotary": 1.0, "tilt": 0.2}


def check_travel(start: float, dist: float, params: dict, axis_name: str) -> str | None:
    """测试区间 [start, start+dist] 必须在控制器软限位内（软限位都为 0 视为未设置，只靠类型上限）。"""
    lo, hi = params[axis_name].get("SOFT_NEG_LIMIT"), params[axis_name].get("SOFT_POS_LIMIT")
    if lo is None or hi is None or (lo == 0 and hi == 0):
        return None
    for x in (start, start + dist):
        if not lo <= x <= hi:
            return f"测试区间 [{start:.4f}, {start + dist:.4f}] 超出软限位 [{lo}, {hi}]"
    return None


def decode_limit_inputs(raw: int) -> dict:
    """INPUT_LO 低 18 位：每轴 3 位（负限位 / 正限位 / 原点），按评审方给出的位序，待真机核实。

    这里只报告原始电平，不判断“是否触发”：有效电平由 SIGNAL_LEVEL 的极性位决定，位序也尚未实测。
    """
    return {name: {"neg": (raw >> (3 * i)) & 1, "pos": (raw >> (3 * i + 1)) & 1, "home": (raw >> (3 * i + 2)) & 1}
            for i, name in enumerate(p.AXIS_NAMES)}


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
    resp = c.change_velocity(axis, vel * 3.0, check=False)    # 0xF4/0x07
    done = wait_done(c, axis, timeout_s=4.0)
    if not done:
        c.estop(axis)
    elapsed = time.monotonic() - t0
    # 不改速约 1.0 s；改速生效约 0.2 + 0.8/3 ≈ 0.47 s
    effective = resp.ok and elapsed < 0.8
    return {"response": resp.describe(), "elapsed_s": round(elapsed, 3), "done": done,
            "verdict": "运动中改速度(0x07)生效" if effective else ("回包成功但耗时未缩短" if resp.ok else "不支持/被拒")}


def group_frame_test(c: MC600Client, axis: int, start: float, dist: float) -> dict:
    """依次用两种布局发一次极小相对 PTP，按回包状态与位置变化判定固件支持哪种。"""
    results = {}
    vel6 = [0.0] * p.NUM_AXES
    vel6[axis] = abs(dist) / 0.5
    for layout in (p.GROUP_LAYOUT_DLL84, p.GROUP_LAYOUT_DOC60):
        if layout == p.GROUP_LAYOUT_DOC60 and axis >= 4:
            results[layout] = "跳过（doc60 只有 4 轴）"
            continue
        dist6 = [0.0] * p.NUM_AXES
        dist6[axis] = dist
        before = c.read_positions()[axis]
        resp = c.group_move(p.GroupCode.REL_PTP, 1 << axis, dist6, vel6, [0.0] * p.NUM_AXES,
                            layout=layout, check=False)
        moved = None
        if resp.ok:
            if not wait_done(c, axis, timeout_s=3.0):
                c.estop(axis)
            moved = c.read_positions()[axis] - before
            c.move_abs(axis, start, vel6[axis])
            wait_done(c, axis, 3.0)
        ok = resp.ok and moved is not None and abs(moved - dist) <= max(1e-4, 0.05 * abs(dist))
        results[layout] = {"response": resp.describe(), "moved": moved, "accepted": ok}
    accepted = [k for k, v in results.items() if isinstance(v, dict) and v["accepted"]]
    results["verdict"] = f"固件接受的群组帧布局：{accepted}" if accepted else "两种布局均未生效，群组帧暂不可用"
    return results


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
    ap.add_argument("--axis-kind", choices=["linear", "rotary", "tilt"], default=None,
                    help="测试轴类型（默认按 X/Y/Z=直线、A/B=转台、C=偏转台）")
    ap.add_argument("--dist", type=float, default=None, help="运动测试行程（控制器单位；默认按轴类型取 0.05/0.2/0.1）")
    ap.add_argument("--test-change-speed", action="store_true", help="测试运动中改速度（0x07，仅直线轴）")
    ap.add_argument("--test-group-frame", action="store_true", help="识别 0xF3 群组帧布局（仅直线轴）")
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
        inputs = c.read_inputs()
        info.update(cmd_pos=st.cmd_pos, encoder=st.encoder, run_state=hex(st.run_state), inputs=hex(inputs))
        rep.section("当前状态", info)
        limits = decode_limit_inputs(inputs)
        rep.section("限位输入（INPUT_LO 低 18 位，原始电平，位序待核实）", limits)

        params, errors = c.dump_params()
        rep.section("轴参数", params)
        sig = {}
        for ax, name in enumerate(p.AXIS_NAMES):
            try:
                val, rep_kind = c.read_signal_level(ax)
                sig[name] = {"value": hex(val), "repr": rep_kind,
                             "closed_loop": bool(val & p.SIGNAL_LEVEL_CLOSED_LOOP_BIT)}
            except Exception as exc:  # noqa: BLE001
                sig[name] = {"error": str(exc)}
        rep.section("SIGNAL_LEVEL（参数 7，只读）", sig)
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
            if not 0 <= axis < p.NUM_AXES:
                print("轴号超出范围", file=sys.stderr)
                return 2
            kind = args.axis_kind or DEFAULT_AXIS_KIND[axis]
            dist = KIND_DEFAULT_DIST[kind] if args.dist is None else args.dist
            if abs(dist) > KIND_MAX_DIST[kind]:
                print(f"{kind} 轴测试行程上限 {KIND_MAX_DIST[kind]}，拒绝 {dist}", file=sys.stderr)
                return 2
            if (args.test_change_speed or args.test_group_frame) and kind != "linear":
                print("改速 / 群组帧测试只允许在直线轴上进行", file=sys.stderr)
                return 2
            start = st.cmd_pos[axis]
            problem = check_travel(start, dist, params, p.AXIS_NAMES[axis])
            if problem:
                print(problem, file=sys.stderr)
                return 2
            rep.data["motion_test"] = {"axis": p.AXIS_NAMES[axis], "kind": kind, "dist": dist}
            lim = limits[p.AXIS_NAMES[axis]]
            soft = params[p.AXIS_NAMES[axis]]
            soft_txt = ("未设置（均为 0），仅靠类型上限" if not soft.get("SOFT_NEG_LIMIT") and not soft.get("SOFT_POS_LIMIT")
                        else f"[{soft.get('SOFT_NEG_LIMIT')}, {soft.get('SOFT_POS_LIMIT')}]")
            if not confirm(f"将对 {p.AXIS_NAMES[axis]} 轴（{kind}）在绝对区间 [{start:.6f}, {start + dist:.6f}] 内做运动测试。\n"
                           f"  软限位：{soft_txt}\n"
                           f"  限位输入原始电平 负/正/原点 = {lim['neg']}/{lim['pos']}/{lim['home']}"
                           f"（有效电平见上方 SIGNAL_LEVEL，位序待核实；请目视确认该轴不在硬限位上）\n"
                           f"请确认机构周围无干涉、急停可用。", args.yes):
                rep.save()
                return 1
            enc_equiv = params[p.AXIS_NAMES[axis]].get("ENCODER_EQUIV") or 0.0
            try:
                vel = abs(dist) / 0.5
                rep.section("1. 单次运动与编码器", single_move(c, axis, start, dist, vel, enc_equiv))
                c.move_abs(axis, start, vel); wait_done(c, axis, 5.0)  # noqa: E702
                r = retarget_test(c, axis, start, dist)
                rep.section("2. 运动中改目标", r)
                rep.verdict("运动中改目标", r["verdict"])
                c.move_abs(axis, start, vel); wait_done(c, axis, 5.0)  # noqa: E702
                streams = [stream_test(c, axis, start, dist, float(h)) for h in args.stream_hz.split(",")]
                rep.section("3. 连续下发目标", streams)
                ok_rates = [s["achieved_hz"] for s in streams if set(s["statuses"]) == {"0x00"}]
                rep.verdict("连续跟随", f"无拒收时最高可达 {max(ok_rates)} Hz" if ok_rates else "各频率下都有拒收，见报告")
                if args.test_change_speed:
                    c.move_abs(axis, start, vel); wait_done(c, axis, 5.0)  # noqa: E702
                    cs = change_speed_test(c, axis, start, dist)
                    rep.section("4. 运动中改速度（0x07）", cs)
                    rep.verdict("运动中改速度", cs["verdict"])
                if args.test_group_frame:
                    c.move_abs(axis, start, vel); wait_done(c, axis, 5.0)  # noqa: E702
                    gf = group_frame_test(c, axis, start, dist)
                    rep.section("5. 群组帧布局识别", gf)
                    rep.verdict("群组帧布局", gf["verdict"])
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
