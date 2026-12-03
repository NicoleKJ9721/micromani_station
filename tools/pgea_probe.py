#!/usr/bin/env python3
"""PGEA 电爪探底脚本（重点核对 PGEA-2-10 是否沿用手册寄存器表）。

默认只读：扫描从站 ID、整段读取手册列出的寄存器、测通信频率。
加 --allow-motion 后：
  1. 初始化（单向回零，不做 0xA5 完全标定）
  2. 开合测试：记录位置/电流/温度曲线、到位时间
  3. 断使能测试：0x050F=0 后直接写位置，确认电爪本体不动；再恢复使能
  4. 扳机映射模拟：以 30 Hz 连续下发目标，测跟随与指令去重效果

示例：
  python tools/pgea_probe.py --port /dev/ttyUSB1
  python tools/pgea_probe.py --port /dev/ttyUSB1 --allow-motion
"""
from __future__ import annotations

import argparse
import math
import time

from _probe_common import Report, bench, confirm

from micromani_hw.pgea import GripperConfigError, PGEAGripper, modbus
from micromani_hw.pgea.registers import ERROR_TEXT, PROBE_BLOCKS, Reg
from micromani_hw.transport import SerialTransport, TransportTimeout


def scan_ids(t: SerialTransport, ids: range) -> list[int]:
    found = []
    for sid in ids:
        g = PGEAGripper(t, sid, timeout_s=0.05)
        try:
            g.read(Reg.INIT_STATE)
            found.append(sid)
        except (TransportTimeout, modbus.ModbusError):
            pass
    return found


def dump_registers(g: PGEAGripper) -> dict:
    out: dict = {}
    for start, count in PROBE_BLOCKS:
        try:
            values = g.read(start, count)
            for i, v in enumerate(values):
                addr = start + i
                name = Reg(addr).name if addr in Reg._value2member_map_ else "-"
                out[f"0x{addr:04X}"] = {"name": name, "value": v}
        except (TransportTimeout, modbus.ModbusError) as exc:
            out[f"0x{start:04X}+{count}"] = {"error": str(exc)}
    return out


def trace_until_settled(g: PGEAGripper, target: int, timeout_s: float, tol: int = 5,
                        min_obs_s: float = 0.15) -> list[dict]:
    """记录到动作结束。

    修复 B-05 竞态：刚下发新目标的头几十毫秒里 grip_state 可能仍是上一个动作的“到位”。
    结束条件：已稳定（settled）、过了最短观测时间，并且满足其一——
      ① 已在目标附近（near）；② 确实动过（观测到 grip_state==0，或位置相对起跑点变化 > tol，
         此时停在远处说明被物体挡住，属于正常的“夹住”）。
    起跑时不在目标附近本身不算“动过”（Round 2 评审指出的问题），否则陈旧的“到位”会被当成结束。
    """
    rows: list[dict] = []
    t0 = time.monotonic()
    start_pos: int | None = None
    moved = False
    while time.monotonic() - t0 < timeout_s:
        st = g.read_state()
        el = time.monotonic() - t0
        rows.append({"t": round(el, 3), "pos": st.position_permille, "grip": st.grip_state,
                     "current": st.current_raw, "temp": st.temperature_raw, "err": st.error_code})
        if not st.initialized:
            rows[-1]["note"] = "未初始化"
            break
        if start_pos is None:
            start_pos = st.position_permille
        near = abs(st.position_permille - target) <= tol
        if st.grip_state == 0 or abs(st.position_permille - start_pos) > tol:
            moved = True
        if st.settled and el >= min_obs_s and (near or moved):
            break
        time.sleep(0.02)
    else:
        if rows:
            rows[-1]["note"] = "超时"
    return rows


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", required=True)
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--slave", type=int, default=None, help="从站 ID；不填则扫描 1–10")
    ap.add_argument("--model", default="PGEA-2-10")
    ap.add_argument("--samples", type=int, default=200)
    ap.add_argument("--out", default=None)
    ap.add_argument("--allow-motion", action="store_true")
    ap.add_argument("--force", type=int, default=20, help="测试夹持力 %%（20–100）")
    ap.add_argument("--yes", action="store_true")
    args = ap.parse_args()

    rep = Report("pgea_probe", args.out)
    rep.data["args"] = vars(args)
    t = SerialTransport(args.port, args.baud)
    try:
        ids = [args.slave] if args.slave else scan_ids(t, range(1, 11))
        if not ids:
            rep.verdict("通信", "1–10 号从站均无回包：检查 485 A/B 接线、24V 供电、波特率")
            rep.save()
            return 2
        rep.verdict("从站ID", str(ids))
        g = PGEAGripper(t, ids[0], model=args.model)

        regs = dump_registers(g)
        rep.section("寄存器", regs)
        missing = [k for k, v in regs.items() if "error" in v]
        rep.verdict("寄存器表", "手册列出的寄存器块全部可读 → 可按 PGEA 通用寄存器表开发" if not missing
                    else f"以下寄存器块读取失败，需向大寰确认 2-10 寄存器表：{missing}")

        st = g.read_state()
        rep.section("当前状态", {**st.__dict__, "error_text": ERROR_TEXT.get(st.error_code),
                             "initialized": st.initialized, "stroke_fault": st.stroke_fault})
        try:
            rep.section("运动前检查", g.preflight())
            rep.verdict("运动前检查", "IO 模式关闭、无行程标定异常 ✓")
        except GripperConfigError as exc:
            rep.verdict("运动前检查", f"✗ {exc}")
            if args.allow_motion:
                print("运动前检查未通过，跳过运动测试")
                args.allow_motion = False
        timing = {"read_state(0x0200×6 + 温度)": bench(g.read_state, args.samples),
                  "read_state(不含温度)": bench(lambda: g.read_state(with_temperature=False), args.samples)}
        rep.section("通信计时", timing)

        if args.allow_motion:
            if not confirm("电爪将进行初始化和开合运动，请确认指尖间无物体、无手指。", args.yes):
                rep.save()
                return 1
            try:
                if g.read_state().init_state != 1:
                    rep.section("1. 初始化", {"ok": g.initialize(wait_s=5.0)})
                g.move_to(1000, args.force, 100)
                trace_until_settled(g, 1000, 3.0)
                g.move_to(0, args.force, 50)
                close_trace = trace_until_settled(g, 0, 5.0)
                g.move_to(1000, args.force, 50)
                open_trace = trace_until_settled(g, 1000, 5.0)
                rep.section("2. 开合曲线", {"close": close_trace, "open": open_trace})
                rep.verdict("开合", f"闭合 {close_trace[-1]['t']} s（末态 {close_trace[-1]['pos']}‰，夹持状态 "
                            f"{close_trace[-1]['grip']}）/ 张开 {open_trace[-1]['t']} s（末态 {open_trace[-1]['pos']}‰）")

                # 3. 断使能：直接写寄存器（绕过本端锁存），验证电爪本体确实不响应
                pos_before = g.read_state().position_permille
                g.disable()
                g.write(Reg.POSITION, 200)
                time.sleep(1.0)
                pos_after = g.read_state().position_permille
                g.enable()
                still = abs(pos_after - pos_before) <= 5
                rep.section("3. 断使能", {"before": pos_before, "after_write_while_disabled": pos_after})
                rep.verdict("断使能", "失能期间电爪不响应位置指令 ✓" if still
                            else "失能期间写位置仍会运动 ✗（需依赖本端锁存，或改用其他寄存器）")
                g.move_to(1000, args.force, 100, force_resend=True)
                trace_until_settled(g, 1000, 3.0)

                # 4. 扳机映射模拟：30 Hz 下发 0→1→0 的平滑开合
                sent = skipped = 0
                t0 = time.monotonic()
                while (el := time.monotonic() - t0) < 3.0:
                    trig = (1 - math.cos(2 * math.pi * el / 3.0)) / 2
                    if g.move_to(round(1000 * (1 - trig)), args.force, 100):
                        sent += 1
                    else:
                        skipped += 1
                    time.sleep(1 / 30)
                rep.section("4. 扳机映射模拟", {"sent": sent, "skipped_duplicates": skipped,
                                           "final": g.read_state().__dict__})
            except BaseException:
                try:
                    g.stop()
                finally:
                    raise
        rep.save()
        return 0
    finally:
        t.close()


if __name__ == "__main__":
    raise SystemExit(main())
