"""驱动主循环 ArmLoop（不依赖 ROS）：目标槽、急停抢占、状态读取节奏、看门狗、通信故障、编码器换算。"""
from __future__ import annotations

import math
import struct

import pytest

from micromani_hw.mc600 import MC600Client
from micromani_hw.mc600 import protocol as p
from micromani_hw.mc600.sim import MC600Sim
from micromani_hw.runtime import ArmLoop, ArmLoopConfig, Target
from micromani_hw.transport import LoopbackTransport


class FakeClock:
    def __init__(self) -> None:
        self.t = 0.0

    def __call__(self) -> float:
        return self.t


def make(config: ArmLoopConfig | None = None, **sim_kwargs):
    clock = FakeClock()
    sim = MC600Sim(clock=clock, **sim_kwargs)
    t = LoopbackTransport(sim.feed)
    loop = ArmLoop(MC600Client(t), config, clock=clock)
    return loop, t, sim, clock


def manual_frames(t: LoopbackTransport, sub: int | None = None) -> list[tuple[int, int, float]]:
    """(sub, axis, position) for every 0xF4 frame sent."""
    out = []
    for f in t.tx_log:
        if f[4] == p.Cmd.MANUAL and (sub is None or f[5] == sub):
            out.append((f[5], f[9], struct.unpack_from("<f", f, 12)[0]))
    return out


def query_count(t: LoopbackTransport, idx: int) -> int:
    return sum(1 for f in t.tx_log if f[4] == p.Cmd.QUERY and f[9] == idx)


def target(seq: int, x: float = 0.0, y: float = 0.0, mask: int = 0b11) -> Target:
    return Target(seq=seq, position=[x, y, 0, 0, 0, 0], axis_mask=mask)


def test_only_latest_target_is_sent():
    loop, t, _, _ = make()
    assert loop.submit(target(1, 0.1))
    assert loop.submit(target(2, 0.2))
    assert loop.submit(target(3, 0.3))
    loop.step()
    sent = manual_frames(t, p.ManualSub.ABS)
    assert [(a, round(x, 6)) for _, a, x in sent] == [(0, 0.3), (1, 0.0)]
    assert loop.stats["targets_superseded"] == 2


def test_stale_seq_rejected():
    loop, _, _, _ = make()
    assert loop.submit(target(5))
    assert not loop.submit(target(5))
    assert not loop.submit(target(4))
    assert loop.stats["targets_stale"] == 2


def test_estop_preempts_pending_target():
    loop, t, _, clock = make()
    loop.submit(target(1, 0.5))
    loop.request_estop()
    snap = loop.step()
    assert manual_frames(t, p.ManualSub.ABS) == []
    assert sorted(a for _, a, _ in manual_frames(t, p.ManualSub.ESTOP)) == list(range(6))
    assert snap.stats["estops"] == 1
    assert not loop.submit(target(2, 0.1))               # 急停后 estop_gate_s 内本地拒收
    # 驱动层不长期锁存：闸门过后新目标照常执行（长期锁存归 safety_supervisor）
    clock.t = 0.6
    assert loop.submit(target(3, 0.1))
    loop.step()
    assert manual_frames(t, p.ManualSub.ABS)


def test_late_non_latched_status_cannot_reopen_gate_early():
    """Round 5：急停服务先到、迟到的 TELEOP 状态后到，也不能在闸门时间内放行在途目标。"""
    loop, t, _, clock = make(ArmLoopConfig(estop_gate_s=0.5))
    loop.set_teleop_active(True)
    loop.request_estop()
    loop.step()
    loop.set_estop_latched(False)                        # 迟到的非锁存状态
    clock.t = 0.1
    assert not loop.submit(target(5, 0.3))
    loop.step()
    assert manual_frames(t, p.ManualSub.ABS) == []
    loop.set_estop_latched(True)                         # 监督节点的锁存随后到达：之后一直拒收
    clock.t = 2.0
    assert not loop.submit(target(6, 0.3))


def test_state_read_cadence():
    loop, t, _, clock = make(ArmLoopConfig(slow_every=5))
    for i in range(10):
        clock.t = i * 0.02
        loop.step()
    assert query_count(t, p.Query.ALL_POS) == 10
    assert query_count(t, p.Query.ALL_ENCODER) == 10
    assert query_count(t, p.Query.RUN_STATE) == 2
    assert query_count(t, p.Query.INPUT_LO) == 2


def test_dedupe_unchanged_axes():
    loop, t, _, _ = make()
    loop.submit(target(1, 0.1, 0.2))
    loop.step()
    loop.submit(target(2, 0.1, 0.3))     # 只有 Y 变了
    loop.step()
    sent = manual_frames(t, p.ManualSub.ABS)
    assert [a for _, a, _ in sent] == [0, 1, 1]


def test_rejected_axis_is_retried_with_next_target():
    loop, t, sim, clock = make(busy_policy="reject")
    loop.submit(target(1, 1.0, mask=0b1))
    loop.step()                          # X 开始运动
    clock.t = 0.05
    loop.submit(target(2, 1.0, mask=0b1))
    loop.step()                          # 相同目标：去重，不发
    loop.submit(target(3, 1.2, mask=0b1))
    loop.step()                          # 运动中改目标 → 被拒，不记为已发
    assert loop.stats["rejected_by_controller"] == 1
    clock.t = 5.0
    loop.submit(target(4, 1.2, mask=0b1))
    loop.step()                          # 停稳后同一目标重试成功
    assert [round(x, 6) for _, _, x in manual_frames(t, p.ManualSub.ABS)] == [1.0, 1.2, 1.2]


def test_watchdog_slow_stops_and_holds_only_in_teleop():
    loop, t, _, clock = make(ArmLoopConfig(watchdog_s=0.2))
    loop.step()
    clock.t = 1.0
    loop.step()
    assert manual_frames(t, p.ManualSub.SLOW_STOP) == []          # 未激活遥操作：不触发

    loop.set_teleop_active(True)
    loop.submit(target(1, 2.0, mask=0b1))
    loop.step()
    clock.t = 1.1
    loop.step()                                                    # 0.1 s：未超时
    assert manual_frames(t, p.ManualSub.SLOW_STOP) == []
    clock.t = 1.25
    snap = loop.step()                                             # 0.25 s：缓停并保持
    stops = manual_frames(t, p.ManualSub.SLOW_STOP)
    assert stops and snap.watchdog_holding and snap.stats["watchdog_trips"] == 1
    clock.t = 1.5
    loop.step()
    assert len(manual_frames(t, p.ManualSub.SLOW_STOP)) == len(stops)   # 保持期间不重复缓停
    assert manual_frames(t, p.ManualSub.ESTOP) == []               # 不急停、不锁存

    loop.submit(target(2, 0.5, mask=0b1))
    snap = loop.step()
    assert not snap.watchdog_holding                               # 新目标解除保持
    assert round(manual_frames(t, p.ManualSub.ABS)[-1][2], 6) == 0.5


def test_comm_failure_marks_offline_and_recovers():
    clock = FakeClock()
    sim = MC600Sim(clock=clock)
    broken = {"on": False}

    def responder(data: bytes) -> bytes:
        return b"" if broken["on"] else sim.feed(data)

    loop = ArmLoop(MC600Client(LoopbackTransport(responder), timeout_s=0.01),
                   ArmLoopConfig(max_consecutive_errors=3), clock=clock)
    assert loop.step().online
    broken["on"] = True
    snaps = [loop.step() for _ in range(2)]
    assert not snaps[-1].online and snaps[-1].fault_code == 1 and "通信失败" in snaps[-1].fault_text
    broken["on"] = False
    snap = loop.step()
    assert snap.online and snap.fault_code == 0


def test_encoder_conversion_and_following_error():
    cfg = ArmLoopConfig(encoder_equiv=(0.0001, None, None, None, None, None))
    loop, _, sim, clock = make(cfg)
    loop.submit(target(1, 0.5, mask=0b1))
    loop.step()
    clock.t = 10.0
    snap = loop.step()
    assert snap.cmd_pos[0] == pytest.approx(0.5)
    assert snap.enc_pos[0] == pytest.approx(0.5, abs=2e-4)
    assert abs(snap.following_error[0]) < 2e-4
    assert math.isnan(snap.enc_pos[1]) and math.isnan(snap.following_error[1])


def test_group_mode_sends_one_frame():
    loop, t, _, clock = make(ArmLoopConfig(send_mode="group"))
    loop.submit(Target(seq=1, position=[0.1, -0.2, 0.3, 0, 0, 0], axis_mask=0b111))
    loop.step()
    groups = [f for f in t.tx_log if f[4] == p.Cmd.GCODE]
    assert len(groups) == 1 and manual_frames(t, p.ManualSub.ABS) == []
    clock.t = 5.0
    snap = loop.step()
    assert snap.cmd_pos[:3] == pytest.approx([0.1, -0.2, 0.3])


def test_slow_stop_request_stops_all_axes_and_drops_pending():
    loop, t, _, _ = make()
    loop.submit(target(1, 0.4))
    loop.request_slow_stop()
    loop.step()
    assert sorted(a for _, a, _ in manual_frames(t, p.ManualSub.SLOW_STOP)) == list(range(6))
    assert manual_frames(t, p.ManualSub.ABS) == []


def test_call_in_loop_runs_on_step_and_reports_errors():
    loop, _, sim, _ = make()
    ok = loop.call_in_loop(lambda c: c.set_closed_loop(2, True))
    bad = loop.call_in_loop(lambda c: (_ for _ in ()).throw(ValueError("boom")))
    assert not ok.done()
    loop.step()
    assert ok.result(timeout=0) == 0x47
    with pytest.raises(ValueError):
        bad.result(timeout=0)


def test_call_cancelled_when_estop_arrives_mid_cycle():
    """急停在本周期读状态期间到达：排队的调用被取消，急停在同一周期内执行，不发目标。"""
    loop, t, _, _ = make()
    orig = loop.c.read_positions

    def read_then_estop():
        loop.request_estop()
        return orig()

    loop.c.read_positions = read_then_estop
    fut = loop.call_in_loop(lambda c: c.read_positions())
    loop.submit(target(1, 0.3))
    loop.step()
    with pytest.raises(RuntimeError, match="急停"):
        fut.result(timeout=0)
    assert sorted(a for _, a, _ in manual_frames(t, p.ManualSub.ESTOP)) == list(range(6))
    assert manual_frames(t, p.ManualSub.ABS) == []


def test_watchdog_silent_when_nothing_was_commanded():
    """边沿触发：遥操作中从未下发过目标（例如一直没按离合）→ 不发缓停、不标记保持。"""
    loop, t, _, clock = make(ArmLoopConfig(watchdog_s=0.2))
    loop.set_teleop_active(True)
    for i in range(1, 20):
        clock.t = i * 0.05
        snap = loop.step()
    assert manual_frames(t, p.ManualSub.SLOW_STOP) == [] and not snap.watchdog_holding


def test_watchdog_stops_only_commanded_axes():
    loop, t, _, clock = make(ArmLoopConfig(watchdog_s=0.2))
    loop.set_teleop_active(True)
    loop.submit(Target(seq=1, position=[0, 0, 1.0, 0, 0, 0], axis_mask=0b100))   # 只动 Z
    loop.step()
    clock.t = 0.3
    loop.step()
    assert [a for _, a, _ in manual_frames(t, p.ManualSub.SLOW_STOP)] == [2]


def test_cmd_pulses_from_pulse_equiv():
    loop, _, _, clock = make(ArmLoopConfig(pulse_equiv=(0.0001, 0.0001, None, None, None, None)))
    loop.submit(target(1, 0.5, -0.25))
    loop.step()
    clock.t = 10.0
    snap = loop.step()
    assert snap.cmd_pulses[0] == pytest.approx(5000) and snap.cmd_pulses[1] == pytest.approx(-2500)
    assert math.isnan(snap.cmd_pulses[2])


def test_target_arriving_during_estop_cycle_is_dropped():
    """Round 4 评审竞态：急停在周期开头执行、读状态期间又到一个在途目标 → 本周期不得发出。"""
    loop, t, _, _ = make()
    orig = loop.c.read_positions
    calls = {"n": 0}

    def read_and_submit():
        calls["n"] += 1
        if calls["n"] == 1:
            loop.submit(target(7, 0.4))
        return orig()

    loop.c.read_positions = read_and_submit
    loop.request_estop()
    snap = loop.step()
    assert manual_frames(t, p.ManualSub.ABS) == []
    assert snap.stats["targets_dropped_after_stop"] + snap.stats["targets_while_latched"] == 1
    loop.step()
    assert manual_frames(t, p.ManualSub.ABS) == []                 # 被丢弃，不会下一周期补发


def test_estop_latched_gate():
    loop, t, _, clock = make()
    loop.submit(target(1, 0.2))
    loop.set_estop_latched(True)                                   # 待发目标被清空
    assert not loop.submit(target(2, 0.3))
    loop.step()
    assert manual_frames(t, p.ManualSub.ABS) == []
    # 锁存上升沿自发硬急停（话题通道独立于急停服务）；保持锁存不重复发
    assert sorted(a for _, a, _ in manual_frames(t, p.ManualSub.ESTOP)) == list(range(6))
    loop.set_estop_latched(True)
    loop.step()
    assert len(manual_frames(t, p.ManualSub.ESTOP)) == 6
    loop.set_estop_latched(False)
    assert not loop.submit(target(3, 0.3))                         # 急停闸门仍在
    clock.t = 0.6
    assert loop.submit(target(4, 0.3))
    loop.step()
    assert [round(x, 6) for _, a, x in manual_frames(t, p.ManualSub.ABS) if a == 0] == [0.3]


def test_estop_checked_between_axes():
    loop, t, _, _ = make()
    orig = loop.c.move_abs

    def move_then_estop(*args, **kwargs):
        out = orig(*args, **kwargs)
        loop.request_estop()
        return out

    loop.c.move_abs = move_then_estop
    loop.submit(Target(seq=1, position=[0.1, 0.1, 0.1, 0, 0, 0], axis_mask=0b111))
    loop.step()
    assert len(manual_frames(t, p.ManualSub.ABS)) == 1             # 第二轴之前被急停抢占
    assert sorted(a for _, a, _ in manual_frames(t, p.ManualSub.ESTOP)) == list(range(6))


def test_slow_stop_uses_configured_deceleration():
    loop, t, _, _ = make(ArmLoopConfig(stop_acc=(5.0, 6.0, None, None, None, None)))
    loop.request_slow_stop()
    loop.step()
    acc = {f[9]: struct.unpack_from("<f", f, 20)[0] for f in t.tx_log
           if f[4] == p.Cmd.MANUAL and f[5] == p.ManualSub.SLOW_STOP}
    assert acc[0] == 5.0 and acc[1] == 6.0 and acc[2] == 0.0
