"""夹爪驱动主循环 GripperLoop（不依赖 ROS）：断使能锁存、去重、过热降力/松开、急停保持、看门狗。"""
from __future__ import annotations

import pytest

from micromani_hw.pgea import PGEAGripper
from micromani_hw.pgea import modbus
from micromani_hw.pgea.registers import Reg
from micromani_hw.pgea.sim import PGEASim
from micromani_hw.runtime import GripperCommand, GripperLoop, GripperLoopConfig, Thermal
from micromani_hw.transport import LoopbackTransport


class FakeClock:
    def __init__(self) -> None:
        self.t = 0.0

    def __call__(self) -> float:
        return self.t


def make(config: GripperLoopConfig | None = None, **sim_kwargs):
    clock = FakeClock()
    sim = PGEASim(clock=clock, **sim_kwargs)
    t = LoopbackTransport(sim.feed)
    g = PGEAGripper(t, slave=1)
    g.write(Reg.INIT, 1)
    clock.t = 0.5
    loop = GripperLoop(g, config, clock=clock)
    return loop, t, sim, clock


def motion_writes(t: LoopbackTransport) -> list[tuple[int, int, int]]:
    """所有 0x10 写 0x0101 的 (力, 位置, 速度)。"""
    out = []
    for f in t.tx_log:
        if f[1] == 0x10 and (f[2] << 8 | f[3]) == Reg.FORCE:
            regs = [f[7 + 2 * i] << 8 | f[8 + 2 * i] for i in range(4)]
            out.append((regs[0], regs[2], regs[3]))
    return out


def single_writes(t: LoopbackTransport, reg: int) -> list[int]:
    return [f[4] << 8 | f[5] for f in t.tx_log if f[1] == 0x06 and (f[2] << 8 | f[3]) == reg]


def test_latest_command_and_dedupe():
    loop, t, _, _ = make()
    loop.submit(GripperCommand(8.0, 30, 50))
    loop.submit(GripperCommand(5.0, 30, 50))
    loop.step()
    loop.submit(GripperCommand(5.0, 30, 50))           # 相同三元组：不重复下发
    loop.step()
    assert motion_writes(t) == [(30, 500, 50)]
    assert loop.stats["commands_superseded"] == 1


def test_disable_preempts_and_latches():
    loop, t, _, _ = make()
    loop.submit(GripperCommand(2.0, 40, 50))
    loop.request_disable()
    snap = loop.step()
    assert single_writes(t, Reg.SYSTEM_ENABLE) == [0]
    assert motion_writes(t) == [] and snap.disable_latched and not snap.enabled
    assert not loop.submit(GripperCommand(3.0))         # 锁存期间拒收
    fut = loop.call_in_loop(lambda g: g.enable())
    loop.step()
    fut.result(timeout=0)
    assert loop.submit(GripperCommand(3.0))
    loop.step()
    assert motion_writes(t) == [(20, 300, 50)]


def test_disable_latches_even_if_bus_fails():
    clock = FakeClock()
    sim = PGEASim(clock=clock)
    broken = {"on": False}
    t = LoopbackTransport(lambda d: b"" if broken["on"] else sim.feed(d))
    g = PGEAGripper(t, slave=1, timeout_s=0.01)
    loop = GripperLoop(g, clock=clock)
    broken["on"] = True
    loop.request_disable()
    snap = loop.step()
    assert snap.disable_latched                         # 通信失败也已锁存，不会再发运动
    broken["on"] = False
    assert not loop.submit(GripperCommand(1.0))


def test_thermal_derate_then_protect_hold_then_recover():
    """默认 overheat_action="hold"：夹住时原地最小力保持，不张开（Round 5 评审：防微器件掉落）。"""
    cfg = GripperLoopConfig(temp_every=1, derate_c=70, release_c=82, hysteresis_c=5, derate_force_pct=20)
    loop, t, sim, clock = make(cfg, object_width_permille=400)
    loop.submit(GripperCommand(2.0, 60, 100))
    loop.step()
    clock.t = 1.5                                       # 在 400‰ 夹住
    loop.step()
    assert motion_writes(t)[-1] == (60, 200, 100)

    sim._temp = 75.0
    snap = loop.step()
    assert snap.thermal == Thermal.DERATED
    assert motion_writes(t)[-1] == (20, 200, 100)       # 立即以降低后的力重发当前目标
    assert "降力" in loop.step().fault_text

    sim._temp = 85.0
    snap = loop.step()
    assert snap.thermal == Thermal.PROTECT and "原地最小力保持" in snap.fault_text
    assert motion_writes(t)[-1] == (20, 400, 20)        # 当前开口、最小力，不张开
    assert not loop.submit(GripperCommand(2.0))

    sim._temp = 66.0                                    # 未低于 70-5：仍保护
    assert loop.step().thermal == Thermal.PROTECT
    sim._temp = 60.0
    assert loop.step().thermal == Thermal.NORMAL
    assert loop.submit(GripperCommand(2.0, 50, 50))


def test_thermal_protect_open_option():
    cfg = GripperLoopConfig(temp_every=1, overheat_action="open")
    loop, t, sim, _ = make(cfg)
    loop.submit(GripperCommand(4.0, 60, 50))
    loop.step()
    sim._temp = 85.0
    snap = loop.step()
    assert snap.thermal == Thermal.PROTECT and "已张开" in snap.fault_text
    assert motion_writes(t)[-1] == (20, 1000, 20)


def test_estop_while_moving_stops_instead_of_resending_old_position():
    loop, t, sim, clock = make()
    loop.submit(GripperCommand(2.0, 60, 100))
    loop.step()
    clock.t = 0.7                                       # 合到一半，仍在运动
    loop.set_estop_latched(True)
    loop.step()
    assert single_writes(t, Reg.BRAKE_STOP) == [1]
    assert len(motion_writes(t)) == 1                   # 没有用旧位置再发目标
    assert not loop.submit(GripperCommand(1.0))
    loop.step()
    assert single_writes(t, Reg.BRAKE_STOP) == [1]      # 只处理一次
    loop.set_estop_latched(False)
    assert loop.submit(GripperCommand(1.0))


def test_estop_while_grasped_holds_at_min_force():
    loop, t, _, clock = make(object_width_permille=400)
    loop.submit(GripperCommand(2.0, 60, 100))
    loop.step()
    clock.t = 1.5
    loop.step()                                         # 已夹住
    loop.set_estop_latched(True)
    loop.step()
    assert motion_writes(t)[-1] == (20, 400, 20)


def test_estop_hold_skipped_when_not_initialized():
    clock = FakeClock()
    sim = PGEASim(clock=clock)
    t = LoopbackTransport(sim.feed)
    loop = GripperLoop(PGEAGripper(t, slave=1), clock=clock)
    loop.set_estop_latched(True)
    loop.step()
    assert motion_writes(t) == [] and single_writes(t, Reg.BRAKE_STOP) == []


def test_start_initialize_is_non_blocking():
    clock = FakeClock()
    sim = PGEASim(clock=clock)
    t = LoopbackTransport(sim.feed)
    loop = GripperLoop(PGEAGripper(t, slave=1), clock=clock)
    fut = loop.call_in_loop(lambda g: g.start_initialize())
    snap = loop.step()
    fut.result(timeout=0)                               # 立即返回，不在循环里等
    assert not snap.initialized
    clock.t = 0.2
    assert not loop.step().initialized                  # 初始化期间照常出状态
    clock.t = 1.0
    assert loop.step().initialized


def test_sync_enable_state_latches_when_hardware_disabled():
    clock = FakeClock()
    sim = PGEASim(clock=clock)
    sim.regs[Reg.SYSTEM_ENABLE] = 0                     # 节点重启前已断使能、夹爪未断电
    g = PGEAGripper(LoopbackTransport(sim.feed), slave=1)
    assert g.sync_enable_state() is False and g.disabled_latched
    loop = GripperLoop(g, clock=clock)
    assert not loop.submit(GripperCommand(3.0))


def test_watchdog_flags_only_without_bus_traffic():
    loop, t, _, clock = make(GripperLoopConfig(watchdog_s=0.2))
    loop.set_teleop_active(True)
    clock.t = 1.0
    assert not loop.step().watchdog_holding             # 从未下发过：不标记
    loop.submit(GripperCommand(5.0))
    loop.step()
    writes_before = len([f for f in t.tx_log if f[1] in (0x06, 0x10)])
    clock.t = 1.3
    snap = loop.step()
    assert snap.watchdog_holding
    assert len([f for f in t.tx_log if f[1] in (0x06, 0x10)]) == writes_before   # 不发任何写指令
    loop.submit(GripperCommand(6.0))
    assert not loop.step().watchdog_holding


def test_temperature_read_cadence():
    loop, t, _, clock = make(GripperLoopConfig(temp_every=5))
    for i in range(10):
        clock.t = 0.5 + i * 0.03
        loop.step()
    temp_reads = [f for f in t.tx_log if f[1] == 0x03 and (f[2] << 8 | f[3]) == Reg.MOTOR_TEMP]
    assert len(temp_reads) == 2


def test_uninitialized_reported():
    clock = FakeClock()
    sim = PGEASim(clock=clock)
    loop = GripperLoop(PGEAGripper(LoopbackTransport(sim.feed), slave=1), clock=clock)
    snap = loop.step()
    assert snap.online and not snap.initialized and snap.grip_state == 255


def test_manual_submit_refused_during_teleop():
    loop = make()[0]
    assert loop.manual_submit(GripperCommand(5.0, 30, 50)) == ""
    loop.set_teleop_active(True)
    assert "遥操作" in loop.manual_submit(GripperCommand(5.0, 30, 50))
    loop.set_teleop_active(False)
    loop.set_estop_latched(True)
    assert "拒" in loop.manual_submit(GripperCommand(5.0, 30, 50))
