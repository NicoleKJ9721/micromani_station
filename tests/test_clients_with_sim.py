"""协议客户端 × 模拟器：验证客户端逻辑（不验证真实设备行为）。"""
from __future__ import annotations

import pytest

from micromani_hw.mc600 import MC600Client, MC600Error, detect_codec
from micromani_hw.mc600 import protocol as p
from micromani_hw.mc600.sim import MC600Sim
from micromani_hw.pgea import GripperDisabledError, PGEAGripper
from micromani_hw.pgea.registers import GripState, Reg
from micromani_hw.pgea.sim import PGEASim
from micromani_hw.transport import LoopbackTransport


class FakeClock:
    def __init__(self) -> None:
        self.t = 0.0

    def __call__(self) -> float:
        return self.t


@pytest.mark.parametrize("codec_name", ["m4", "legacy"])
def test_detect_codec(codec_name):
    sim = MC600Sim(codec=codec_name)
    codec = detect_codec(LoopbackTransport(sim.feed), timeout_s=0.01)
    assert codec is not None and codec.name == codec_name


@pytest.mark.parametrize("codec", [p.M4Codec(), p.LegacyCodec()])
def test_motion_and_state(codec):
    clock = FakeClock()
    sim = MC600Sim(codec=codec.name, clock=clock)
    c = MC600Client(LoopbackTransport(sim.feed), codec)
    c.move_abs(0, 1.0, vel=2.0)
    clock.t = 0.25
    st = c.read_state()
    assert st.cmd_pos[0] == pytest.approx(0.5)
    assert st.axis_running(0) and not st.axis_running(1)
    assert st.encoder[0] == 5000          # 编码器当量 0.0001
    clock.t = 1.0
    assert not c.read_state().any_running


def test_retarget_policies():
    for policy, expect_ok in (("retarget", True), ("reject", False)):
        clock = FakeClock()
        sim = MC600Sim(busy_policy=policy, clock=clock)
        c = MC600Client(LoopbackTransport(sim.feed))
        c.move_abs(0, 1.0, vel=1.0)
        clock.t = 0.1
        resp = c.move_abs(0, 2.0, vel=1.0, check=False)
        assert resp.ok is expect_ok
        if not expect_ok:
            assert resp.status == 0x01
            with pytest.raises(MC600Error):
                c.move_abs(0, 2.0, vel=1.0)


def test_params_and_closed_loop():
    sim = MC600Sim()
    c = MC600Client(LoopbackTransport(sim.feed))
    params, errors = c.dump_params()
    assert not errors and params["X"]["PULSE_EQUIV"] == pytest.approx(0.0001)
    c.set_closed_loop(2, True)
    assert int(c.read_para(2, p.Para.SIGNAL_LEVEL)) & p.SIGNAL_LEVEL_CLOSED_LOOP_BIT
    c.set_closed_loop(2, False)
    assert not int(c.read_para(2, p.Para.SIGNAL_LEVEL)) & p.SIGNAL_LEVEL_CLOSED_LOOP_BIT


def test_estop_all_covers_every_axis():
    clock = FakeClock()
    sim = MC600Sim(clock=clock)
    c = MC600Client(LoopbackTransport(sim.feed))
    for axis in range(6):
        c.move_abs(axis, 3.0, vel=1.0)
    clock.t = 0.5
    assert c.estop_all() == []
    clock.t = 2.0
    assert all(v == pytest.approx(0.5) for v in c.read_positions())


# ------------------------------------------------------------ PGEA
def make_gripper(**kw):
    clock = FakeClock()
    sim = PGEASim(clock=clock, **kw)
    g = PGEAGripper(LoopbackTransport(sim.feed), slave=1)
    return g, sim, clock


def test_gripper_init_move_and_grasp():
    g, sim, clock = make_gripper(object_width_permille=400)
    assert g.read_state().init_state == 0
    sim.regs[Reg.INIT_STATE] = 0
    g.write(Reg.INIT, 1)
    clock.t = 0.5
    assert g.read_state().init_state == 1
    assert g.move_to(0, force_pct=30, speed_pct=100)
    clock.t = 2.0
    st = g.read_state()
    assert st.grip_state == GripState.GRASPED and st.position_permille == 400
    assert st.opening_mm == pytest.approx(4.0)


def test_gripper_dedup_commands():
    g, sim, clock = make_gripper()
    g.write(Reg.INIT, 1)
    clock.t = 0.5
    assert g.move_to(500) is True
    assert g.move_to(500) is False          # 相同目标不重复下发
    assert g.stats["skipped_duplicates"] == 1
    assert g.move_to(501) is True


def test_gripper_disable_is_latched():
    """旧平台问题：断使能后下一条跟手指令会自动重新使能。新驱动必须锁存。"""
    g, sim, clock = make_gripper()
    g.write(Reg.INIT, 1)
    clock.t = 0.5
    g.move_to(800)
    g.disable()
    assert sim.regs[Reg.SYSTEM_ENABLE] == 0
    with pytest.raises(GripperDisabledError):
        g.move_to(100)
    g.read_state()                           # 读状态不得使能
    assert sim.regs[Reg.SYSTEM_ENABLE] == 0 and g.disabled_latched
    g.enable()
    assert sim.regs[Reg.SYSTEM_ENABLE] == 1 and g.move_to(100)


def test_gripper_overheat_visible():
    g, sim, clock = make_gripper(object_width_permille=300)
    g.write(Reg.INIT, 1)
    clock.t = 0.5
    g.move_to(0, force_pct=100, speed_pct=100)
    for i in range(1, 60):
        clock.t = 0.5 + i * 2.0
        st = g.read_state()
    assert st.temperature_raw is not None and st.temperature_raw >= 90 and st.error_code == 4
