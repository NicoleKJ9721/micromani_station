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


@pytest.mark.parametrize("repr_", ["u32", "float"])
@pytest.mark.parametrize("method", ["function", "param"])
def test_closed_loop_preserves_other_bits(repr_, method):
    """B-02：开关闭环补偿不得抹掉限位/原点极性位；两种固件表示都要安全。"""
    sim = MC600Sim(signal_level_repr=repr_)
    c = MC600Client(LoopbackTransport(sim.feed))
    assert c.read_signal_level(2) == (0x07, repr_)
    assert c.set_closed_loop(2, True, method=method) == 0x47
    assert c.set_closed_loop(2, False, method=method) == 0x07
    params, errors = c.dump_params()
    assert not errors and params["Z"]["SIGNAL_LEVEL"] == 7.0
    assert params["X"]["PULSE_EQUIV"] == pytest.approx(0.0001)


def test_u32_para_refuses_float_write():
    c = MC600Client(LoopbackTransport(MC600Sim().feed))
    with pytest.raises(ValueError):
        c.set_para(0, p.Para.SIGNAL_LEVEL, 71.0)


def test_unrecognised_signal_level_is_not_written_back():
    sim = MC600Sim(signal_level_repr="float")
    sim.params[1][p.Para.SIGNAL_LEVEL] = 1.5          # 非整数：既不像 u32 也不像合法浮点整数
    c = MC600Client(LoopbackTransport(sim.feed))
    with pytest.raises(MC600Error):
        c.set_closed_loop(1, True, method="param")
    assert sim.params[1][p.Para.SIGNAL_LEVEL] == 1.5


def test_change_velocity_uses_0x07_and_never_0x05():
    """B-01：改速只走 0x07；0x05/0x06 是无终点速度运动。"""
    clock = FakeClock()
    sim = MC600Sim(clock=clock)
    t = LoopbackTransport(sim.feed)
    c = MC600Client(t)
    c.move_abs(0, 1.0, vel=1.0)
    clock.t = 0.2
    c.change_velocity(0, 4.0)
    sent_subs = [f[5] for f in t.tx_log if f[4] == p.Cmd.MANUAL]
    assert sent_subs == [p.ManualSub.ABS, p.ManualSub.CHANGE_VEL]
    assert not set(sent_subs) & p.FORBIDDEN_AUTO_SUBS
    clock.t = 0.5                                    # 剩余 0.8 以 4.0 速度 0.2 s 走完
    assert c.read_positions()[0] == pytest.approx(1.0)
    assert not hasattr(c, "change_motion")


def test_reset_position_sub_and_batch_axis():
    """B-03 / B-04。"""
    sim = MC600Sim()                                  # strict_batch_axis=True：轴号不是 0xFF 会报错
    t = LoopbackTransport(sim.feed)
    c = MC600Client(t)
    c.reset_position(3, 12.5)
    assert c.read_positions()[3] == pytest.approx(12.5)
    reset_frames = [f for f in t.tx_log if f[4] == p.Cmd.RESET_POS]
    assert reset_frames[0][5] == 0x01 and reset_frames[0][8] == 0x01
    batch = [f for f in t.tx_log if f[4] == p.Cmd.QUERY and f[9] >= 0x80]
    assert batch and all(f[8] == 0xFF for f in batch)
    bad = c.transact(p.req_query(0, p.Query.ALL_POS), check=False)
    assert bad.status == 0x02


@pytest.mark.parametrize("layout", ["dll84", "doc60"])
def test_group_move_layouts(layout):
    """B-06：两种布局各自只被对应固件接受。"""
    clock = FakeClock()
    sim = MC600Sim(clock=clock, group_layout=layout)
    c = MC600Client(LoopbackTransport(sim.feed))
    other = "doc60" if layout == "dll84" else "dll84"
    vel = [1.0] * 6
    assert c.group_move(p.GroupCode.REL_PTP, 0b0011, [0.2, -0.1, 0, 0, 0, 0], vel, [0.0] * 6,
                        layout=other, check=False).status == 0x03
    c.group_move(p.GroupCode.REL_PTP, 0b0011, [0.2, -0.1, 0, 0, 0, 0], vel, [0.0] * 6, layout=layout)
    clock.t = 0.1
    st = c.read_state()
    assert st.group_running and st.any_running
    clock.t = 1.0
    pos = c.read_positions()
    assert pos[0] == pytest.approx(0.2) and pos[1] == pytest.approx(-0.1)


def test_run_state_toggle_bit_is_not_running():
    from micromani_hw.mc600.client import AxisState
    assert not AxisState(run_state=0x01).axis_running(0)     # bit0 为段完成翻转位
    assert AxisState(run_state=0x04).axis_running(0)
    assert AxisState(run_state=p.GROUP_RUNNING_BIT).any_running


def test_query_retries_once_on_bad_frame():
    sim = MC600Sim()
    calls = {"n": 0}

    def flaky(data: bytes) -> bytes:
        calls["n"] += 1
        out = sim.feed(data)
        return out[:-1] + bytes([out[-1] ^ 0xFF]) if calls["n"] == 1 else out

    c = MC600Client(LoopbackTransport(flaky))
    assert len(c.read_positions()) == 6
    assert c.stats["query_retries"] == 1


def test_motion_commands_are_not_retried():
    sim = MC600Sim()
    calls = {"n": 0}

    def flaky(data: bytes) -> bytes:
        calls["n"] += 1
        return b""

    c = MC600Client(LoopbackTransport(flaky), timeout_s=0.01)
    with pytest.raises(Exception):
        c.move_abs(0, 1.0, 1.0)
    assert calls["n"] == 1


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


def test_gripper_uninitialized_and_io_mode_preflight():
    """B-05：0xFFFF 状态识别；IO 模式打开时拒绝初始化，且不自动改写夹爪配置。"""
    from micromani_hw.pgea import GripperConfigError
    g, sim, clock = make_gripper()
    st = g.read_state()
    assert st.grip_state == GripState.NOT_INITIALIZED and not st.initialized and not st.settled
    sim.regs[Reg.IO_MODE] = 1
    with pytest.raises(GripperConfigError):
        g.initialize(wait_s=0.1)
    assert sim.regs[Reg.IO_MODE] == 1
    sim.regs[Reg.IO_MODE] = 0
    sim.regs[Reg.INIT_STATE] = 0xFFFF
    with pytest.raises(GripperConfigError):
        g.preflight()
