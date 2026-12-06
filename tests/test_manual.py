"""手动点动 / 回零（B-30）：语义 → 物理换算、ARMED 门控、单步与软限位拒绝、连续点动基准；ArmLoop 侧的二次门控。"""
from __future__ import annotations

from pathlib import Path

import pytest

from micromani_hw.config import ArmConfig, PortConfig, load
from micromani_hw.mc600 import MC600Client
from micromani_hw.mc600 import protocol as p
from micromani_hw.mc600.sim import MC600Sim
from micromani_hw.runtime import ArmLoop
from micromani_hw.runtime.manual import ARMED, ManualConfig, ManualCore, manual_config
from micromani_hw.transport import LoopbackTransport

ROOT = Path(__file__).resolve().parents[1]
READY, TELEOP = 1, 3


def arm(axis_map=(0, 1, 2, 3, 4, 5), sign=(1, 1, 1, 1, 1, 1), enabled=(True,) * 6) -> ArmConfig:
    return ArmConfig("hw_left", PortConfig("/dev/null", 115200), None, list(axis_map), list(sign), list(enabled),
                     [-25.0, -37.5, -37.5, -180.0, -70.0, -7.5], [25.0, 37.5, 37.5, 180.0, 70.0, 7.5])


def core(**kw) -> ManualCore:
    return ManualCore({"hw_left": arm(**kw)}, ManualConfig())


def test_jog_maps_semantic_to_physical_with_sign():
    c = core(axis_map=(1, 0, 2, 3, 4, 5), sign=(1, -1, 1, 1, 1, 1))
    pos = [0.0, 2.0, 0.0, 0, 0, 0]                    # 物理：轴 0 = 语义 Y（反向），轴 1 = 语义 X
    plan = c.plan_jog("hw_left", 1, 0.01, 0.0, ARMED, pos, 0.05, 10.0)
    assert plan.ok and plan.axis_mask == 1 << 0
    # 语义 Y = 物理[0] * -1 = 0 → 目标 0.01 → 物理 -0.01
    assert plan.position[0] == pytest.approx(-0.01) and plan.velocity[0] == 0.5
    plan = c.plan_jog("hw_left", 0, 0.1, 1.0, ARMED, pos, 0.05, 10.0)
    assert plan.ok and plan.axis_mask == 1 << 1 and plan.position[1] == pytest.approx(2.1) and plan.velocity[1] == 1.0


def test_gate_step_speed_and_soft_limits():
    c = core(enabled=(True, True, False, True, True, True))
    pos = [24.95, 0, 0, 0, 0, 0]
    assert not c.plan_jog("hw_left", 0, 0.01, 0, READY, pos, 0.0, 0.0).ok
    assert not c.plan_jog("hw_left", 0, 0.01, 0, TELEOP, pos, 0.0, 0.0).ok
    assert "未启用" in c.plan_jog("hw_left", 2, 0.01, 0, ARMED, pos, 0.0, 0.0).message
    assert "不新鲜" in c.plan_jog("hw_left", 0, 0.01, 0, ARMED, pos, 2.0, 0.0).message
    assert "单步" in c.plan_jog("hw_left", 0, 1.5, 0, ARMED, pos, 0.0, 0.0).message
    assert "单步" in c.plan_jog("hw_left", 0, 0.0, 0, ARMED, pos, 0.0, 0.0).message
    assert "速度" in c.plan_jog("hw_left", 0, 0.01, 50.0, ARMED, pos, 0.0, 0.0).message
    r = c.plan_jog("hw_left", 0, 0.1, 0, ARMED, pos, 0.0, 0.0)
    assert not r.ok and "软限位" in r.message                # 25.05 > 25：拒绝，不截断
    assert c.plan_jog("hw_left", 0, 0.05, 0, ARMED, pos, 0.0, 0.0).ok      # 正好到 25.0
    assert not c.plan_jog("hw_right", 0, 0.01, 0, ARMED, pos, 0.0, 0.0).ok


def test_consecutive_jogs_accumulate_from_last_target():
    c = core()
    moving = [0.003, 0, 0, 0, 0, 0]                    # 第一次点动还在途中
    assert c.plan_jog("hw_left", 0, 0.01, 0, ARMED, [0.0] * 6, 0.0, 1.0).semantic_target == pytest.approx(0.01)
    assert c.plan_jog("hw_left", 0, 0.01, 0, ARMED, moving, 0.0, 1.5).semantic_target == pytest.approx(0.02)
    assert c.plan_jog("hw_left", 0, 0.01, 0, ARMED, moving, 0.0, 5.0).semantic_target == pytest.approx(0.013)  # 基准超时
    c.plan_jog("hw_left", 0, 0.01, 0, TELEOP, moving, 0.0, 5.1)                    # 离开 ARMED → 基准清掉
    assert c.plan_jog("hw_left", 0, 0.01, 0, ARMED, moving, 0.0, 5.2).semantic_target == pytest.approx(0.013)


def test_home_mask_conversion():
    c = core(axis_map=(2, 0, 1, 3, 4, 5))
    ok, msg, mask = c.plan_home("hw_left", 0b011, ARMED)
    assert ok and mask == (1 << 2) | (1 << 0) and "x" in msg and "y" in msg
    assert not c.plan_home("hw_left", 0b1, READY)[0]
    assert not c.plan_home("hw_left", 0, ARMED)[0]


def test_manual_config_from_sides_yaml():
    m = manual_config(load(ROOT / "config" / "sides.yaml"))
    assert m.max_step[0] == 1.0 and m.default_speed[3] == 2.0


# ---------------------------------------------------------------- ArmLoop 侧
class FakeClock:
    def __init__(self) -> None:
        self.t = 0.0

    def __call__(self) -> float:
        return self.t


def make_loop():
    clock = FakeClock()
    sim = MC600Sim(clock=clock)
    loop = ArmLoop(MC600Client(LoopbackTransport(sim.feed)), clock=clock)
    return loop, sim, clock


def run(loop, fut):
    loop.step()
    return fut.result(timeout=0)


def test_loop_manual_move_only_when_armed():
    loop, sim, clock = make_loop()
    with pytest.raises(PermissionError):
        loop.manual_move([0.1, 0, 0, 0, 0, 0], 0b1, [1.0] * 6).result(timeout=0)
    loop.set_manual_allowed(True)
    assert "X→0.1000" in run(loop, loop.manual_move([0.1, 0, 0, 0, 0, 0], 0b1, [1.0] * 6))
    clock.t += 1.0
    loop.step()
    assert sim.axes[0].pos == pytest.approx(0.1)
    loop.set_teleop_active(True)                       # 遥操作中即使 ARMED 标志残留也拒绝
    with pytest.raises(PermissionError):
        loop.manual_move([0.2, 0, 0, 0, 0, 0], 0b1, [1.0] * 6).result(timeout=0)
    loop.set_teleop_active(False)
    loop.set_estop_latched(True)
    with pytest.raises(PermissionError):
        loop.home(0b1).result(timeout=0)


def test_loop_rechecks_gate_when_queued():
    loop, _, _ = make_loop()
    loop.set_manual_allowed(True)
    fut = loop.manual_move([0.1, 0, 0, 0, 0, 0], 0b1, [1.0] * 6)
    loop.set_manual_allowed(False)                     # 排队期间离开 ARMED
    loop.step()
    with pytest.raises(PermissionError):
        fut.result(timeout=0)


def test_loop_home_uses_home_speed_param():
    loop, sim, clock = make_loop()
    loop.set_manual_allowed(True)
    sim.axes[1].pos = 3.0
    assert "Y" in run(loop, loop.home(0b10))
    clock.t += 10.0
    loop.step()
    assert sim.axes[1].pos == pytest.approx(0.0)
    sim.params[2][p.Para.HOME_SPD] = 0.0
    with pytest.raises(RuntimeError, match="HOME_SPD"):
        run(loop, loop.home(0b100))


def test_loop_probe_reads_params_but_not_in_teleop():
    loop, _, _ = make_loop()
    d = run(loop, loop.probe())
    assert d["axes"]["X"]["SOFT_POS_LIMIT"] == 25.0 and d["axes"]["Z"]["SIGNAL_LEVEL"] == 0x07
    assert "inputs_raw" in d
    loop.set_teleop_active(True)
    with pytest.raises(PermissionError):
        loop.probe().result(timeout=0)


def test_goto_absolute_ignores_step_but_not_soft_limit():
    c = core()
    plan = c.plan_goto("hw_left", 1, 30.0, 0.0, ARMED, [0.0] * 6, 0.0, 0.0)
    assert plan.ok and plan.position[1] == 30.0
    assert c.plan_jog("hw_left", 1, 0.5, 0.0, ARMED, [0.0] * 6, 0.0, 0.5).semantic_target == 30.5   # 基准 = 定位目标
    assert "软限位" in c.plan_goto("hw_left", 1, 40.0, 0.0, ARMED, [0.0] * 6, 0.0, 0.0).message
    assert not c.plan_goto("hw_left", 1, 1.0, 0.0, READY, [0.0] * 6, 0.0, 0.0).ok


def test_move_all_to_origin():
    c = core(axis_map=(1, 0, 2, 3, 4, 5), enabled=(True, True, True, True, True, False))
    p = c.plan_move_all("hw_left", [1.0, 2.0, None, 0.0, 0.0, 3.0], 0.5, ARMED, [0.0] * 6, 0.0, 0.0)
    assert p.ok and p.axis_mask == (1 << 1) | (1 << 0) | (1 << 3) | (1 << 4)   # Yaw 未启用、Z 为 None 不动
    assert p.position[1] == 1.0 and p.position[0] == 2.0 and p.velocity[1] == 0.25
    assert "软限位" in c.plan_move_all("hw_left", [30.0] + [None] * 5, 1, ARMED, [0.0] * 6, 0.0, 0.0).message
    assert not c.plan_move_all("hw_left", [0.0] * 6, 1, READY, [0.0] * 6, 0.0, 0.0).ok
    assert not c.plan_move_all("hw_left", [None] * 6, 1, ARMED, [0.0] * 6, 0.0, 0.0).ok


def test_origin_store_record_restore_clear(tmp_path):
    from micromani_hw.runtime.origin import OriginStore
    st = OriginStore(tmp_path / "work_origin.json")
    st.record("hw_left", [1, 2, 3, 4, 5, 6])
    st.record("hw_left", [0, 0, 0, 0, 0, 1])
    assert st.get("hw_left")["current"][5] == 1 and st.get("hw_left")["previous"][0] == 1
    st.restore("hw_left")
    assert st.get("hw_left")["current"][0] == 1
    st2 = OriginStore(tmp_path / "work_origin.json")                       # 落盘后能读回
    assert st2.get("hw_left")["current"][0] == 1
    st2.clear("hw_left")
    assert st2.get("hw_left")["current"] is None and st2.get("hw_left")["previous"][0] == 1
    with pytest.raises(ValueError):
        OriginStore(tmp_path / "x.json").restore("hw_right")


def test_loop_write_params_readback_and_gates():
    loop, sim, _ = make_loop()
    out = run(loop, loop.write_params([(0, "HIGH_SPD", 7.5), (1, "SOFT_POS_LIMIT", 20.0)]))
    assert out["all_ok"] and not out["saved_rom"]
    assert sim.params[0][p.Para.HIGH_SPD] == 7.5 and out["results"][1]["readback"] == 20.0
    with pytest.raises(ValueError, match="专家"):
        loop.write_params([(0, "PULSE_EQUIV", 0.001)]).result(timeout=0)
    with pytest.raises(ValueError, match="未知参数"):
        loop.write_params([(0, "NOPE", 1)]).result(timeout=0)
    with pytest.raises(ValueError, match="不允许"):
        loop.write_params([(0, "RESERVED", 1)]).result(timeout=0)
    out = run(loop, loop.write_params([(2, "SIGNAL_LEVEL", 0x47)], expert=True, save_rom=True))
    assert out["all_ok"] and out["saved_rom"] and out["results"][0]["readback"] == 0x47
    loop.set_teleop_active(True)
    with pytest.raises(PermissionError):
        loop.write_params([(0, "HIGH_SPD", 5.0)]).result(timeout=0)


def test_move_all_rejected_plan_leaves_no_ref_and_nan_rejected():
    """R-02：多轴定位中途越限整体拒单，不能留下“未执行的目标”作为点动基准；NaN / Inf 一律拒绝。"""
    c = core()
    bad = c.plan_move_all("hw_left", [5.0, 100.0, None, None, None, None], 1, ARMED, [0.0] * 6, 0.0, 0.0)
    assert not bad.ok and "软限位" in bad.message
    assert c.plan_jog("hw_left", 0, 0.5, 0.0, ARMED, [0.0] * 6, 0.0, 0.5).semantic_target == 0.5   # 不是 5.5
    nan = float("nan")
    assert "有限" in c.plan_jog("hw_left", 0, 0.1, nan, ARMED, [0.0] * 6, 0.0, 1.0).message
    assert "有限" in c.plan_jog("hw_left", 0, nan, 0.0, ARMED, [0.0] * 6, 0.0, 1.0).message
    assert "有限" in c.plan_goto("hw_left", 0, float("inf"), 0.0, ARMED, [0.0] * 6, 0.0, 1.0).message
    assert "有限" in c.plan_goto("hw_left", 0, 1.0, nan, ARMED, [0.0] * 6, 0.0, 1.0).message
    assert "有限" in c.plan_move_all("hw_left", [nan] + [None] * 5, 1, ARMED, [0.0] * 6, 0.0, 1.0).message
    assert not c.plan_move_all("hw_left", [0.0] * 6, nan, ARMED, [0.0] * 6, 0.0, 1.0).ok
    assert not c.plan_move_all("hw_left", [0.0] * 5, 1, ARMED, [0.0] * 6, 0.0, 1.0).ok


def test_loop_write_params_rechecks_gate_validates_values_and_refreshes_cache():
    """R-05：排队期间进入遥操作 → 循环线程里复检拒绝；NaN / ≤0 速度与当量拒绝；写当量 / ACC 后刷新换算缓存。"""
    loop, sim, _ = make_loop()
    fut = loop.write_params([(0, "HIGH_SPD", 6.0)])
    loop.set_teleop_active(True)                                   # 排队期间进入遥操作
    loop.step()
    with pytest.raises(PermissionError):
        fut.result(timeout=0)
    assert sim.params[0][p.Para.HIGH_SPD] != 6.0
    loop.set_teleop_active(False)
    for bad in ([(0, "HIGH_SPD", float("nan"))], [(0, "ACC", 0.0)], [(1, "LOW_SPD", -1.0)], [(0, "HIGH_SPD", float("inf"))]):
        with pytest.raises(ValueError):
            loop.write_params(bad).result(timeout=0)
    with pytest.raises(ValueError, match="大于 0"):
        loop.write_params([(0, "ENCODER_EQUIV", 0.0)], expert=True).result(timeout=0)
    out = run(loop, loop.write_params([(0, "ENCODER_EQUIV", 0.0002), (1, "PULSE_EQUIV", 0.0004), (2, "ACC", 40.0)], expert=True))
    assert out["all_ok"]
    assert loop.cfg.encoder_equiv[0] == pytest.approx(0.0002)
    assert loop.cfg.pulse_equiv[1] == pytest.approx(0.0004)
    assert loop.cfg.stop_acc[2] == pytest.approx(40.0)
    assert out["results"][0]["readback"] == pytest.approx(0.0002, rel=1e-4)
