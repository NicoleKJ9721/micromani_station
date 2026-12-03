"""SafetySupervisor 状态机单测（假时钟，不依赖 ROS）。"""
from __future__ import annotations

import math

import pytest

from micromani_hw.runtime.safety import (ArmStatus, GripperStatus, SafetyConfig, SafetySupervisor, State,
                                         THERMAL_PROTECT, XrStatus)


class Clock:
    def __init__(self) -> None:
        self.t = 100.0

    def __call__(self) -> float:
        return self.t


def make(arms=("L", "R"), grippers=("L", "R"), **kw):
    clk = Clock()
    sup = SafetySupervisor(SafetyConfig(arms=arms, grippers=grippers, **kw), clock=clk)
    return sup, clk


def feed(sup, clk, *, online=True, fe=0.0, running=False, thermal=0, skip=()):
    effects = []
    for side in sup.cfg.arms:
        if ("arm", side) in skip:
            continue
        effects.append(sup.update_arm(side, ArmStatus(clk.t, online, [fe] + [0.0] * 5, [running] + [False] * 5)))
    for side in sup.cfg.grippers:
        if ("grip", side) in skip:
            continue
        sup.update_gripper(side, GripperStatus(clk.t, online, thermal))
    return effects


def step(sup, clk, dt=0.05, **kw):
    clk.t += dt
    feed(sup, clk, **kw)
    return sup.tick()


def to_teleop(sup, clk):
    step(sup, clk)
    assert sup.state == State.READY
    assert sup.arm().ok and sup.start_teleop().ok
    assert sup.state == State.TELEOP


def test_offline_until_all_required_devices_online():
    sup, clk = make()
    assert sup.tick().changed is False and sup.state == State.OFFLINE
    step(sup, clk, skip={("grip", "R")})
    assert sup.state == State.OFFLINE and any("R 夹爪无状态" in f for f in sup.active_faults)
    eff = step(sup, clk)
    assert eff.changed and sup.state == State.READY and sup.active_faults == []


def test_required_device_set_is_configurable():
    sup, clk = make(arms=("L",), grippers=())
    step(sup, clk)
    assert sup.state == State.READY


def test_ready_dropout_goes_offline_without_latch():
    sup, clk = make()
    step(sup, clk)
    eff = step(sup, clk, dt=0.6, skip={("arm", "L")})          # L 臂心跳超时
    assert sup.state == State.OFFLINE and eff.estop_arms == []
    step(sup, clk)
    assert sup.state == State.READY
    step(sup, clk, online=False)                                # 驱动报 online=false
    assert sup.state == State.OFFLINE and sup.last_estop_source == ""


@pytest.mark.parametrize("active", ["arm", "teleop", "record"])
def test_active_dropout_latches_and_estops_all_arms(active):
    sup, clk = make()
    step(sup, clk)
    sup.arm()
    if active in ("teleop", "record"):
        sup.start_teleop()
    if active == "record":
        sup.start_recording()
    eff = step(sup, clk, dt=0.6, skip={("grip", "R")})
    assert sup.state == State.ESTOP_LATCHED
    assert eff.changed and eff.estop_arms == ["L", "R"]
    assert "R 夹爪心跳超时" in sup.last_estop_source


def test_online_false_in_active_latches():
    sup, clk = make()
    to_teleop(sup, clk)
    step(sup, clk, online=False)
    assert sup.state == State.ESTOP_LATCHED and "离线" in sup.last_estop_source


def test_following_error_needs_consecutive_frames_and_only_in_active():
    sup, clk = make(following_error_ticks=3)
    step(sup, clk)
    for _ in range(5):
        step(sup, clk, fe=0.5)                                  # READY：只列故障，不锁存
    assert sup.state == State.READY and any("跟随误差" in f for f in sup.active_faults)
    r = sup.arm()                                               # 带着跟随误差不允许备战
    assert not r.ok and "跟随误差" in r.message and sup.state == State.READY
    step(sup, clk)                                              # 误差消失
    assert sup.arm().ok and sup.start_teleop().ok
    step(sup, clk, fe=0.5)
    step(sup, clk, fe=0.5)
    assert sup.state == State.TELEOP                            # 两帧未到阈值
    step(sup, clk, fe=0.0)                                      # 中断后重新计数
    step(sup, clk, fe=0.5)
    step(sup, clk, fe=0.5)
    assert sup.state == State.TELEOP
    step(sup, clk, fe=-0.5)
    assert sup.state == State.ESTOP_LATCHED and "轴0 跟随误差" in sup.last_estop_source


def test_following_error_counts_only_new_frames():
    sup, clk = make(following_error_ticks=3)
    to_teleop(sup, clk)
    step(sup, clk, fe=0.5)
    for _ in range(5):                                          # 没有新状态帧的空 tick 不累计
        clk.t += 0.01
        sup.tick()
    assert sup.state == State.TELEOP


def test_following_error_latches_per_frame_without_waiting_for_tick():
    """Round 7 评审：50 Hz 状态帧不能被 20 Hz tick 亚采样；第 N 帧到达时 update_arm 当场锁存。"""
    sup, clk = make(arms=("L",), grippers=(), following_error_ticks=3)
    to_teleop(sup, clk)
    effs = []
    for _ in range(3):                                          # 三帧之间不调用 tick
        clk.t += 0.02
        effs += feed(sup, clk, fe=0.5)
    assert sup.state == State.ESTOP_LATCHED
    assert [e.estop_arms for e in effs] == [[], [], ["L"]]


def test_nan_following_error_ignored():
    sup, clk = make(following_error_ticks=1)
    to_teleop(sup, clk)
    step(sup, clk, fe=math.nan)
    assert sup.state == State.TELEOP


def test_static_following_error_does_not_block_ack():
    """Round 6 评审：碰撞急停后误差静态保持，不能因此永远无法 ACK。"""
    sup, clk = make(following_error_ticks=1)
    to_teleop(sup, clk)
    step(sup, clk, fe=0.8)
    assert sup.state == State.ESTOP_LATCHED
    step(sup, clk, dt=0.6, fe=0.8)
    r = sup.ack()
    assert r.ok and sup.state == State.READY


def test_arm_rejected_on_single_frame_after_ack():
    """Round 7 评审：ACK 后不足 N 帧立刻 arm，静态误差不能因去抖计数未满而漏网。"""
    sup, clk = make(following_error_ticks=3)
    to_teleop(sup, clk)
    sup.estop()
    step(sup, clk, dt=0.6, fe=0.8)                              # 只有一帧超限
    assert sup.ack().ok and sup.state == State.READY
    r = sup.arm()
    assert not r.ok and "轴0 跟随误差" in r.message and sup.state == State.READY


def test_thermal_protect_latches_in_active_only_and_blocks_ack():
    sup, clk = make()
    step(sup, clk, thermal=THERMAL_PROTECT)
    assert sup.state == State.READY and "L 夹爪过热保护" in sup.active_faults
    assert not sup.arm().ok
    step(sup, clk)
    assert sup.arm().ok
    step(sup, clk, thermal=THERMAL_PROTECT)
    assert sup.state == State.ESTOP_LATCHED
    step(sup, clk, dt=0.6, thermal=THERMAL_PROTECT)
    r = sup.ack()
    assert not r.ok and "过热" in r.message
    step(sup, clk)
    assert sup.ack().ok and sup.state == State.READY


def test_stale_thermal_does_not_block_ack():
    """Round 7 评审：过热锁存后夹爪断电降温，旧缓存不应让 ACK 永远失败。"""
    sup, clk = make()
    to_teleop(sup, clk)
    step(sup, clk, thermal=THERMAL_PROTECT)
    assert sup.state == State.ESTOP_LATCHED
    clk.t += 0.6
    feed(sup, clk, skip={("grip", "L"), ("grip", "R")})        # 臂还在，夹爪不再上报
    r = sup.ack()
    assert r.ok and sup.state == State.OFFLINE, r.message
    step(sup, clk, online=False, skip={("arm", "L"), ("arm", "R")})   # 夹爪回来但报离线：同样不算过热
    assert "过热" not in "".join(sup.active_faults)


def test_external_estop_from_any_state_and_idempotent():
    for prep in ("offline", "ready", "teleop"):
        sup, clk = make()
        if prep != "offline":
            step(sup, clk)
        if prep == "teleop":
            sup.arm(); sup.start_teleop()
        r = sup.estop("界面急停")
        assert r.ok and sup.state == State.ESTOP_LATCHED and r.effects.estop_arms == ["L", "R"]
        r2 = sup.estop("PICO")
        assert r2.ok and r2.effects.estop_arms == [] and sup.last_estop_source == "界面急停"


def test_ack_requires_dwell_and_axes_stopped():
    sup, clk = make(min_latch_dwell_s=0.5)
    to_teleop(sup, clk)
    sup.estop()
    step(sup, clk, dt=0.2, running=True)
    r = sup.ack()
    assert not r.ok and "0.5" in r.message
    step(sup, clk, dt=0.4, running=True)
    r = sup.ack()
    assert not r.ok and "仍有轴在运动" in r.message
    step(sup, clk, running=False)
    assert sup.ack().ok and sup.state == State.READY


def test_ack_goes_offline_when_devices_missing_and_ack_outside_latch_rejected():
    sup, clk = make()
    assert not sup.ack().ok
    to_teleop(sup, clk)
    sup.estop()
    clk.t += 1.0                                                 # 全部心跳过期
    assert sup.ack().ok and sup.state == State.OFFLINE
    feed(sup, clk)
    sup.tick()
    assert sup.state == State.READY


def test_latched_never_leaves_on_its_own():
    sup, clk = make()
    to_teleop(sup, clk)
    sup.estop()
    for _ in range(50):
        step(sup, clk)
    assert sup.state == State.ESTOP_LATCHED


def test_transition_rules():
    sup, clk = make()
    assert not sup.arm().ok                                      # OFFLINE 不能备战
    step(sup, clk)
    assert not sup.start_teleop().ok and not sup.disarm().ok
    assert sup.arm().ok and sup.state == State.ARMED
    assert not sup.start_recording().ok
    assert sup.start_teleop().ok and sup.start_recording().ok and sup.state == State.RECORDING
    assert sup.stop_recording().ok and sup.state == State.TELEOP
    assert sup.start_recording().ok and sup.stop_teleop().ok and sup.state == State.ARMED
    assert sup.disarm().ok and sup.state == State.READY
    assert sup.arm().ok and sup.start_teleop().ok and sup.disarm().ok and sup.state == State.READY


def test_xr_heartbeat_required_for_teleop_and_latches_only_in_teleop():
    sup, clk = make(xr_required=True, xr_timeout_s=1.0)
    step(sup, clk)
    assert sup.state == State.READY and "PICO 无数据" in sup.active_faults   # READY 不受影响
    assert sup.arm().ok                                          # ARMED 不需要 PICO
    r = sup.start_teleop()
    assert not r.ok and "PICO" in r.message
    sup.update_xr(XrStatus(clk.t, connected=False))
    assert not sup.start_teleop().ok
    sup.update_xr(XrStatus(clk.t, connected=True))
    assert sup.start_teleop().ok and sup.start_recording().ok
    step(sup, clk, dt=0.9)                                       # 0.9 s：未超时
    assert sup.state == State.RECORDING
    step(sup, clk, dt=0.2)
    assert sup.state == State.ESTOP_LATCHED and "PICO 数据超时" in sup.last_estop_source


def test_xr_loss_in_armed_does_not_latch():
    sup, clk = make(xr_required=True)
    step(sup, clk)
    sup.update_xr(XrStatus(clk.t, True))
    assert sup.arm().ok
    step(sup, clk, dt=2.0)
    assert sup.state == State.ARMED


def test_xr_not_required_by_default():
    sup, clk = make()
    to_teleop(sup, clk)
    step(sup, clk, dt=0.3)
    assert sup.state == State.TELEOP
