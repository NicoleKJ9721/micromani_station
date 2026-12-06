"""TeleopMapper 单测（不依赖 ROS）。"""
from __future__ import annotations

import math

import pytest

from micromani_hw.runtime.teleop import (ControllerInput, OneEuro, SideConfig, TeleopConfig, TeleopMapper,
                                        q_to_rotvec_deg)

DT = 0.02


def quat_z(deg: float):
    h = math.radians(deg) / 2
    return (0.0, 0.0, math.sin(h), math.cos(h))


def make(**kw):
    kw.setdefault("one_euro_min_cutoff", 0.0)     # 测试里关掉平滑，便于精确断言（滤波单独测）
    kw.setdefault("hysteresis", (0.0,) * 6)
    kw.setdefault("deadband_mm", 0.0)
    kw.setdefault("deadband_deg", 0.0)
    return TeleopMapper(TeleopConfig(**kw))


class Rig:
    def __init__(self, mapper: TeleopMapper):
        self.m = mapper
        self.t = 0.0
        self.ctrl = [ControllerInput(tracked=True), ControllerInput(tracked=True)]
        self.arm = {"hw_left": [0.0] * 6, "hw_right": [1.0, 2.0, 3.0, 0.0, 0.0, 0.0]}
        self.grip = {"hw_left": 10.0, "hw_right": 10.0}         # 夹爪实际开口（模拟驱动立即执行）
        self.active = True

    def step(self, n: int = 1, **kw):
        out = None
        for _ in range(n):
            self.t += DT
            out = self.m.step(self.t, self.active, self.ctrl, kw.get("stamp", self.t), self.arm, self.grip)
            for side, cmd in out.arms.items():              # 驱动“执行”指令
                self.arm[side] = list(cmd.position)
            for side, g in out.grippers.items():
                self.grip[side] = g.opening_mm
        return out


def test_clutch_rising_edge_captures_reference_without_motion():
    rig = Rig(make())
    rig.ctrl[0].position = (0.1, 0.2, 0.3)
    out = rig.step()
    assert out.arms == {} and out.sides[0].blocker == "离合未按下"
    rig.ctrl[0].grip = 1.0
    out = rig.step()
    assert out.arms == {} and out.sides[0].clutch and out.sides[0].blocker == "已取参考"
    out = rig.step()
    # 手不动也按周期发“保持目标”（= 取参考时的指令位置），给驱动看门狗保活
    assert out.sides[0].blocker == "保持"
    assert out.arms["hw_right"].position == pytest.approx([1.0, 2.0, 3.0, 0.0, 0.0, 0.0])


def test_left_hand_drives_hw_right_relative_to_reference_with_gear_gain():
    rig = Rig(make(translation_gain=(0.5, 0.1, 0.01), max_step=(10.0,) * 6))
    rig.ctrl[0].grip = 1.0
    rig.step()
    rig.ctrl[0].position = (0.002, 0.0, -0.001)                   # 手 +2 mm X、−1 mm Z
    out = rig.step()
    assert set(out.arms) == {"hw_right"}
    assert out.arms["hw_right"].position[:3] == pytest.approx([1.0 + 1.0, 2.0, 3.0 - 0.5])
    assert out.arms["hw_right"].axis_mask == 0x3F


def test_clutch_release_freezes_and_regrip_rebases():
    rig = Rig(make(translation_gain=(1.0, 0.1, 0.01), max_step=(10.0,) * 6))
    rig.ctrl[0].grip = 1.0
    rig.step()
    rig.ctrl[0].position = (0.001, 0.0, 0.0)
    rig.step()
    x1 = rig.arm["hw_right"][0]
    assert x1 == pytest.approx(2.0)
    rig.ctrl[0].grip = 0.0
    rig.ctrl[0].position = (0.050, 0.0, 0.0)                     # 松开离合后挪手：不动
    assert rig.step(3).arms == {}
    rig.ctrl[0].grip = 0.5                                       # 滞回区：仍未接合
    assert rig.step().arms == {}
    rig.ctrl[0].grip = 1.0
    rig.step()                                                   # 重新取参考
    rig.ctrl[0].position = (0.051, 0.0, 0.0)
    rig.step()
    assert rig.arm["hw_right"][0] == pytest.approx(x1 + 1.0)


def test_clutch_hysteresis_keeps_engaged_between_thresholds():
    rig = Rig(make(max_step=(10.0,) * 6))
    rig.ctrl[0].grip = 1.0
    rig.step()
    rig.ctrl[0].grip = 0.5
    assert rig.step().sides[0].clutch


def test_step_limit_and_soft_limit():
    side = SideConfig("hw_right", soft_max=(2.5, 37.5, 37.5, 180, 70, 7.5))
    rig = Rig(make(translation_gain=(1.0, 0.1, 0.01), max_step=(0.2,) * 6,
                   sides=(side, SideConfig("hw_left"))))
    rig.ctrl[0].grip = 1.0
    rig.step()
    rig.ctrl[0].position = (0.010, 0.0, 0.0)                     # 想走 +10 mm
    out = rig.step()
    assert out.arms["hw_right"].position[0] == pytest.approx(1.2)  # 单周期 0.2
    rig.step(20)
    assert rig.arm["hw_right"][0] == pytest.approx(2.5)          # 软限位
    rig.ctrl[0].position = (0.0095, 0.0, 0.0)                    # 手只回拉 0.5 mm：立即离开限位，不走空程
    rig.step()
    assert rig.arm["hw_right"][0] == pytest.approx(2.3)          # 第一周期就往回走（步长限幅 0.2）
    rig.step(2)
    assert rig.arm["hw_right"][0] == pytest.approx(2.0)          # 2.5 − 0.5，没有被限位外的空程吞掉


def test_rotation_only_while_secondary_held():
    rig = Rig(make(rotation_gain=(0.5, 0.1, 0.01), max_step=(10.0,) * 6))
    rig.ctrl[1].grip = 1.0
    rig.step()
    rig.ctrl[1].orientation = quat_z(10)
    rig.step()
    assert rig.arm["hw_left"][5] == pytest.approx(0.0)           # 未按 B/Y：不转
    rig.ctrl[1].secondary = True
    rig.step()                                                   # 按下沿：重新取旋转参考
    rig.ctrl[1].orientation = quat_z(14)
    rig.step()
    assert rig.arm["hw_left"][5] == pytest.approx(2.0)           # (14-10) × 0.5
    rig.ctrl[1].secondary = False
    rig.ctrl[1].orientation = quat_z(30)
    rig.step(3)
    assert rig.arm["hw_left"][5] == pytest.approx(2.0)           # 松开冻结


def test_gear_cycles_and_rebases_without_jump():
    rig = Rig(make(translation_gain=(1.0, 0.1, 0.01), max_step=(10.0,) * 6))
    rig.ctrl[0].grip = 1.0
    rig.step()
    rig.ctrl[0].position = (0.002, 0.0, 0.0)
    rig.step()
    x = rig.arm["hw_right"][0]
    rig.ctrl[1].primary = True                                   # 任一手 A/X 上升沿
    out = rig.step()
    assert out.gear == 1 and rig.arm["hw_right"][0] == pytest.approx(x)
    rig.step(3)                                                  # 按住不重复切档
    assert rig.m.gear == 1
    rig.ctrl[0].position = (0.012, 0.0, 0.0)                     # 中档：+10 mm × 0.1
    rig.step()
    assert rig.arm["hw_right"][0] == pytest.approx(x + 1.0)


def test_gates_release_clutch():
    rig = Rig(make(max_step=(10.0,) * 6))
    rig.ctrl[0].grip = 1.0
    rig.step()
    assert rig.m._s[0].clutch
    rig.active = False
    out = rig.step()
    assert out.arms == {} and out.grippers == {} and not rig.m._s[0].clutch and "safety" in out.sides[0].blocker
    rig.active = True
    rig.step()
    rig.t += 1.0                                                 # PICO 数据过期
    out = rig.m.step(rig.t, True, rig.ctrl, rig.t - 0.3, rig.arm, rig.grip)
    assert out.arms == {} and "超时" in out.sides[0].blocker and not rig.m._s[0].clutch
    rig.ctrl[0].tracked = False
    assert "未跟踪" in rig.step().sides[0].blocker
    rig.ctrl[0].tracked = True
    rig.arm["hw_right"] = None
    assert "无臂状态" in rig.step().sides[0].blocker


def test_deadband_and_hysteresis_suppress_jitter():
    rig = Rig(make(deadband_mm=0.05, hysteresis=(0.01,) * 6, translation_gain=(1.0, 0.1, 0.01),
                   max_step=(10.0,) * 6))
    rig.ctrl[0].grip = 1.0
    rig.step()
    for dx in (0.00003, -0.00002, 0.00004):                      # 30 µm 级抖动：在死区内
        rig.ctrl[0].position = (dx, 0.0, 0.0)
        assert rig.step().arms["hw_right"].position[0] == pytest.approx(1.0)
    rig.ctrl[0].position = (0.000055, 0.0, 0.0)                  # 超死区 5 µm → 输出 0.005 mm < 回差
    assert rig.step().arms["hw_right"].position[0] == pytest.approx(1.0)
    rig.ctrl[0].position = (0.0002, 0.0, 0.0)
    out = rig.step()
    assert out.arms["hw_right"].position[0] == pytest.approx(1.0 + 0.15)


def test_joystick_jog_on_selected_axis():
    rig = Rig(make(joystick_speed=(1.0, 0.1, 0.01), max_step=(10.0,) * 6))
    rig.ctrl[0].grip = 1.0
    rig.step()
    rig.ctrl[0].joystick = (0.0, 1.0)
    rig.step(10)
    assert rig.arm["hw_right"][2] == pytest.approx(3.0 + 0.2, abs=1e-6)   # 1 mm/s × 0.2 s
    rig.ctrl[0].joystick = (0.0, 0.1)                            # 死区内
    z = rig.arm["hw_right"][2]
    rig.step(5)
    assert rig.arm["hw_right"][2] == pytest.approx(z)


def test_axis_map_sign_and_disabled_axis():
    side = SideConfig("hw_left", axis_map=(1, 0, 2, 3, 4, 5), axis_sign=(-1, 1, 1, 1, 1, 1),
                      enabled_axes=(True, True, True, True, True, False))
    rig = Rig(make(translation_gain=(1.0, 0.1, 0.01), max_step=(10.0,) * 6, sides=(SideConfig("hw_right"), side)))
    rig.arm["hw_left"] = [5.0, 7.0, 0.0, 0.0, 0.0, 0.0]          # 物理 X=5, Y=7 → 语义 X=-7, Y=5
    rig.ctrl[1].grip = 1.0
    rig.step()
    rig.ctrl[1].position = (0.001, 0.0, 0.0)                     # 语义 X +1
    out = rig.step()
    cmd = out.arms["hw_left"]
    assert cmd.position[1] == pytest.approx(7.0 - 1.0)           # 语义 X → 物理轴 1，符号 −1
    assert cmd.position[0] == pytest.approx(5.0)
    assert cmd.axis_mask == 0b011111 and cmd.max_velocity[5] == 0.0


def test_trigger_to_gripper_with_deadband_and_rate_limit():
    rig = Rig(make(gripper_min_interval_s=0.05))
    out = rig.step()
    assert out.grippers["hw_right"].opening_mm == pytest.approx(10.0)    # 默认全开，首帧下发
    assert out.grippers["hw_left"].opening_mm == pytest.approx(10.0)
    assert rig.step().grippers == {}                             # 不变不发
    rig.ctrl[0].trigger = 1.0
    out = rig.step()
    assert out.grippers == {}                                    # 距上次 40 ms < 50 ms
    out = rig.step()
    assert out.grippers["hw_right"].opening_mm == pytest.approx(0.0)
    rig.ctrl[0].trigger = 0.998                                  # 0.02 mm < 死区
    rig.step(5)
    assert rig.m._s[0].gripper_last == pytest.approx(0.0)


def test_one_euro_smooths_jitter_and_tracks_motion():
    f = OneEuro(min_cutoff=1.0, beta=0.5)
    out = [f([0.001 * (-1) ** i], i * 0.01)[0] for i in range(100)]
    assert max(abs(v) for v in out[50:]) < 0.0006                # 静止抖动被压
    f.reset()
    ramp = [f([0.1 * i * 0.01], i * 0.01)[0] for i in range(100)]
    assert 0.08 < ramp[-1] <= 0.099                              # 匀速 0.1/s 时滞后约 0.1 s 以内


def test_rotvec():
    assert q_to_rotvec_deg(quat_z(30))[2] == pytest.approx(30.0)
    assert q_to_rotvec_deg((0.0, 0.0, -math.sin(math.radians(15)), -math.cos(math.radians(15))))[2] == pytest.approx(30.0)


def test_clutch_anchor_uses_fresh_cmd_pos_and_resets_filter():
    """Round 8 评审 ①：重新接合时锚点取当前指令位置（不沿用松开前的内部目标），首帧零阶跃。"""
    rig = Rig(make(translation_gain=(1.0, 0.1, 0.01), max_step=(10.0,) * 6, one_euro_min_cutoff=1.0,
                   one_euro_beta=0.0))
    rig.ctrl[0].grip = 1.0
    rig.step()
    rig.ctrl[0].grip = 0.0
    rig.step()
    rig.arm["hw_right"] = [4.0, 2.0, 3.0, 0.0, 0.0, 0.0]         # 期间臂被别处移动（如回零 / 手动点动）
    rig.ctrl[0].position = (0.3, 0.0, 0.0)                       # 手也挪了很远（滤波器若不重置会拖尾）
    rig.ctrl[0].grip = 1.0
    rig.step()
    out = rig.step()
    assert out.arms["hw_right"].position[0] == pytest.approx(4.0)


def test_unmapped_hand_is_ignored():
    rig = Rig(make(sides=(SideConfig("hw_right"), SideConfig(""))))
    rig.ctrl[1].grip = 1.0
    out = rig.step(2)
    assert "hw_left" not in out.arms and "hw_left" not in out.grippers and out.sides[1].blocker == "未映射到硬件臂"


def test_gripper_pickup_does_not_snap_open_on_entering_teleop():
    """Round 9 评审 B-23：夹爪正夹着零件（1.5 mm）时进入遥操作，扳机松开也不能弹开；对位后才跟随。"""
    rig = Rig(make(gripper_pickup_mm=0.5, gripper_min_interval_s=0.0))
    rig.grip["hw_right"] = 1.5
    out = rig.step()
    assert out.grippers["hw_left"].opening_mm == pytest.approx(10.0)              # 右手那侧本来就是全开，直接接管
    assert "hw_right" not in out.grippers and not out.sides[0].gripper_synced     # 扳机 0 → 10 mm，远离 1.5 mm
    assert "hw_right" not in rig.step(2).grippers
    rig.ctrl[0].trigger = 0.5                                                      # 5 mm：仍未对上
    assert "hw_right" not in rig.step().grippers
    rig.ctrl[0].trigger = 0.87                                                     # 1.3 mm：对上（差 0.2 mm）
    out = rig.step()
    assert out.sides[0].gripper_synced and out.grippers["hw_right"].opening_mm == pytest.approx(1.3)
    rig.ctrl[0].trigger = 0.5                                                      # 之后正常跟随
    assert rig.step().grippers["hw_right"].opening_mm == pytest.approx(5.0)


def test_gripper_needs_known_opening_and_resyncs_after_gate():
    rig = Rig(make(gripper_min_interval_s=0.0))
    rig.grip["hw_right"] = None                                                    # 未初始化 / 离线：不接管
    assert "hw_right" not in rig.step(3).grippers
    rig.grip["hw_right"] = 10.0
    assert rig.step().grippers["hw_right"].opening_mm == pytest.approx(10.0)
    rig.active = False                                                             # 离开遥操作期间被别处闭合到 2 mm
    rig.step()
    rig.grip["hw_right"] = 2.0
    rig.active = True
    rig.ctrl[0].trigger = 0.01                                                     # 轻碰扳机：9.9 mm，不弹开
    assert "hw_right" not in rig.step(3).grippers


def test_tracking_jump_releases_clutch_and_requires_regrip():
    """Round 9 评审 B-24：PICO 视觉重定位导致单帧大跳变 → 松离合；必须先松开握持键再重捏。"""
    rig = Rig(make(translation_gain=(1.0, 0.1, 0.01), max_step=(10.0,) * 6))
    rig.ctrl[0].grip = 1.0
    rig.step()
    rig.ctrl[0].position = (0.001, 0.0, 0.0)
    rig.step()
    x = rig.arm["hw_right"][0]
    rig.ctrl[0].position = (0.101, 0.0, 0.0)                                       # 单帧 10 cm
    out = rig.step()
    assert "hw_right" not in out.arms and not out.sides[0].clutch and "跳变" in out.sides[0].blocker
    assert rig.arm["hw_right"][0] == pytest.approx(x)
    assert "需先松开" in rig.step(3).sides[0].blocker                              # 一直捏着也不会自动重新接合
    rig.ctrl[0].grip = 0.0
    rig.step()
    rig.ctrl[0].grip = 1.0
    out = rig.step()
    assert out.sides[0].clutch and out.sides[0].blocker == "已取参考"


def test_tracking_jump_in_rotation_and_quaternion_normalisation():
    rig = Rig(make(max_step=(10.0,) * 6))
    rig.ctrl[1].grip = 1.0
    rig.step()
    rig.ctrl[1].orientation = (0.0, 0.0, 0.0, 2.0)                                  # 非单位四元数：归一化后与参考相同
    assert rig.step().sides[1].clutch
    rig.ctrl[1].orientation = quat_z(20)                                           # 单帧 20° > 15°
    out = rig.step()
    assert not out.sides[1].clutch and "跳变" in out.sides[1].blocker


def test_jump_while_unclutched_is_harmless():
    rig = Rig(make())
    rig.ctrl[0].position = (0.5, 0.0, 0.0)                                         # 未接合时跳变：不拦
    rig.step()
    rig.ctrl[0].grip = 1.0
    assert rig.step().sides[0].blocker == "已取参考"


def test_gripper_keepalive_resends_while_holding():
    """R-03：扳机不动时按 gripper_keepalive_s 重发当前指令，录制器的 grip_cmd 不会过期回退成实测开口。"""
    rig = Rig(make(gripper_min_interval_s=0.0, gripper_keepalive_s=0.3))
    assert rig.step().sides[0].gripper_synced                               # 全开处接管
    rig.ctrl[0].trigger = 0.85                                              # 1.5 mm
    sent = [(rig.t, out.grippers["hw_right"].opening_mm) for out in (rig.step() for _ in range(int(2.0 / DT)))
            if "hw_right" in out.grippers]
    rig.grip["hw_right"] = 2.1                                              # 被零件顶住：实测 2.1 mm
    sent += [(rig.t, out.grippers["hw_right"].opening_mm) for out in (rig.step() for _ in range(int(2.0 / DT)))
             if "hw_right" in out.grippers]
    assert all(v == pytest.approx(1.5) for _, v in sent)                   # 一直是 1.5 mm（施压），不跟随实测
    gaps = [b[0] - a[0] for a, b in zip(sent, sent[1:])]
    assert gaps and max(gaps) <= 0.3 + DT + 1e-9                           # 间隔不超过保活周期（远小于 1 s）
    rig2 = Rig(make(gripper_min_interval_s=0.0, gripper_keepalive_s=0.0))  # 0 = 关闭保活
    rig2.step()
    assert all("hw_right" not in rig2.step().grippers for _ in range(100))


def test_gripper_offline_at_runtime_drops_sync():
    """R-10：已对位接管后夹爪短时离线（current=None），清除对位；恢复后须重新对位，不按旧扳机猛跳。"""
    rig = Rig(make(gripper_min_interval_s=0.0))
    assert rig.step().sides[0].gripper_synced
    rig.grip["hw_right"] = None
    out = rig.step()
    assert not out.sides[0].gripper_synced and "hw_right" not in out.grippers
    rig.grip["hw_right"] = 2.0                                              # 重初始化后停在 2 mm，扳机仍松开（10 mm）
    assert "hw_right" not in rig.step(5).grippers
    rig.ctrl[0].trigger = 0.8                                               # 扳机对上 2 mm 才重新接管
    assert rig.step().grippers["hw_right"].opening_mm == pytest.approx(2.0)
