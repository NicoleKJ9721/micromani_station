"""HKVL-36A（B-29，不需要 ROS）：协议用旧平台真机抓包验证、分帧重同步、去皮两段式、方向与低通。"""
from __future__ import annotations

import math
import struct

import pytest

from micromani_hw.hkvl.protocol import (Accumulator, HkvlParser, crc16_modbus, encode_frame, residual_blocker,
                                        stability_blocker)
from micromani_hw.hkvl.sensor import HkvlSensor
from micromani_hw.hkvl.sim import HkvlSim

# 旧平台 hal/tests/fixtures/hkvl_active_v1_frames.hex：2026-07-27 在 1 Mbps 只读抓到的真机帧
REAL = [bytes.fromhex("53 54 40 4D 13 40 00 E8 4B BF 00 CD 73 C0 00 B0 7A BD 00 00 38 BB 00 40 E6 BC F2 7D"),
        bytes.fromhex("53 54 00 03 D3 3F 00 E3 8A BF 80 5D 4B C0 00 00 B2 3C 00 00 9D BB 00 A0 B8 3C ED 71")]


def test_real_frames_decode():
    for f in REAL:
        assert crc16_modbus(f[:26]) == f[26] | (f[27] << 8)
    p = HkvlParser()
    got = p.feed(b"".join(REAL))
    assert len(got) == 2 and p.stats.valid_frames == 2 and p.stats.crc_errors == 0
    exp = struct.unpack("<6f", REAL[0][2:26])
    assert got[0] == pytest.approx(exp) and got[0][0] == pytest.approx(2.30159, abs=1e-4)
    assert encode_frame(got[1]) == REAL[1]                       # 编码与真机字节逐位一致


def test_parser_resync_split_crc_and_nonfinite():
    p = HkvlParser()
    data = b"\x00\x53\xff" + REAL[0] + REAL[1]
    assert p.feed(data[:10]) == [] and len(p.feed(data[10:])) == 2       # 分包
    assert p.stats.resync_bytes == 3
    bad = bytearray(REAL[0])
    bad[10] ^= 0x01                                              # 破坏数据 → CRC 错，丢 1 字节重同步
    assert len(p.feed(bytes(bad) + REAL[1])) == 1 and p.stats.crc_errors == 1
    assert len(p.feed(encode_frame([math.nan, 0, 0, 0, 0, 0]) + REAL[0])) == 1
    assert p.stats.non_finite_frames == 1 and p.stats.valid_frames == 4


def test_accumulator_and_blockers():
    a = Accumulator()
    for i in range(200):
        a.add([1000.0 + (0.01 if i % 2 else -0.01)] * 3 + [0.001] * 3)
    s = a.stats()
    assert s.count == 200 and s.mean[0] == pytest.approx(1000.0) and s.std[0] == pytest.approx(0.01, rel=1e-6)
    assert s.p2p[0] == pytest.approx(0.02) and stability_blocker(s) == ""
    assert "残差" in residual_blocker(s)                         # 均值 1000 N 不是零
    a.add([1000.5] * 6)
    assert "峰峰值" in stability_blocker(a.stats()) or "标准差" in stability_blocker(a.stats())
    with pytest.raises(ValueError):
        a.add([math.inf] * 6)


def feed_sim(sensor, sim, t0, seconds, batch=10):
    t = t0
    while t < t0 + seconds - 1e-9:
        sensor.feed(sim.frames(t, batch), t + batch * 0.001)
        t = round(t + batch * 0.001, 6)
    return t


def test_tare_axis_sign_and_lowpass():
    sim = HkvlSim(seed=1)
    sim.still = True
    s = HkvlSensor(axis_sign=(1, -1, 1, 1, 1, -1), lowpass_cutoff_hz=10.0)
    t = feed_sim(s, sim, 0.0, 0.2)
    assert s.latest.tared[0] == pytest.approx(0.8, abs=0.05) and s.latest.tared[1] == pytest.approx(0.5, abs=0.05)
    assert 900 < s.sample_hz(t) < 1100
    job = s.start_tare(200, t)
    with pytest.raises(RuntimeError):
        s.start_tare(200, t)
    t = feed_sim(s, sim, t, 0.5)
    assert job.done.is_set() and job.ok, job.message
    assert s.bias == pytest.approx(sim.bias, abs=0.01)
    assert all(abs(v) < 0.05 for v in s.latest.tared[:3])
    sim.still = False                                            # 加载：Fz 尖峰经过低通被削，未滤波值保留峰值
    sim.spike_period = 1.0
    peak_raw = peak_f = 0.0
    tt = t
    for _ in range(100):
        for smp in s.feed(sim.frames(tt, 10), tt + 0.01):
            peak_raw = min(peak_raw, smp.tared[2])
            peak_f = min(peak_f, smp.filtered[2])
        tt += 0.01
    assert peak_raw < -3.0 and peak_raw < peak_f < -1.0


def test_tare_rejects_motion_backlog_and_timeout():
    sim = HkvlSim(seed=2)                                        # 有缓变信号 + 尖峰：不静止
    sim.spike_period = 0.3
    s = HkvlSensor()
    t = feed_sim(s, sim, 0.0, 0.1)
    job = s.start_tare(200, t)
    t = feed_sim(s, sim, t, 0.5)
    assert job.done.is_set() and not job.ok and ("峰峰值" in job.message or "标准差" in job.message)
    assert s.bias == [0.0] * 6                                   # 失败保留旧零点
    sim2 = HkvlSim(seed=3)
    sim2.still = True
    job = s.start_tare(200, t)
    s.feed(sim2.frames(t, 250), t + 0.001)                       # 250 帧同一时刻到达：积压数据
    assert job.done.is_set() and not job.ok and "跨" in job.message
    job = s.start_tare(200, t)
    s.check_timeout(t + 2.5)                                     # 断流：超时
    assert job.done.is_set() and not job.ok and "超时" in job.message
    with pytest.raises(ValueError):
        s.start_tare(50, t)
    with pytest.raises(ValueError):
        HkvlSensor(axis_sign=(1, 1, 1, 1, 1, 0))


def test_config_hkvl():
    from pathlib import Path
    import yaml
    from micromani_hw.config import ConfigError, load, parse
    root = Path(__file__).resolve().parents[1]
    st = load(root / "config" / "sides.yaml")
    p = st.hkvl_params("hw_right")
    assert p["port"] == "/dev/micromani/hkvl_hw_right" and p["baud"] == 1_000_000 and p["axis_sign"] == [1.0] * 6
    assert p["lowpass_cutoff_hz"] == 10.0
    data = yaml.safe_load((root / "config" / "sides.yaml").read_text(encoding="utf-8"))
    data["arms"]["hw_left"]["hkvl"]["axis_sign"] = [1, 1, 2, 1, 1, 1]
    with pytest.raises(ConfigError):
        parse(data)
    del data["arms"]["hw_left"]["hkvl"]
    assert parse(data).arms["hw_left"].hkvl is None
