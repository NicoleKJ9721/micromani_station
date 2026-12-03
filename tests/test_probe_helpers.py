"""探底脚本中可单独测试的辅助函数（Round 2 评审的两处非阻塞优化）。"""
from __future__ import annotations

import sys
from dataclasses import dataclass
from pathlib import Path

TOOLS = Path(__file__).resolve().parents[1] / "tools"
sys.path.insert(0, str(TOOLS))

import mc600_probe  # noqa: E402
import pgea_probe  # noqa: E402


@dataclass
class FakeState:
    position_permille: int
    grip_state: int
    initialized: bool = True
    current_raw: int = 0
    temperature_raw: int = 30
    error_code: int = 0

    @property
    def settled(self) -> bool:
        return self.grip_state in (1, 2, 3)


class ScriptedGripper:
    """按脚本依次返回状态；脚本走完后保持最后一个状态。"""

    def __init__(self, script: list[FakeState]):
        self.script = script
        self.i = 0

    def read_state(self) -> FakeState:
        st = self.script[min(self.i, len(self.script) - 1)]
        self.i += 1
        return st


def test_trace_ignores_stale_arrived_far_from_target():
    """起跑时不在目标、且仍是上一个动作的“到位”：不能当成结束（评审指出的问题）。"""
    stale = [FakeState(1000, 1)] * 15                      # 约 0.3 s 陈旧到位
    moving = [FakeState(p, 0) for p in (900, 600, 300, 100)]
    done = [FakeState(0, 1)]
    rows = pgea_probe.trace_until_settled(ScriptedGripper(stale + moving + done), target=0, timeout_s=3.0,
                                          min_obs_s=0.05)
    assert rows[-1]["pos"] == 0 and rows[-1]["grip"] == 1
    assert any(r["grip"] == 0 for r in rows)


def test_trace_stops_when_blocked_by_object():
    """动过之后停在远处（夹住物体）属于正常结束。"""
    script = [FakeState(1000, 1), FakeState(800, 0), FakeState(500, 0), FakeState(420, 2)]
    rows = pgea_probe.trace_until_settled(ScriptedGripper(script), target=0, timeout_s=3.0, min_obs_s=0.0)
    assert rows[-1]["pos"] == 420 and rows[-1]["grip"] == 2


def test_trace_already_at_target_ends_after_min_obs():
    rows = pgea_probe.trace_until_settled(ScriptedGripper([FakeState(1000, 1)]), target=1000, timeout_s=3.0,
                                          min_obs_s=0.05)
    assert 0.05 <= rows[-1]["t"] < 1.0


def test_trace_times_out_if_never_moves():
    rows = pgea_probe.trace_until_settled(ScriptedGripper([FakeState(1000, 1)]), target=0, timeout_s=0.3,
                                          min_obs_s=0.0)
    assert rows[-1].get("note") == "超时"


def test_decode_limit_inputs():
    raw = (1 << 0) | (1 << 4) | (1 << 17)                   # X 负限、Y 正限、C 原点
    d = mc600_probe.decode_limit_inputs(raw)
    assert d["X"] == {"neg": 1, "pos": 0, "home": 0}
    assert d["Y"] == {"neg": 0, "pos": 1, "home": 0}
    assert d["C"] == {"neg": 0, "pos": 0, "home": 1}
    assert d["Z"] == {"neg": 0, "pos": 0, "home": 0}
