"""端到端：pty 虚拟串口 + 模拟器 + 探底脚本（真实 pyserial 路径）。约 20 s。"""
from __future__ import annotations

import json
import subprocess
import sys
import time
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
TOOLS = ROOT / "tools"
pytestmark = pytest.mark.skipif(sys.platform != "linux", reason="需要 Linux pty")


def start_sim(*args: str) -> tuple[subprocess.Popen, str]:
    proc = subprocess.Popen([sys.executable, str(TOOLS / "sim_serial.py"), *args],
                            stdout=subprocess.PIPE, text=True)
    line = proc.stdout.readline()
    assert "ready on" in line, line
    return proc, line.split("ready on ")[1].split()[0]


def run_probe(script: str, *args: str) -> dict:
    out = subprocess.run([sys.executable, str(TOOLS / script), *args],
                         capture_output=True, text=True, timeout=120)
    assert out.returncode == 0, out.stdout[-3000:] + out.stderr[-3000:]
    path = out.stdout.strip().splitlines()[-1].split("报告已写入 ")[1]
    return json.loads(Path(path).read_text(encoding="utf-8"))


@pytest.mark.parametrize("codec, policy, layout, expect", [
    ("m4", "retarget", "dll84", "支持"),
    ("legacy", "reject", "doc60", "拒收"),
])
def test_mc600_probe(tmp_path, codec, policy, layout, expect):
    proc, port = start_sim("mc600", "--codec", codec, "--busy-policy", policy, "--group-layout", layout)
    try:
        rep = run_probe("mc600_probe.py", "--port", port, "--samples", "40", "--allow-motion", "--yes",
                        "--stream-hz", "30,50", "--test-change-speed", "--test-group-frame",
                        "--out", str(tmp_path / "r.json"))
    finally:
        proc.terminate()
    assert rep["verdicts"]["帧格式"] == codec
    assert rep["verdicts"]["运动中改目标"].startswith(expect)
    assert rep["通信计时"]["query_all_pos"]["failures"] == 0
    streams = rep["3. 连续下发目标"]
    assert rep["motion_test"] == {"axis": "X", "kind": "linear", "dist": 0.05}
    assert all(v["repr"] == "u32" and v["value"] == "0x7" for v in rep["SIGNAL_LEVEL（参数 7，只读）"].values())
    assert rep["verdicts"]["群组帧布局"].endswith(f"['{layout}']")
    if policy == "retarget":
        assert all(s["statuses"] == {"0x00": s["statuses"]["0x00"]} for s in streams)
        assert streams[0]["achieved_hz"] > 25
    # reject 模式下，若每个小步在一个周期内走完，连续下发也不会被拒（真机有加减速，需实测）
    assert abs(rep["final_position"][0]) < 1e-4      # 测完回到起点


def test_pgea_probe(tmp_path):
    proc, port = start_sim("pgea", "--slave", "3")
    try:
        rep = run_probe("pgea_probe.py", "--port", port, "--samples", "40", "--allow-motion", "--yes",
                        "--out", str(tmp_path / "g.json"))
    finally:
        proc.terminate()
    v = rep["verdicts"]
    assert v["从站ID"] == "[3]"
    assert v["断使能"].endswith("✓")
    assert rep["4. 扳机映射模拟"]["sent"] > 10


def test_mc600_probe_refuses_out_of_range(tmp_path):
    proc, port = start_sim("mc600")
    try:
        out = subprocess.run([sys.executable, str(TOOLS / "mc600_probe.py"), "--port", port, "--samples", "5",
                              "--allow-motion", "--yes", "--axis", "5", "--dist", "0.5",
                              "--out", str(tmp_path / "x.json")], capture_output=True, text=True, timeout=60)
        assert out.returncode == 2 and "tilt" in out.stderr
        out = subprocess.run([sys.executable, str(TOOLS / "mc600_probe.py"), "--port", port, "--samples", "5",
                              "--allow-motion", "--yes", "--axis", "3", "--test-change-speed",
                              "--out", str(tmp_path / "y.json")], capture_output=True, text=True, timeout=60)
        assert out.returncode == 2 and "直线轴" in out.stderr
    finally:
        proc.terminate()
