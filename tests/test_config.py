"""config/sides.yaml 加载与校验。"""
from __future__ import annotations

import copy
from pathlib import Path

import pytest
import yaml

from micromani_hw.config import ConfigError, load, parse

ROOT = Path(__file__).resolve().parents[1]
REPO_CFG = ROOT / "config" / "sides.yaml"


@pytest.fixture()
def raw():
    return yaml.safe_load(REPO_CFG.read_text(encoding="utf-8"))


def test_repo_config_loads_and_crosses_sides():
    cfg = load(REPO_CFG)
    assert cfg.operator_to_hw == {"left": "hw_right", "right": "hw_left"}
    assert set(cfg.arms) == {"hw_left", "hw_right"}
    assert cfg.mc600_params("hw_left")["port"] == "/dev/micromani/mc600_hw_left"
    assert cfg.pgea_params("hw_right")["side"] == "hw_right"
    sp = cfg.safety_params()
    assert sp["arms"] == ["hw_left", "hw_right"] and sp["grippers"] == ["hw_left", "hw_right"]
    assert sp["require_xr"] is True
    tp = cfg.teleop_params()
    assert tp["left_hand_arm"] == "hw_right" and tp["right_hand_arm"] == "hw_left"
    assert tp["left_soft_max"][5] == 7.5 and len(tp["left_frame"]) == 9


def test_rotated_frame_is_accepted(raw):
    """R-09：绕 z 转 90° 是合法旋转（det = +1）。"""
    raw["nodes"]["teleop_mapper"]["left_frame"] = [0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0]
    parse(raw)


def test_single_arm_without_gripper(raw):
    raw["arms"].pop("hw_right")
    raw["arms"]["hw_left"].pop("pgea")
    raw["operator_to_hw"] = {"left": "", "right": "hw_left"}
    cfg = parse(raw)
    assert cfg.safety_params()["grippers"] == [""]               # 节点约定：空串表示不需要夹爪
    assert cfg.teleop_params()["left_hand_arm"] == ""
    with pytest.raises(ConfigError, match="没有配置夹爪"):
        cfg.pgea_params("hw_left")


@pytest.mark.parametrize("mutate, msg", [
    (lambda r: r.__setitem__("contract", "other"), "contract"),
    (lambda r: r["arms"]["hw_left"].__setitem__("axis_map", [0, 0, 2, 3, 4, 5]), "排列"),
    (lambda r: r["arms"]["hw_left"].__setitem__("axis_sign", [1, 2, 1, 1, 1, 1]), "±1"),
    (lambda r: r["arms"]["hw_left"].__setitem__("soft_min", [30.0, -37.5, -37.5, -180.0, -70.0, -7.5]), "软限位"),
    (lambda r: r["arms"]["hw_left"].__setitem__("soft_max", [1.0, 2.0]), "长度 6"),
    (lambda r: r.__setitem__("operator_to_hw", {"left": "hw_left", "right": "hw_left"}), "同一只臂"),
    (lambda r: r["arms"].pop("hw_right"), "arms 里没有"),
    (lambda r: r["arms"]["hw_left"]["mc600"].pop("port"), "缺少 port"),
    (lambda r: r["arms"].__setitem__("hw_middle", {}), "只能包含"),
    # R-09：真机标定的手性护栏与串口查重
    (lambda r: r["nodes"]["teleop_mapper"].__setitem__("left_frame", [-1.0, 0, 0, 0, 1, 0, 0, 0, 1]), "行列式"),
    (lambda r: r["nodes"]["teleop_mapper"].__setitem__("right_frame", [2.0, 0, 0, 0, 1, 0, 0, 0, 1]), "正交"),
    (lambda r: r["nodes"]["teleop_mapper"].__setitem__("right_frame", [1.0, 0, 0, 0, 1, 0, 0, 0]), "9 个"),
    (lambda r: r["arms"]["hw_right"]["pgea"].__setitem__("port", "/dev/micromani/mc600_hw_left"), "重复"),
    (lambda r: r["arms"]["hw_left"]["hkvl"].__setitem__("port", "/dev/micromani/pgea_hw_left"), "重复"),
])
def test_validation_errors(raw, mutate, msg):
    bad = copy.deepcopy(raw)
    mutate(bad)
    with pytest.raises(ConfigError, match=msg):
        parse(bad)
