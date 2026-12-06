"""UVC 控件（B-31）：v4l2-ctl 输出解析、下发顺序、范围检查、保存与恢复默认。"""
from __future__ import annotations

from micromani_hw.camera.v4l2ctl import CameraControls, CameraControlStore, ordered, parse_controls

SAMPLE = """
User Controls

                     brightness 0x00980900 (int)    : min=-64 max=64 step=1 default=0 value=10
                           gain 0x00980913 (int)    : min=0 max=100 step=1 default=0 value=0
      white_balance_automatic 0x0098090c (bool)   : default=1 value=1
           power_line_frequency 0x00980918 (menu)   : min=0 max=2 default=1 value=1 (50 Hz)
				0: Disabled
				1: 50 Hz
				2: 60 Hz
      white_balance_temperature 0x0098091a (int)    : min=2800 max=6500 step=1 default=4600 value=4600 flags=inactive

Camera Controls

                  auto_exposure 0x009a0901 (menu)   : min=0 max=3 default=3 value=3 (Aperture Priority Mode)
				1: Manual Mode
				3: Aperture Priority Mode
         exposure_time_absolute 0x009a0902 (int)    : min=1 max=5000 step=1 default=157 value=157 flags=inactive
     exposure_dynamic_framerate 0x009a0903 (bool)   : default=0 value=1
              focus_absolute 0x009a090a (int)    : min=0 max=250 step=5 default=0 value=0 flags=read-only, inactive
                 pan_speed 0x009a0920 (int)    : min=-1 max=1 step=1 default=0 value=0 flags=read-only
"""


def test_parse_controls_new_and_menus():
    cs = {c.name: c for c in parse_controls(SAMPLE)}
    assert cs["brightness"].value == 10 and cs["brightness"].min == -64
    assert cs["white_balance_automatic"].type == "bool" and cs["white_balance_automatic"].max == 1
    assert cs["power_line_frequency"].menu == {0: "Disabled", 1: "50 Hz", 2: "60 Hz"}
    assert cs["auto_exposure"].menu == {1: "Manual Mode", 3: "Aperture Priority Mode"}
    assert cs["exposure_time_absolute"].inactive and not cs["gain"].inactive
    # R-07：多标志“read-only, inactive”整段解析，不在 “-” / “,” 处截断
    assert cs["focus_absolute"].read_only and cs["focus_absolute"].inactive
    assert cs["pan_speed"].read_only and not cs["pan_speed"].inactive
    assert not cs["exposure_time_absolute"].read_only


def test_switches_go_first():
    assert [k for k, _ in ordered({"exposure_time_absolute": 100, "gain": 3, "auto_exposure": 1})][0] == "auto_exposure"


class FakeV4L2:
    def __init__(self):
        self.calls: list[list[str]] = []
        self.fail = set()

    def __call__(self, cmd, timeout):
        self.calls.append(cmd)
        if "--list-ctrls-menus" in cmd:
            return 0, SAMPLE, ""
        name = cmd[-1].split("=")[0]
        return (1, "", "VIDIOC_S_EXT_CTRLS: failed: Permission denied") if name in self.fail else (0, "", "")


def test_camera_controls_apply_save_reset(tmp_path):
    run = FakeV4L2()
    store = CameraControlStore(tmp_path / "camera_controls.json")
    ctl = CameraControls(store, {"global": "0", "wrist_left": "sim", "microscope": ""}, run)
    errors, desc = ctl.apply("global", {"exposure_time_absolute": 300, "auto_exposure": 1, "gain": 500, "nope": 1})
    assert len(errors) == 2 and any("gain" in e for e in errors) and any("nope" in e for e in errors)
    sets = [c[-1] for c in run.calls if "-c" in c]
    assert sets == ["auto_exposure=1", "exposure_time_absolute=300"]          # 开关在前；越界 / 未知不下发
    assert run.calls[0][2] == "/dev/video0"
    assert CameraControlStore(tmp_path / "camera_controls.json").get("global") == {"exposure_time_absolute": 300,
                                                                                  "auto_exposure": 1}
    assert desc["saved"]["auto_exposure"] == 1
    run.fail = {"power_line_frequency"}
    errors, _ = ctl.apply("global", {"power_line_frequency": 2})
    assert errors and "power_line_frequency" not in store.get("global")    # 下发失败的不保存
    errors, _ = ctl.apply("global", {"auto_exposure": 2})                     # 范围内但不在菜单里
    assert errors and "菜单" in errors[0]
    run.fail = set()
    errors, desc = ctl.reset("global")
    assert not errors and desc["saved"] == {} and "brightness=0" in [c[-1] for c in run.calls]
    reset_sets = [c[-1].split("=")[0] for c in run.calls[-12:] if "-c" in c]
    for skipped in ("focus_absolute", "pan_speed", "exposure_time_absolute", "white_balance_temperature"):
        assert skipped not in reset_sets                                     # 只读 / inactive 不写
    for key in ("wrist_left", "microscope"):
        try:
            ctl.describe(key)
        except LookupError:
            pass
        else:
            raise AssertionError(key)
