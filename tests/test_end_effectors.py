"""Plain-python test (no Isaac): python3 tests/test_end_effectors.py"""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "scripts"))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from export_end_effectors import flange, root_link  # noqa: E402
from utils.end_effectors import ee_spec, mount_args, side_of  # noqa: E402

EE = """<robot name="hand"><link name="world"/><link name="hand_left_mount_link"/>
<joint name="m" type="fixed"><parent link="world"/><child link="hand_left_mount_link"/></joint>
<joint name="r" type="fixed"><parent link="hand_left_mount_link"/><child link="hand_left_cmc_link"/></joint>
<link name="hand_left_cmc_link"><inertial><mass value="0.1"/></inertial></link></robot>"""

ROBOT = """<robot name="r"><link name="base"/><link name="wrist"/><link name="adapter"/><link name="hand_left_cmc_link"/>
<joint name="w" type="revolute"><parent link="base"/><child link="wrist"/></joint>
<joint name="a" type="fixed"><parent link="wrist"/><child link="adapter"/><origin xyz="0 0 0.1" rpy="0 0 1.5707963267949"/></joint>
<joint name="hand_left_cmc_joint" type="fixed"><parent link="adapter"/><child link="hand_left_cmc_link"/>
<origin xyz="0.2 0 0"/></joint></robot>"""


def test_root_link():
    assert root_link(EE, {"hand_left_cmc_link", "x"}) == "hand_left_cmc_link"
    mounted = EE.replace('<link name="hand_left_mount_link"/>',
                         '<link name="hand_left_mount_link"><inertial><mass value="0.001"/></inertial></link>')
    assert root_link(mounted, {"hand_left_cmc_link"}) == "hand_left_cmc_link"
    shifted = mounted.replace('<joint name="r" type="fixed">', '<joint name="r" type="fixed"><origin xyz="0 0 0.1"/>')
    try:
        root_link(shifted, {"hand_left_cmc_link"})
    except SystemExit:
        return
    raise AssertionError("an offset root body must be refused")


def test_flange_over_adapter():
    f = flange(ROBOT, {"base", "wrist"}, "hand_left_cmc_link")
    assert f["parent"] == "wrist" and f["joint"] == "hand_left_cmc_joint" and f["adapters"] == ["adapter"]
    assert all(abs(a - b) < 1e-9 for a, b in zip(f["xyz"], [0.0, 0.2, 0.1])), f["xyz"]
    assert all(abs(a - b) < 1e-9 for a, b in zip(f["rpy"], [0.0, 0.0, math.pi / 2])), f["rpy"]


def test_flange_pitch_90():
    robot = ROBOT.replace('rpy="0 0 1.5707963267949"', 'rpy="0 1.5707963267949 0"')
    f = flange(robot, {"base", "wrist"}, "hand_left_cmc_link")
    assert abs(f["rpy"][0]) < 1e-9 and abs(f["rpy"][1] - math.pi / 2) < 1e-9 and abs(f["rpy"][2]) < 1e-9, f["rpy"]


def test_types():
    types = {"en02_op": {}, "yubi_official": {"config": "yubi", "args": {"yubi_model": "official"},
                                              "robot_args": {"{mount}_type": "yubi", "yubi_model": "official"}}}
    assert side_of("hand_right") == "right"
    assert mount_args(types, "none", "hand_left") == {"hand_left_type": "none"}
    assert mount_args(types, "yubi_official", "hand_left") == {"hand_left_type": "yubi", "yubi_model": "official"}
    assert ee_spec(types, "en02_op") == ("en02_op", {})
    assert ee_spec(types, "yubi_official") == ("yubi", {"yubi_model": "official"})


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn()
            print("ok", name)
