"""Plain-python test of the MuJoCo-only config settings (Isaac Lab venv, imports Newton's USD schemas):
cd <IsaacLab> && uv run --no-sync python <repo>/tests/test_mjcf_settings.py"""
import os
import sys
import xml.etree.ElementTree as ET

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

import yaml

from utils.mjcf_export import _joint_attrs, _keep_multiccd, _option_attrs

XML = """<mujoco><option gravity="0 0 -9.81"/><worldbody><body name="b">
<joint name="wheel_l" axis="0 1 0"/><joint name="wheel_r" axis="0 1 0"/><joint name="arm"/></body></worldbody></mujoco>"""


def test_joint_attrs():
    root = ET.fromstring(XML)
    _joint_attrs(root, {"wheel_l": {"armature": 0.01}, "wheel_r": {"armature": 0.01, "damping": [1, 2]}})
    j = {e.get("name"): e for e in root.iter("joint")}
    assert j["wheel_l"].get("armature") == "0.01" and j["wheel_r"].get("damping") == "1 2"
    assert j["arm"].get("armature") is None


def test_joint_attrs_unknown_joint_raises():
    try:
        _joint_attrs(ET.fromstring(XML), {"nope": {"armature": 1}})
    except ValueError as e:
        assert "nope" in str(e)
    else:
        raise AssertionError("unknown joint accepted")


def test_option_attrs():
    root = ET.fromstring(XML)
    _option_attrs(root, {"impratio": 10, "cone": "elliptic"})
    opt = root.find("option")
    assert opt.get("impratio") == "10" and opt.get("cone") == "elliptic" and opt.get("gravity") == "0 0 -9.81"
    bare = ET.fromstring("<mujoco><worldbody/></mujoco>")
    _option_attrs(bare, {"cone": "elliptic"})
    assert bare[0].tag == "option" and bare[0].get("cone") == "elliptic"
    _option_attrs(bare, None)


def test_keep_multiccd():
    root = ET.fromstring('<mujoco><option><flag multiccd="disable"/></option></mujoco>')
    assert _keep_multiccd(root) and root.find("option/flag") is None
    root = ET.fromstring('<mujoco><option><flag multiccd="disable" energy="enable"/></option></mujoco>')
    assert _keep_multiccd(root) and root.find("option/flag").attrib == {"energy": "enable"}
    assert not _keep_multiccd(ET.fromstring(XML))


def test_sobit_light_config():
    cfg = yaml.safe_load(open(os.path.join(ROOT, "config", "sobit_light.yaml")))["mjcf"]
    assert cfg["option"] == {"impratio": 10, "cone": "elliptic"}
    assert set(cfg["joints"]) == {"base_l_drive_wheel_joint", "base_r_drive_wheel_joint"}


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn()
            print("ok", name)
