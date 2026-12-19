"""Plain-python test (no Isaac): python3 tests/test_drive_gains.py"""
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from utils.actuators import MODELS, datasheet_mismatch, joint_actuators, joint_armature, servo_gains
from utils.drive_gains import (auto_gains, limit_warnings, links_without_inertial, resolve_gains, subtree_inertia,
                               usd_gain)

URDF = """<robot name="t">
  <link name="base"/>
  <link name="l1"><inertial><origin xyz="0.5 0 0"/><mass value="2"/>
    <inertia ixx="0.1" iyy="0.1" izz="0.1" ixy="0" ixz="0" iyz="0"/></inertial></link>
  <link name="l2"><inertial><mass value="1"/>
    <inertia ixx="0.01" iyy="0.02" izz="0.03" ixy="0" ixz="0" iyz="0"/></inertial></link>
  <joint name="pend" type="revolute"><parent link="base"/><child link="l1"/><axis xyz="0 1 0"/>
    <limit lower="-1" upper="1" effort="50" velocity="1"/></joint>
  <joint name="slide" type="prismatic"><parent link="l1"/><child link="l2"/><origin xyz="1 0 0"/><axis xyz="0 0 1"/>
    <limit lower="0" upper="1" effort="20" velocity="1"/></joint>
  <joint name="fix" type="fixed"><parent link="base"/><child link="l2x"/></joint>
  <link name="l2x"/>
</robot>"""

def close(a, b, tol=1e-9):
    assert abs(a - b) <= tol * max(1.0, abs(b)), (a, b)

def test_subtree_inertia():
    info = subtree_inertia(URDF)
    assert set(info) == {"pend", "slide"}
    p, s = info["pend"], info["slide"]
    # l1: 2*0.5^2 + 0.1; l2 at r=(1,0,0): 1*1 + iyy (axis y) or lambda_max
    close(p["I0"], 0.6 + 1.0 + 0.02)
    close(p["I_max"], 0.6 + 1.0 + 0.03)
    close(p["mass"], 3.0)
    close(p["tau_g0"], 9.81 * (2 * 0.5 + 1 * 1.0))
    close(p["tau_g_max"], 9.81 * (2 * 0.5 + 1 * 1.0))
    close(p["effort"], 50.0)
    assert p["type"] == "revolute" and s["type"] == "prismatic"
    close(s["I_max"], 1.0)
    close(s["tau_g0"], 9.81)
    close(s["tau_g_max"], 9.81)

def test_auto_gains():
    info = subtree_inertia(URDF)
    g = auto_gains(info, natural_frequency=10.0, damping_ratio=1.0, max_sag_deg=0.5, max_sag_m=0.002)
    w2 = (2 * math.pi * 10.0) ** 2
    k = max(1.63 * w2, 9.81 * 2.0 / math.radians(0.5))
    close(g["pend"][0], k)
    close(g["pend"][1], 2 * math.sqrt(k * 1.63))
    close(g["slide"][0], max(1.0 * w2, 9.81 / 0.002))
    # a looser sag budget lets the frequency term dominate
    close(auto_gains(info, 10.0, 1.0, 45.0, 0.2)["slide"][0], 1.0 * w2)

def test_missing_inertial():
    assert links_without_inertial(URDF) == ["base", "l2x"]

def test_usd_gain():
    close(usd_gain(180.0, True), math.pi)
    close(usd_gain(180.0, False), 180.0)

def test_resolve_manual_and_overrides():
    cfg = {"default_drive": {"stiffness": 100.0, "damping": 10.0},
           "joints": {"slide": {"stiffness": 0.0}, "pend": {"stiffness": 5.0, "damping": 2.0}}}
    g = resolve_gains(["pend", "slide", "other"], cfg)
    assert g == {"pend": (5.0, 2.0), "slide": (0.0, 10.0), "other": (100.0, 10.0)}
    # no default_drive at all: legacy defaults
    assert resolve_gains(["a"], {})["a"] == (10000.0, 100.0)

def test_resolve_auto():
    info = subtree_inertia(URDF)
    cfg = {"default_drive": {"mode": "auto", "velocity_damping": 7.0},
           "joints": {"slide": {"stiffness": 0.0}}}
    g = resolve_gains(["pend", "slide"], cfg, info)
    assert g["slide"] == (0.0, 7.0)
    close(g["pend"][0], auto_gains(info)["pend"][0])
    try:
        resolve_gains(["pend"], cfg)
    except ValueError:
        return
    raise AssertionError("auto without URDF info must fail")

def test_servo_gains():
    # XM540-W270 at its datasheet limits: full PWM (885) at 885 * 128 / 800 pulses of error
    m = MODELS["XM540-W270"]
    k, d = servo_gains({"model": "XM540-W270"}, m["stall_torque"], m["no_load_speed"])
    err = 885 * 128 / 800 * 2 * math.pi / 4096
    close(k * err, m["stall_torque"])
    close(d * m["no_load_speed"], m["stall_torque"])
    close(servo_gains({"model": "XM540-W270", "p_gain": 400}, 10.6, 3.0)[0], k / 2)
    assert servo_gains({"model": "PH54-200-S500"}, 44.7, 3.0) is None

def test_joint_actuators():
    cfg = {"actuators": {"p.*": "XM430-W350", "slide": {"model": "XL330-M288", "p_gain": 900}}}
    a = joint_actuators(["pend", "slide"], cfg)
    assert a == {"pend": {"model": "XM430-W350"}, "slide": {"model": "XL330-M288", "p_gain": 900}}
    try:
        joint_actuators(["pend"], {"actuators": {"pend": "nope"}})
    except ValueError:
        return
    raise AssertionError("unknown model must fail")

def test_datasheet_count():
    dual = {"model": "XM540-W270", "count": 2}
    v = MODELS["XM540-W270"]["no_load_speed"]
    assert datasheet_mismatch(dual, 21.2, v) is None
    assert "2x XM540-W270" in datasheet_mismatch(dual, 10.6, v)
    assert datasheet_mismatch({"model": "XM540-W270"}, 10.6, v) is None

def test_resolve_servo():
    info = subtree_inertia(URDF)
    cfg = {"default_drive": {"mode": "servo"}, "actuators": {"pend": "XM540-W270", "slide": "PH54-200-S500"},
           "joints": {}}
    g = resolve_gains(["pend", "slide"], cfg, info)
    close(g["pend"][0], servo_gains({"model": "XM540-W270"}, 50.0, 1.0)[0])
    close(g["pend"][1], 50.0)
    # P-series and unmapped joints: inertia rule
    close(g["slide"][0], auto_gains(info)["slide"][0])
    cfg["joints"] = {"pend": {"stiffness": 3.0}}
    assert resolve_gains(["pend"], cfg, info)["pend"][0] == 3.0

def test_limit_warnings():
    info = subtree_inertia(URDF)
    w = limit_warnings(info, {"actuators": {"pend": "XM540-W270"}})
    # pend holds 19.6 N.m with effort 50 (fine) but its limits are not the XM540's; slide: 9.81 N within 20
    assert len(w) == 1 and w[0].startswith("pend: XM540-W270: URDF effort 50 vs 10.6"), w
    info["pend"]["effort"] = 10.0
    assert any(t.startswith("pend: gravity load up to 19.6") for t in limit_warnings(info, {})), limit_warnings(info, {})

def test_joint_armature():
    """A joint's own `joints.<name>.armature` wins; else its servo entry's; else none."""
    cfg = {"actuators": {"hand_.*_joint": {"model": "XL330-M288", "armature": 0.001}},
           "joints": {"hand_b_joint": {"armature": 0.01}}}
    assert joint_armature("hand_a_joint", cfg) == 0.001
    assert joint_armature("hand_b_joint", cfg) == 0.01
    assert joint_armature("arm_joint", cfg) is None
    # Without an own value: the model's rotor inertia x gear ratio^2, times the servos per joint; none for a model without
    two = {"actuators": {"a_joint": {"model": "XM540-W270", "count": 2}, "p_joint": "PH54-200-S500"}}
    assert abs(joint_armature("a_joint", two) - 2 * 6e-7 * 272.5 ** 2) < 1e-12
    assert joint_armature("p_joint", two) is None


if __name__ == "__main__":
    for name, fn in sorted(globals().items()):
        if name.startswith("test_"):
            fn()
            print("ok", name)

def test_sobit_light_dual_shoulder_armature():
    """SOBIT LIGHT's shoulder pitch is two XM540-W150 in parallel: twice the elbow's armature and datasheet torque."""
    import yaml
    cfg = yaml.safe_load(open(os.path.join(os.path.dirname(__file__), "..", "config", "sobit_light.yaml")))
    one = 6e-7 * 152.3 ** 2
    assert abs(joint_armature("arm_elbow_pitch_joint", cfg) - one) < 1e-12
    assert abs(joint_armature("arm_shoulder_pitch_joint", cfg) - 2 * one) < 1e-12
    assert joint_armature("hand_joint", cfg) is None
    v = MODELS["XM540-W150"]["no_load_speed"]
    assert datasheet_mismatch({"model": "XM540-W150", "count": 2}, 14.6, v) is None
