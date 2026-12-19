"""Servo models for default_drive.mode 'servo' (ROBOTIS e-Manual control tables and specs).

family 'x': PID -> PWM (no inner loop); torque ~ stall * (PWM / pwm_max - speed / no_load_speed), PWM = p / 128 * error
in pulses. family 'p': cascaded position -> velocity PI -> current, no steady sag and no published gain scaling, so
its stiffness falls back to the inertia rule. stall_torque / no_load_speed: datasheet at the rated voltage (SI).
armature = rotor_inertia * gear_ratio^2 * count; rotor_inertia is an estimate (coreless motors of that size, unpublished).
Without it, servo gains on light distal links reached w*dt 1.5 in MuJoCo and shook grasped objects loose (SOBIT HOME).
"""
import math
import re

RPM = 2.0 * math.pi / 60.0

MODELS = {
    # emanual.robotis.com/docs/en/dxl/x/xm540-w270/ (12 V)
    "XM540-W270": dict(family="x", stall_torque=10.6, no_load_speed=30 * RPM, pulses=4096, pwm_max=885, p_gain=800,
                       gear_ratio=272.5, rotor_inertia=6e-7),
    # emanual.robotis.com/docs/en/dxl/x/xm540-w150/ (12 V); same motor as the W270, so the same rotor estimate
    "XM540-W150": dict(family="x", stall_torque=7.3, no_load_speed=53 * RPM, pulses=4096, pwm_max=885, p_gain=800,
                       gear_ratio=152.3, rotor_inertia=6e-7),
    # emanual.robotis.com/docs/en/dxl/x/xm430-w350/ (12 V)
    "XM430-W350": dict(family="x", stall_torque=4.1, no_load_speed=46 * RPM, pulses=4096, pwm_max=885, p_gain=800,
                       gear_ratio=353.5, rotor_inertia=1e-7),
    # emanual.robotis.com/docs/en/dxl/x/xl330-m288/ (5 V)
    "XL330-M288": dict(family="x", stall_torque=0.52, no_load_speed=103 * RPM, pulses=4096, pwm_max=885, p_gain=400,
                       gear_ratio=288.35, rotor_inertia=1e-8),
    # emanual.robotis.com/docs/en/dxl/p/ph54-200-s500-r/ (24 V; continuous torque and speed)
    "PH54-200-S500": dict(family="p", stall_torque=44.7, no_load_speed=29 * RPM, pulses=1003846, pwm_max=2009,
                          p_gain=314),
}


def joint_actuators(joint_names, config_data):
    """{joint: {model, p_gain, count, armature}} from the config's `actuators:` ({joint regex: model or {model, p_gain,
    count, armature}}); count = servos driving the joint together (their torques add)."""
    out = {}
    for pattern, spec in (config_data.get("actuators") or {}).items():
        spec = {"model": spec} if isinstance(spec, str) else dict(spec)
        if spec["model"] not in MODELS:
            raise ValueError(f"actuators: unknown model {spec['model']!r} (known: {', '.join(MODELS)})")
        for name in joint_names:
            if name not in out and re.fullmatch(pattern, name):
                out[name] = spec
    return out


def servo_armature(spec):
    """Armature (kg m^2) of an `actuators:` entry: its own `armature`, else the model's rotor_inertia * gear_ratio^2 times
    count, else None (model without rotor data)."""
    if spec.get("armature") is not None:
        return spec["armature"]
    m = MODELS[spec["model"]]
    if m.get("rotor_inertia") is None or m.get("gear_ratio") is None:
        return None
    return m["rotor_inertia"] * m["gear_ratio"] ** 2 * spec.get("count", 1)


def joint_armature(name, config_data):
    """Armature (reflected rotor inertia, kg m^2) of a joint: config `joints.<name>.armature`, else its `actuators:`
    entry's (servo_armature: the entry's own value, else from the model), else None."""
    own = ((config_data.get("joints") or {}).get(name) or {}).get("armature")
    if own is not None:
        return own
    spec = joint_actuators([name], config_data).get(name)
    return servo_armature(spec) if spec else None


def servo_gains(spec, effort, velocity):
    """(k, d) in SI of an 'x' servo from the joint's URDF effort and velocity limits, None for other families:
    k = effort * (p / 128) * (pulses / 2 pi) / pwm_max (full torque at PWM saturation), d = effort / velocity."""
    m = MODELS[spec["model"]]
    if m["family"] != "x":
        return None
    p = spec.get("p_gain", m["p_gain"])
    return effort * p / 128.0 * m["pulses"] / (2.0 * math.pi) / m["pwm_max"], effort / velocity


def datasheet_mismatch(spec, effort, velocity, tol=0.05):
    """Text when the URDF limits are not the datasheet torque (times count) / speed (e.g. a scaled effort), else None."""
    m, n = MODELS[spec["model"]], spec.get("count", 1)
    bad = [f"{what} {have:.4g} vs {want:.4g}" for what, have, want in
           (("effort", effort, n * m["stall_torque"]), ("velocity", velocity, m["no_load_speed"]))
           if not abs(have - want) <= tol * want]
    name = f"{n}x {spec['model']}" if n != 1 else spec["model"]
    return f"{name}: URDF {', '.join(bad)} (datasheet)" if bad else None
