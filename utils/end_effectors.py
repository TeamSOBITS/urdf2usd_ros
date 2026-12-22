"""End-effector types of a robot config (`end_effectors:`): robot xacro args per mount, and the end effector's own
converter config and xacro args (exported alone, scripts/export_end_effectors.py)."""

NONE = "none"


def spec(cfg):
    """(mounts, default type, {type: {...}}) of the config's `end_effectors:` section."""
    ee = cfg.get("end_effectors") or {}
    if not ee:
        raise SystemExit("Error: the robot config has no end_effectors: section")
    return ee["mounts"], ee.get("default", NONE), ee.get("types") or {}


def side_of(mount):
    """Mount names end in their side (hand_left -> left)."""
    return mount.rsplit("_", 1)[-1]


def mount_args(types, name, mount):
    """Robot xacro args of end effector `name` on `mount` ({mount}_type defaults to the name; none = no end effector)."""
    args = {f"{mount}_type": name}
    if name != NONE:
        if name not in types:
            raise SystemExit(f"Error: end effector {name!r} is not in end_effectors.types {sorted(types)}")
        robot = (types[name] or {}).get("robot_args") or {}
        args.update({k.format(mount=mount): str(v) for k, v in robot.items()})
    return args


def ee_spec(types, name):
    """(converter config of the end effector alone, its xacro args besides `side`)."""
    t = types[name] or {}
    return t.get("config", name), {k: str(v) for k, v in (t.get("args") or {}).items()}


def sensor_mounts(cfg):
    """{mount: (type_arg, [types], config pattern)} of the config's `sensor_mounts:` section (may be absent)."""
    out = {}
    for mount, s in (cfg.get("sensor_mounts") or {}).items():
        out[mount] = (s["type_arg"], list(s["types"]), s.get("config", mount + "_{type}"))
    return out
