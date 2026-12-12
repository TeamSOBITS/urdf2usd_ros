"""End-effector types of a robot config (`end_effectors:`) as xacro args, per mount and per combination."""

NONE = "none"


def spec(cfg):
    """(mounts, default type, {type: {arg: value}}) of the config's `end_effectors:` section."""
    ee = cfg.get("end_effectors") or {}
    if not ee:
        raise SystemExit("Error: the robot config has no end_effectors: section")
    return ee["mounts"], ee.get("default", NONE), ee.get("types") or {}


def mount_args(types, name, mount):
    """xacro args of end effector `name` on `mount` ({mount}_type defaults to the name; none = no end effector)."""
    args = {f"{mount}_type": name}
    if name != NONE:
        if name not in types:
            raise SystemExit(f"Error: end effector {name!r} is not in end_effectors.types {sorted(types)}")
        args.update({k.format(mount=mount): str(v) for k, v in types[name].items()})
    return args


def combo_args(types, mounts, combo):
    """xacro args of one end effector per mount, or None when two mounts need different values of one arg."""
    args = {}
    for mount, name in zip(mounts, combo):
        for k, v in mount_args(types, name, mount).items():
            if args.get(k, v) != v:
                return None
            args[k] = v
    return args
