#!/usr/bin/env python3
"""Export a robot without end effectors, each of its end effectors alone per mount side, and its flange poses.

  cd ~/Documents/IsaacLab && uv run --no-sync python ~/colcon_ws/src/urdf2usd_ros/scripts/export_end_effectors.py \
      --robot sobit_home --container jazzy_sobit_home_2_moveit_ws [--out output] [--only robot|ee] [--skip-convert]

1. xacro of the robot (descriptor args, every mount `none`) -> urdf2usd_ros.py --mjcf -> <out>/<robot>.usd/.xml
2. per type in the robot config's `end_effectors.types` and mount side: the end effector's own descriptor xacro
   (`side`, its args) -> urdf2usd_ros.py --robot <its config> --mjcf -> <out>/end_effectors/<type>_<side>/
3. the flange of each type on each mount, from the robot xacro with that type there: the fixed joints from the
   end effector's root link up to a link of the robot without end effectors -> `mounts` of <out>/<robot>.manifest.json
sobits_sim_worlds' import_robot_assets.py copies both into export/, and its end_effectors.py composes them at launch.
"""
import argparse
import json
import math
import os
import re
import shlex
import subprocess
import sys
import xml.etree.ElementTree as ET

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.append(os.path.dirname(HERE))

from utils.asset_manifest import manifest_path  # noqa: E402
from utils.config import load_config  # noqa: E402
from utils.descriptor import load_descriptor  # noqa: E402
from utils.end_effectors import NONE, ee_spec, mount_args, side_of, spec  # noqa: E402

OUTPUT = os.path.join(os.path.dirname(HERE), "output")


def package_paths(text):
    """file://<prefix>/share/<pkg>/<rel> (xacro's $(find)) -> package://<pkg>/<rel>."""
    def sub(m):
        mm = re.search(r"/share/([A-Za-z0-9_]+)/(.*)$", m.group(1))
        return f"package://{mm.group(1)}/{mm.group(2)}" if mm else m.group(0)
    return re.sub(r"file://([^\"'<]+)", sub, text)


def xacro(pkg, rel, args, container, source):
    cmd = f'xacro "$(ros2 pkg prefix --share {pkg})/{rel}" ' + " ".join(shlex.quote(f"{k}:={v}") for k, v in args.items())
    cmd = " ".join(f"source {s};" for s in source) + " " + cmd
    run = ["docker", "exec", container, "bash", "-lc", cmd] if container else ["bash", "-lc", cmd]
    out = subprocess.run(run, capture_output=True, text=True)
    if out.returncode != 0:
        raise SystemExit(f"Error: xacro {pkg}/{rel} {args} failed:\n{out.stderr[-2000:]}")
    return package_paths(out.stdout)


def run(cmd, log):
    print("+", " ".join(shlex.quote(c) for c in cmd[1:]), flush=True)
    os.makedirs(os.path.dirname(log), exist_ok=True)
    with open(log, "w") as f:
        p = subprocess.run(cmd, stdout=f, stderr=subprocess.STDOUT)
    if p.returncode != 0:
        raise SystemExit(f"Error: exit {p.returncode}, see {log}")


def convert(config, urdf_text, usd, xargs, log):
    urdf = os.path.splitext(usd)[0] + ".urdf"
    os.makedirs(os.path.dirname(usd), exist_ok=True)
    with open(urdf, "w") as f:
        f.write(urdf_text)
    cmd = [sys.executable, os.path.join(HERE, "urdf2usd_ros.py"), "--robot", config, "--urdf", urdf, "--usd", usd, "--mjcf"]
    run(cmd + [x for k, v in xargs.items() for x in ("--xacro-arg", f"{k}={v}")], log)


# ---------------------------------------------------------------- URDF poses (column vectors, rpy fixed X-Y-Z)

def _rot(rpy):
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr]]


def _mul(a, b):
    (ra, ta), (rb, tb) = a, b
    r = [[sum(ra[i][k] * rb[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
    return r, [ta[i] + sum(ra[i][k] * tb[k] for k in range(3)) for i in range(3)]


def _rpy(r):
    pitch = math.atan2(-r[2][0], math.hypot(r[2][1], r[2][2]))
    if abs(r[2][0]) > 1 - 1e-9:  # pitch +-90 deg: roll and yaw share an axis, put it all in yaw
        return [0.0, pitch, math.atan2(-r[0][1], r[1][1])]
    return [math.atan2(r[2][1], r[2][2]), pitch, math.atan2(r[1][0], r[0][0])]


def _origin(joint):
    o = joint.find("origin")
    vec = lambda k: [float(v) for v in (o.get(k) if o is not None and o.get(k) else "0 0 0").split()]  # noqa: E731
    return _rot(vec("rpy")), vec("xyz")


def root_link(urdf_text, robot_links):
    """The end effector's top link that the robot with it has too (BFS from its URDF root), after checking that
    its first link with mass (the asset's root body) sits there."""
    root = ET.fromstring(urdf_text)
    links = {link.get("name"): link for link in root.findall("link")}
    by_child = {j.find("child").get("link"): j for j in root.findall("joint")}
    children = {}
    for j in root.findall("joint"):
        children.setdefault(j.find("parent").get("link"), []).append(j)
    stack, order = [n for n in links if n not in by_child], []
    while stack:
        name = stack.pop(0)
        order.append(name)
        stack += [j.find("child").get("link") for j in children.get(name, [])]
    shared = next((n for n in order if n in robot_links), None)
    massive = next((n for n in order if links[n].find("inertial") is not None), None)
    if shared is None or massive is None:
        raise SystemExit("Error: the end effector shares no link with the robot, or has no mass")
    # the pose between them over fixed joints must be the identity
    a, b = (shared, massive) if order.index(shared) > order.index(massive) else (massive, shared)
    pose, link = ([[1, 0, 0], [0, 1, 0], [0, 0, 1]], [0, 0, 0]), a
    while link != b:
        j = by_child[link]
        if j.get("type") != "fixed":
            raise SystemExit(f"Error: {shared} and {massive} are not joined by fixed joints")
        pose, link = _mul(_origin(j), pose), j.find("parent").get("link")
    r, t = pose
    if max(abs(t[i]) for i in range(3)) > 1e-9 or max(abs(r[i][k] - (i == k)) for i in range(3) for k in range(3)) > 1e-9:
        raise SystemExit(f"Error: the asset's root body {massive} is not at {shared}")
    return shared


def flange(robot_urdf_text, base_links, ee_root):
    """{parent, joint, xyz, rpy, adapters} of ee_root in the closest link of base_links, over fixed joints
    (adapters: robot-owned links in between, which the robot without end effectors lacks)."""
    root = ET.fromstring(robot_urdf_text)
    by_child = {j.find("child").get("link"): j for j in root.findall("joint")}
    pose, link, joint, adapters = ([[1, 0, 0], [0, 1, 0], [0, 0, 1]], [0, 0, 0]), ee_root, None, []
    while link not in base_links:
        j = by_child.get(link)
        if j is None or j.get("type") != "fixed":
            raise SystemExit(f"Error: {ee_root} does not hang from the robot by fixed joints")
        joint = joint or j.get("name")
        adapters += [link] if link != ee_root else []
        pose, link = _mul(_origin(j), pose), j.find("parent").get("link")
    return {"parent": link, "joint": joint, "xyz": [round(v, 12) + 0.0 for v in pose[1]],
            "rpy": [round(v, 12) + 0.0 for v in _rpy(pose[0])], "adapters": adapters}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--robot", required=True)
    ap.add_argument("--container", help="run xacro in this docker container (default: on the host)")
    ap.add_argument("--source", action="append", default=None,
                    help="setup files sourced before xacro (default /opt/ros/jazzy and ~/colcon_ws/install)")
    ap.add_argument("--out", default=OUTPUT, help="output directory (default output/)")
    ap.add_argument("--only", choices=["robot", "ee"], help="convert only the robot or only the end effectors")
    ap.add_argument("--skip-convert", action="store_true", help="only write the flange poses")
    args = ap.parse_args()

    robot, out = args.robot, os.path.abspath(args.out)
    source = args.source or ["/opt/ros/jazzy/setup.bash", "~/colcon_ws/install/setup.bash"]
    cfg = load_config(robot=robot)
    mounts, _, types = spec(cfg)
    desc = load_descriptor(cfg)
    if desc is None or not desc.urdf.xacro:
        raise SystemExit("Error: the robot needs a descriptor with urdf.xacro")

    def robot_xacro(xargs):
        return xacro(desc.description_package, desc.urdf.xacro, xargs, args.container, source)

    bare_args = dict(desc.args)
    for m in mounts:
        bare_args.update(mount_args(types, NONE, m))
    bare = robot_xacro(bare_args)
    usd = os.path.join(out, f"{robot}.usd")
    if not args.skip_convert and args.only != "ee":
        convert(robot, bare, usd, bare_args, os.path.join(out, f"{robot}_convert.log"))
    base_links = {link.get("name") for link in ET.fromstring(bare).findall("link")}

    mount_poses = {}
    for name in types:
        ee_cfg, ee_args = ee_spec(types, name)
        ee_desc = load_descriptor(load_config(robot=ee_cfg))
        for m in mounts:
            side = side_of(m)
            xargs = dict(ee_desc.args, side=side, **ee_args)
            ee_urdf = xacro(ee_desc.description_package, ee_desc.urdf.xacro, xargs, args.container, source)
            ee_usd = os.path.join(out, "end_effectors", f"{name}_{side}", f"{ee_cfg}.usd")
            if not args.skip_convert and args.only != "robot":
                convert(ee_cfg, ee_urdf, ee_usd, xargs, os.path.join(os.path.dirname(ee_usd), "convert.log"))
            with_ee = robot_xacro(dict(bare_args, **mount_args(types, name, m)))
            robot_links = {link.get("name") for link in ET.fromstring(with_ee).findall("link")}
            pose = flange(with_ee, base_links, root_link(ee_urdf, robot_links))
            if pose["adapters"]:
                print(f"note: {name} on {m}: robot-owned links {pose['adapters']} left out (adapters are not composed)")
            mount_poses.setdefault(m, {})[name] = dict(pose, asset=os.path.relpath(ee_usd, out))
            print(f"{name} on {m}: {mount_poses[m][name]}")

    with open(manifest_path(usd)) as f:
        data = json.load(f)
    data["mounts"] = mount_poses
    with open(manifest_path(usd), "w") as f:
        json.dump(data, f, indent=1)
    print(f"{manifest_path(usd)}: flanges of {sorted(types)} on {mounts}")


if __name__ == "__main__":
    main()
