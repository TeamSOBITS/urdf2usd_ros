#!/usr/bin/env python3
"""Build a robot's exchangeable end-effector USD set from its xacro (robot config `end_effectors:`).

  cd ~/Documents/IsaacLab && uv run --no-sync python ~/colcon_ws/src/urdf2usd_ros/scripts/export_end_effectors.py \
      --robot sobit_home --container jazzy_sobit_home_2_moveit_ws [--out output/sobit_home_ee] [--skip-convert]

1. xacro (descriptor args + the end effectors' args, mesh paths package://) of the robot without end effectors
   and of each end-effector type alone on each mount -> <work>/urdf/
2. urdf2usd_ros.py on each -> <work>/build/<left>_<right>/
3. build_end_effectors.py: base, one layer per type and mount, selection layers + controller YAMLs -> <out>/
4. make_fixed_base_selection.py on every selection layer (fix_base:=true in sobit_home_bringup)
sobits_sim_worlds' import_robot_assets.py copies <out> next to the robot's own USD (<robot>_ee).
"""
import argparse
import glob
import os
import re
import shlex
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.append(os.path.dirname(HERE))

from utils.config import load_config  # noqa: E402
from utils.descriptor import load_descriptor  # noqa: E402
from utils.end_effectors import NONE, combo_args, spec  # noqa: E402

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
        raise SystemExit(f"Error: xacro {args} failed:\n{out.stderr[-2000:]}")
    return out.stdout


def run(cmd, log=None):
    print("+", " ".join(shlex.quote(c) for c in cmd[1:]), flush=True)
    with open(log, "w") if log else open(os.devnull, "w") as f:
        p = subprocess.run(cmd, stdout=f if log else None, stderr=subprocess.STDOUT if log else None)
    if p.returncode != 0:
        raise SystemExit(f"Error: exit {p.returncode}" + (f", see {log}" if log else ""))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--robot", required=True)
    ap.add_argument("--container", help="run xacro in this docker container (default: on the host)")
    ap.add_argument("--source", action="append", default=None,
                    help="setup files sourced before xacro (default /opt/ros/jazzy and ~/colcon_ws/install)")
    ap.add_argument("--out", help="output directory (default output/<robot>_ee)")
    ap.add_argument("--work", help="URDFs and conversions (default output/<robot>_ee_build)")
    ap.add_argument("--skip-convert", action="store_true", help="reuse the conversions in --work")
    args = ap.parse_args()

    robot = args.robot
    out = os.path.abspath(args.out or os.path.join(OUTPUT, f"{robot}_ee"))
    work = os.path.abspath(args.work or os.path.join(OUTPUT, f"{robot}_ee_build"))
    source = args.source or ["/opt/ros/jazzy/setup.bash", "~/colcon_ws/install/setup.bash"]
    cfg = load_config(robot=robot)
    mounts, default, types = spec(cfg)
    desc = load_descriptor(cfg)
    if desc is None or not desc.urdf.xacro:
        raise SystemExit("Error: the robot needs a descriptor with urdf.xacro")

    # the robot without end effectors, and each type alone on each mount
    combos = [(NONE,) * len(mounts)]
    combos += [tuple(t if i == j else NONE for j in range(len(mounts))) for t in types for i in range(len(mounts))]
    builds = {}
    for combo in combos:
        key = "_".join(combo)
        xargs = dict(desc.args, **combo_args(types, mounts, combo))
        usd = os.path.join(work, "build", key, f"{robot}.usd")
        builds[combo] = usd
        if args.skip_convert:
            continue
        urdf = os.path.join(work, "urdf", f"{robot}_{key}.urdf")
        os.makedirs(os.path.dirname(urdf), exist_ok=True)
        os.makedirs(os.path.dirname(usd), exist_ok=True)
        with open(urdf, "w") as f:
            f.write(package_paths(xacro(desc.description_package, desc.urdf.xacro, xargs, args.container, source)))
        cmd = [sys.executable, os.path.join(HERE, "urdf2usd_ros.py"), "--robot", robot, "--urdf", urdf, "--usd", usd]
        run(cmd + [x for k, v in xargs.items() for x in ("--xacro-arg", f"{k}={v}")],
            log=os.path.join(os.path.dirname(usd), "convert.log"))

    cmd = [sys.executable, os.path.join(HERE, "build_end_effectors.py"), "--robot", robot,
           "--base", builds[(NONE,) * len(mounts)], "--out", out]
    cmd += [x for m in mounts for x in ("--mount", m, "--default", f"{m}={default}")]
    cmd += [x for c, usd in builds.items() if set(c) != {NONE}
            for m, t in zip(mounts, c) if t != NONE for x in ("--ee", f"{t}:{m}={usd}")]
    cmd += [x for k, v in desc.args.items() for x in ("--xacro-arg", f"{k}={v}")]
    run(cmd, log=os.path.join(work, "build_end_effectors.log"))

    select = sorted(p for p in glob.glob(os.path.join(out, robot, "select", "*.usda")) if not p.endswith("_fixed.usda"))
    for layer in select:
        run([sys.executable, os.path.join(HERE, "make_fixed_base_selection.py"), layer])
    print(f"{out}: {len(builds) - 1} end-effector conversions, {len(select)} selections (+ fixed base)")


if __name__ == "__main__":
    main()
