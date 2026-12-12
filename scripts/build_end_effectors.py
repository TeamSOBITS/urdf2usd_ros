#!/usr/bin/env python3
"""Assemble a robot USD with exchangeable end effectors (one layer per end effector and mount).

Inputs are ordinary urdf2usd_ros conversions: the robot without end effectors (base) and, per end
effector and mount, the robot with only that end effector added. Each end-effector layer is the
difference of its conversion against the base: added prims, changed properties, and `active = false`
for base prims the end effector replaces. Needs only pxr (no Kit).

  build_end_effectors.py --robot sobit_home --base build/none_none/sobit_home.usd \
      --mount hand_left --mount hand_right \
      --ee en02_op:hand_left=build/en02_op_none/sobit_home.usd --ee yubi:hand_left=build/yubi_none/sobit_home.usd ... \
      --default hand_left=en02_op --default hand_right=en02_op --out export_dir \
      [--check en02_op,en02_op=full_conversion.usd]
(export_end_effectors.py runs the conversions and this from the robot config's end_effectors: section.)

Output:
  <out>/<robot>.usd                          default combination (references its selection layer)
  <out>/<robot>/base/                        the base conversion, unchanged
  <out>/<robot>/ee/<name>_<mount>.usda       one layer per end effector and mount
  <out>/<robot>/<robot>_ee.usda              base + one variantSet per mount (variant = payload of a layer)
  <out>/<robot>/select/<robot>_<a>_<b>.usda  variant selections + values that depend on the combination
  <out>/<robot>/select/..._ros2_control.yaml controllers of that combination

Values several mounts change (e.g. the lift gain, which follows the carried mass) cannot live in one
end-effector layer: relationships get the added targets appended per layer, numbers are summed
(base + delta of each selected end effector) into the selection layer. --check compares a composed
combination against a real conversion of that combination.
"""
import argparse
import itertools
import os
import shutil
import sys

from pxr import Sdf, Usd, UsdGeom

sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

CONTROL_CONFIG = "inputs:controllerConfig"
# derived or per-combination values that are never copied from one conversion
SKIP_PROPS = (CONTROL_CONFIG, "extentsHint")
PRIM_SKIP = {"specifier", "primChildren", "properties", "typeName"}
NONE = "none"


def flat_layer(usd_path):
    """The composed stage as one layer, with instancing resolved so prims can be compared and copied."""
    stage = Usd.Stage.Open(usd_path)
    stage.SetEditTarget(stage.GetSessionLayer())
    # nested instances only show up once their parent instance is expanded
    while True:
        instances = [p.GetPath() for p in stage.Traverse() if p.IsInstance()]
        if not instances:
            break
        for path in instances:
            stage.GetPrimAtPath(path).SetInstanceable(False)
    layer = Sdf.Layer.CreateAnonymous(".usda")
    layer.ImportFromString(stage.ExportToString(addSourceFileComment=False))
    return layer, stage.GetDefaultPrim().GetPath()


def _fields(spec, skip=()):
    return {k: spec.GetInfo(k) for k in spec.ListInfoKeys() if k not in skip}


def _same_prop(a, b):
    return (a is not None and b is not None and _fields(a) == _fields(b)
            and getattr(a, "typeName", None) == getattr(b, "typeName", None))


def _all_prims(spec):
    yield spec
    for child in spec.nameChildren:
        yield from _all_prims(child)


def _over(layer, path):
    spec = layer.GetPrimAtPath(path)
    if spec:
        return spec
    parent = layer.pseudoRoot if path.GetParentPath() == Sdf.Path.absoluteRootPath else _over(layer, path.GetParentPath())
    return Sdf.PrimSpec(parent, path.name, Sdf.SpecifierOver)


def diff(base, full, root):
    """What `full` has on top of `base` under `root`: lists of prim / property paths."""
    d = {k: [] for k in ("added", "shells", "meta", "changed", "deactivated", "dropped_props")}

    def walk(path):
        f, b = full.GetPrimAtPath(path), base.GetPrimAtPath(path)
        if b is None:
            d["added"].append(path)
            return
        if _fields(f, PRIM_SKIP) != _fields(b, PRIM_SKIP) or f.typeName != b.typeName:
            d["meta"].append(path)
        for prop in f.properties:
            if prop.name not in SKIP_PROPS and not _same_prop(prop, b.properties.get(prop.name)):
                d["changed"].append(prop.path)
        d["dropped_props"] += [p.path for p in b.properties if p.name not in f.properties and p.name not in SKIP_PROPS]
        for child in f.nameChildren:
            walk(child.path)
        d["deactivated"] += [c.path for c in b.nameChildren if c.name not in f.nameChildren]

    walk(root)
    return d


def write_ee_layer(base, full, root, d, shared, path):
    """End-effector layer from a diff; `shared` property paths are composed per combination instead."""
    out = Sdf.Layer.CreateNew(path)
    for key in ("upAxis", "metersPerUnit", "kilogramsPerUnit"):
        if full.pseudoRoot.HasInfo(key):
            out.pseudoRoot.SetInfo(key, full.pseudoRoot.GetInfo(key))
    for p in d["shells"]:
        # container several mounts add (e.g. a materials scope): each layer defines it, children stay separate
        f, o = full.GetPrimAtPath(p), _over(out, p)
        o.specifier, o.typeName = f.specifier, f.typeName
        for k, v in _fields(f, PRIM_SKIP).items():
            o.SetInfo(k, v)
        for prop in f.properties:
            Sdf.CopySpec(full, prop.path, out, prop.path)
    for p in d["added"]:
        _over(out, p.GetParentPath())
        Sdf.CopySpec(full, p, out, p)
    for p in d["meta"]:
        o, f, b = _over(out, p), full.GetPrimAtPath(p), base.GetPrimAtPath(p)
        for k, v in _fields(f, PRIM_SKIP).items():
            if b.GetInfo(k) != v:
                o.SetInfo(k, v)
    deltas = {}
    for p in d["changed"]:
        f, b = full.GetPropertyAtPath(p), base.GetPropertyAtPath(p)
        if p not in shared:
            _over(out, p.GetPrimPath())
            Sdf.CopySpec(full, p, out, p)
        elif isinstance(f, Sdf.RelationshipSpec):
            old = list(b.targetPathList.GetAddedOrExplicitItems()) if b else []
            new = list(f.targetPathList.GetAddedOrExplicitItems())
            rel = Sdf.RelationshipSpec(_over(out, p.GetPrimPath()), p.name, custom=f.custom)
            # list edits compose across mounts: append what this end effector adds, delete what it replaces
            rel.targetPathList.appendedItems = [t for t in new if t not in old]
            rel.targetPathList.deletedItems = [t for t in old if t not in new]
        elif b is not None and isinstance(f.default, (int, float)) and isinstance(b.default, (int, float)):
            deltas[p] = f.default - b.default
        else:
            raise SystemExit(f"Error: {p} is changed by several mounts and is neither a relationship nor a number")
    for p in d["deactivated"]:
        _over(out, p).SetInfo("active", False)
    out.defaultPrim = root.name
    out.Save()
    return deltas


def write_selections(robot, pkg, mounts, names, xacro_args, base, root, deltas):
    """One small layer + ros2_control YAML per end-effector combination."""
    from utils.config import load_config
    from utils.descriptor import load_descriptor
    from utils.ros2_control import controllers_config
    import yaml

    out_dir = os.path.join(pkg, "select")
    os.makedirs(out_dir, exist_ok=True)
    from utils.end_effectors import combo_args

    control_prims = [p.path for p in _all_prims(base.GetPrimAtPath(root)) if CONTROL_CONFIG in p.properties]
    types = (load_config(robot=robot).get("end_effectors") or {}).get("types")
    written = {}
    for combo in itertools.product(*[names[m] for m in mounts]):
        stem = f"{robot}_{'_'.join(combo)}"
        # config end_effectors.types: the xacro args of each type (e.g. yubi_official = yubi + yubi_model official)
        ee = combo_args(types, mounts, combo) if types else {f"{m}_type": v for m, v in zip(mounts, combo)}
        if ee is None:
            print(f"{stem}: skipped, its end effectors need different values of one xacro arg")
            continue
        args = dict(xacro_args, **ee)
        cfg = load_config(robot=robot, xacro_args=args)
        desc = load_descriptor(cfg, None, args, quiet=True)
        with open(os.path.join(out_dir, stem + "_ros2_control.yaml"), "w") as f:
            f.write(f"# Generated by urdf2usd_ros build_end_effectors.py for {dict(zip(mounts, combo))}\n")
            yaml.safe_dump(controllers_config(cfg, desc), f, sort_keys=False, default_flow_style=None)
        layer = Sdf.Layer.CreateNew(os.path.join(out_dir, stem + ".usda"))
        prim = Sdf.PrimSpec(layer.pseudoRoot, root.name, Sdf.SpecifierDef)
        layer.defaultPrim = root.name
        prim.referenceList.Prepend(Sdf.Reference(f"../{robot}_ee.usda"))
        for mount, name in zip(mounts, combo):
            prim.variantSelections[mount] = name
        # isaac_sim.py resolves the bare file name next to this layer at spawn
        for path in control_prims:
            Sdf.AttributeSpec(_over(layer, path), CONTROL_CONFIG, Sdf.ValueTypeNames.String).default = stem + "_ros2_control.yaml"
        # numbers several mounts change: base value + the delta of each selected end effector
        paths = sorted({p for key in zip(mounts, combo) for p in deltas.get(key, {})})
        for p in paths:
            b = base.GetPropertyAtPath(p)
            value = b.default + sum(deltas.get(key, {}).get(p, 0.0) for key in zip(mounts, combo))
            Sdf.AttributeSpec(_over(layer, p.GetPrimPath()), p.name, b.typeName).default = value
        layer.Save()
        written[combo] = layer.realPath
    return written


def check(composed_usd, full_usd, tol):
    """Property-level comparison of a composed combination with a real conversion of it."""
    a, root = flat_layer(composed_usd)
    b, _ = flat_layer(full_usd)
    d = diff(a, b, root)
    bad = [str(p) for p in d["added"] + d["meta"] + d["deactivated"] + d["dropped_props"]]
    worst = 0.0
    for p in d["changed"]:
        x, y = a.GetPropertyAtPath(p), b.GetPropertyAtPath(p)
        if (x is not None and isinstance(getattr(x, "default", None), (int, float))
                and isinstance(getattr(y, "default", None), (int, float))):
            rel = abs(x.default - y.default) / max(abs(y.default), 1e-12)
            worst = max(worst, rel)
            if rel <= tol:
                continue
        bad.append(str(p))
    # prims the composed stage only deactivates are absent in the real conversion
    inactive = {str(s.path) for s in _all_prims(a.GetPrimAtPath(root)) if s.HasInfo("active") and not s.active}
    bad = [p for p in bad if not any(p == i or p.startswith(i + "/") or p.startswith(i + ".") for i in inactive)]
    return bad, worst


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--robot", required=True, help="config/<robot>.yaml (for the ros2_control YAMLs)")
    ap.add_argument("--base", required=True, help="conversion of the robot without end effectors")
    ap.add_argument("--mount", action="append", required=True, help="mount name = variantSet name (repeatable)")
    ap.add_argument("--ee", action="append", default=[], metavar="NAME:MOUNT=USD", help="conversion with one end effector")
    ap.add_argument("--default", action="append", default=[], metavar="MOUNT=NAME", help="default variant selection")
    ap.add_argument("--xacro-arg", action="append", default=[], metavar="K=V")
    ap.add_argument("--check", action="append", default=[], metavar="A,B=USD",
                    help="compare the composed combination A,B (mount order) with this conversion")
    ap.add_argument("--check-tol", type=float, default=1e-4, help="relative tolerance of numbers in --check")
    ap.add_argument("--out", required=True, help="output directory (<out>/<robot>.usd + <out>/<robot>/)")
    args = ap.parse_args()

    robot, out = args.robot, os.path.abspath(args.out)
    pkg = os.path.join(out, robot)
    if os.path.exists(pkg):
        shutil.rmtree(pkg)
    base_src = os.path.abspath(args.base)
    shutil.copytree(os.path.dirname(base_src), os.path.join(pkg, "base"),
                    ignore=shutil.ignore_patterns("*.log", "*_ros2_control.yaml"))
    os.makedirs(os.path.join(pkg, "ee"))

    base, root = flat_layer(base_src)
    names = {m: [NONE] for m in args.mount}
    fulls, diffs = {}, {}
    for item in args.ee:
        key, usd = item.split("=", 1)
        name, mount = key.split(":", 1)
        fulls[(mount, name)], froot = flat_layer(os.path.abspath(usd))
        assert froot == root, (froot, root)
        diffs[(mount, name)] = diff(base, fulls[(mount, name)], root)
        names[mount].append(name)

    # property paths more than one mount changes
    by_mount = {}
    for (mount, _), d in diffs.items():
        by_mount.setdefault(mount, set()).update(d["changed"])
    shared = {p for a, b in itertools.combinations(by_mount.values(), 2) for p in a & b}
    def clashes(keys):
        seen = {}
        for (mount, _), d in diffs.items():
            for p in [x for k in keys for x in d[k]]:
                seen.setdefault(p, set()).add(mount)
        return {p: m for p, m in seen.items() if len(m) > 1}

    # a prim several mounts add becomes a shell in each layer; its children are added one by one
    while True:
        both = clashes(["added"])
        if not both:
            break
        for key, d in diffs.items():
            for p in [x for x in d["added"] if x in both]:
                d["added"].remove(p)
                d["shells"].append(p)
                d["added"] += [c.path for c in fulls[key].GetPrimAtPath(p).nameChildren]
    clash = clashes(["meta", "deactivated"])
    if clash:
        raise SystemExit(f"Error: prims changed by several mounts cannot be composed: {clash}")

    deltas = {}
    for (mount, name), d in diffs.items():
        deltas[(mount, name)] = write_ee_layer(base, fulls[(mount, name)], root, d, shared,
                                               os.path.join(pkg, "ee", f"{name}_{mount}.usda"))
        own = [p for p in d["changed"] if p not in shared]
        print(f"{name}:{mount}: {len(d['added'])} prim subtrees added, {len(own)} properties changed, "
              f"{len(d['meta'])} prim metadata changed, {len(d['deactivated'])} base prims deactivated, "
              f"{len(d['dropped_props'])} base properties absent")
        for k, items in (("changed", own), ("meta", d["meta"]), ("deactivated", d["deactivated"]),
                         ("absent", d["dropped_props"])):
            for p in items:
                print(f"  {k}: {p}")
    print(f"shared by several mounts ({len(shared)}): " + ", ".join(sorted(str(p) for p in shared)))

    # base + variantSets; a reference keeps variant opinions stronger than the base wrapper's local ones
    ee_path = os.path.join(pkg, f"{robot}_ee.usda")
    stage = Usd.Stage.CreateNew(ee_path)
    src = Usd.Stage.Open(base_src)
    stage.SetMetadata("metersPerUnit", UsdGeom.GetStageMetersPerUnit(src))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.GetStageUpAxis(src))
    prim = stage.DefinePrim(root)
    stage.SetDefaultPrim(prim)
    prim.GetReferences().AddReference(f"./base/{os.path.basename(base_src)}")
    defaults = dict(d.split("=", 1) for d in args.default)
    for mount in args.mount:
        vset = prim.GetVariantSets().AddVariantSet(mount)
        for name in names[mount]:
            vset.AddVariant(name)
            if name != NONE:
                vset.SetVariantSelection(name)
                with vset.GetVariantEditContext():
                    prim.GetPayloads().AddPayload(f"./ee/{name}_{mount}.usda")
        vset.SetVariantSelection(defaults.get(mount, NONE))
    stage.GetRootLayer().Save()

    xacro_args = dict(a.split("=", 1) for a in args.xacro_arg)
    written = write_selections(robot, pkg, args.mount, names, xacro_args, base, root, deltas)

    default_combo = tuple(defaults.get(m, NONE) for m in args.mount)
    top_path = os.path.join(out, f"{robot}.usd")
    if os.path.exists(top_path):
        os.remove(top_path)
    top = Usd.Stage.CreateNew(top_path)
    top.SetMetadata("metersPerUnit", UsdGeom.GetStageMetersPerUnit(src))
    UsdGeom.SetStageUpAxis(top, UsdGeom.GetStageUpAxis(src))
    tprim = top.DefinePrim(root)
    top.SetDefaultPrim(tprim)
    tprim.GetReferences().AddReference(f"./{robot}/select/{os.path.basename(written[default_combo])}")
    top.GetRootLayer().Save()
    # keep the default combination's YAML where the single-file asset had it
    shutil.copy(written[default_combo].replace(".usda", "_ros2_control.yaml"), os.path.join(out, f"{robot}_ros2_control.yaml"))
    print(f"wrote {top_path}: variantSets {names}, {len(diffs)} end-effector layers, {len(written)} selection layers")

    failed = False
    for item in args.check:
        combo, usd = item.split("=", 1)
        bad, worst = check(written[tuple(combo.split(","))], os.path.abspath(usd), args.check_tol)
        print(f"check {combo}: {len(bad)} differences, worst relative number error {worst:.2e}")
        for p in bad[:40]:
            print(f"  differs: {p}")
        failed |= bool(bad)
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
