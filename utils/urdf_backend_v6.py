import os
import re
import shutil
import tempfile

from pxr import Usd, UsdGeom, UsdPhysics, Sdf
from isaacsim.asset.importer.urdf import URDFImporter, URDFImporterConfig

from .package_paths import resolve_package_paths

def _disable_self_collision(stage, prim_path):
    # the 6.1 importer leaves enabledSelfCollisions unauthored (PhysX default is on)
    from pxr import PhysxSchema
    for prim in Usd.PrimRange(stage.GetPrimAtPath(prim_path)):
        if prim.HasAPI(UsdPhysics.ArticulationRootAPI):
            PhysxSchema.PhysxArticulationAPI.Apply(prim).CreateEnabledSelfCollisionsAttr(False)

_ROOT_APIS = ("PhysicsArticulationRootAPI", "NewtonArticulationRootAPI", "PhysxArticulationAPI")

def _fixed_base_root(stage, prim_path):
    """fix_base: the importer anchors the root link with a fixed joint but leaves the articulation root on that link,
    so PhysX builds a floating base held by an external joint (a light rig shook and went NaN on contact). The root
    moves to the link's parent, where PhysX makes the articulation fixed-base."""
    for link in Usd.PrimRange(stage.GetPrimAtPath(prim_path)):
        if not (link.HasAPI(UsdPhysics.ArticulationRootAPI) and link.HasAPI(UsdPhysics.RigidBodyAPI)):
            continue
        parent = link.GetParent()
        attrs = [(a.GetName(), a.GetTypeName(), a.Get()) for a in link.GetAttributes()
                 if a.GetName().startswith(("physxArticulation:", "newton:articulation")) and a.HasAuthoredValue()]
        for api in _ROOT_APIS:
            link.RemoveAppliedSchema(api)
            parent.AddAppliedSchema(api)
        for name, type_name, value in attrs:
            parent.CreateAttribute(name, type_name).Set(value)
        print(f"  + fix_base: articulation root {link.GetPath()} -> {parent.GetPath()}")
        return

_ABS_PATH = re.compile(r"(?<![\w.])/[^\s\"'@]+")

def _relative_docs(pkg, staged):
    """The importer's layers document the absolute path of the stage they were composed from ("Generated from
    Composed Stage of root layer /home/..."), in the staging dir moved to pkg: make those paths relative to the layer.
    Returns the number of layers changed."""
    changed = 0
    for folder, _, files in os.walk(pkg):
        for name in files:
            if not name.endswith((".usd", ".usda", ".usdc")):
                continue
            layer = Sdf.Layer.FindOrOpen(os.path.join(folder, name))
            doc = layer.documentation if layer else ""
            new = _ABS_PATH.sub(lambda m: os.path.relpath(m.group(0).replace(staged, pkg, 1), folder), doc)
            if new != doc:
                layer.documentation = new
                layer.Save()
                changed += 1
    return changed

def import_urdf(urdf_path, usd_path, config_data=None):
    """Import via URDFImporter (6.x). Returns the default prim path; USD ends up at usd_path.

    The importer writes a package dir; usd_path becomes a thin wrapper referencing it so downstream
    open/edit/save behaves like the 5.x single-file output.
    """
    config_data = config_data or {}
    drive = config_data.get("default_drive", {})
    allow_self_collision = False
    # SI gains; in auto / servo mode apply_drive_settings overwrites them afterwards
    manual = drive.get("mode", "manual") not in ("auto", "servo")
    pkgs = [{"name": k, "path": v} for k, v in resolve_package_paths(config_data, urdf_path).items()]
    out_file = usd_path if usd_path.lower().endswith((".usd", ".usda", ".usdc")) else None
    out_dir = os.path.dirname(out_file) if out_file else usd_path
    stem = os.path.splitext(os.path.basename(out_file))[0] if out_file else None
    os.makedirs(out_dir, exist_ok=True)

    staging = tempfile.mkdtemp(prefix="urdf2usd_", dir=out_dir)
    try:
        config = URDFImporterConfig(
            urdf_path=urdf_path,
            usd_path=staging,
            fix_base=bool(config_data.get("fix_base", False)),
            merge_fixed_joints=False,
            allow_self_collision=allow_self_collision,
            collision_type="Convex Hull",
            joint_target_type="position",
            override_joint_stiffness=drive.get("stiffness", 10000.0) if manual else 100.0,
            override_joint_damping=drive.get("damping", 100.0) if manual else 10.0,
            ros_package_paths=pkgs,
        )
        main = URDFImporter(config).import_urdf()
        if not main or not os.path.exists(main):
            return None
        pkg_dir = os.path.dirname(main)
        final_pkg = os.path.join(out_dir, stem or os.path.basename(pkg_dir))
        if os.path.exists(final_pkg):
            shutil.rmtree(final_pkg)
        shutil.move(pkg_dir, final_pkg)
        _relative_docs(final_pkg, pkg_dir)
        main = os.path.join(final_pkg, os.path.basename(main))
    finally:
        shutil.rmtree(staging, ignore_errors=True)

    src = Usd.Stage.Open(main)
    root_name = src.GetDefaultPrim().GetName() if src.GetDefaultPrim() else os.path.splitext(os.path.basename(main))[0]
    if not out_file:
        stage, prim_path = src, "/" + root_name
    else:
        if os.path.exists(out_file):
            os.remove(out_file)
        stage = Usd.Stage.CreateNew(out_file)
        stage.SetMetadata("metersPerUnit", UsdGeom.GetStageMetersPerUnit(src))
        UsdGeom.SetStageUpAxis(stage, UsdGeom.GetStageUpAxis(src))
        prim_path = "/" + root_name
        prim = stage.DefinePrim(prim_path)
        prim.GetReferences().AddReference(os.path.relpath(main, out_dir).replace(os.sep, "/"))
        stage.SetDefaultPrim(prim)
    if not stage.GetDefaultPrim():
        stage.SetDefaultPrim(stage.GetPrimAtPath(prim_path))
    # Joints/drives live in the "Physics" variant payload; none is selected after import. A model with fixed
    # joints only (a sensor module) has no "physx" variant, only "physics": selecting "physx" loaded no bodies
    vs = stage.GetPrimAtPath(prim_path).GetVariantSets()
    if vs.HasVariantSet("Physics"):
        names = vs.GetVariantSet("Physics").GetVariantNames()
        vs.GetVariantSet("Physics").SetVariantSelection("physx" if "physx" in names else "physics")
    if config_data.get("fix_base"):
        _fixed_base_root(stage, prim_path)
    if not allow_self_collision:
        _disable_self_collision(stage, prim_path)
    stage.GetRootLayer().Save()
    return prim_path
