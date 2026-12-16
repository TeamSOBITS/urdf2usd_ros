import os
import re
import itertools
import numpy as np
from pxr import Usd, UsdGeom, UsdPhysics, Gf, Sdf
import omni.kit.commands
from .isaac_version import IS_6
from .urdf_prepare import prepare_urdf
from .drive_gains import (subtree_inertia, links_without_inertial, limit_warnings, resolve_gains, usd_gain,
                          natural_frequency_hz)
from .actuators import joint_armature
from .urdf_friction import apply_link_friction
from .initial_pose import initial_pose, apply_initial_pose_to_stage
from .camera_info import lens_from_camera_info

# ---------------------------------------------------------
# URDF IMPORT WRAPPER
# ---------------------------------------------------------
def import_urdf(urdf_path, usd_path, config_data=None):
    # 5.x needs package:// rewritten in a copy; 6.x gets ros_package_paths instead
    tmp = prepare_urdf(urdf_path, config_data, rewrite_packages=not IS_6)
    try:
        if IS_6:
            from .urdf_backend_v6 import import_urdf as backend
            return backend(tmp or urdf_path, usd_path, config_data)
        from .urdf_backend_legacy import import_urdf as backend
        return backend(tmp or urdf_path, usd_path, config_data)
    finally:
        if tmp:
            os.remove(tmp)

# ---------------------------------------------------------
# DRIVE SETTINGS APPLIER
# ---------------------------------------------------------
def apply_drive_settings(stage, robot_prim_path, config_data, urdf_path=None):
    print("--- Configuring Joint Drives ---")
    robot_prim = stage.GetPrimAtPath(robot_prim_path)
    info = subtree_inertia(urdf_path) if urdf_path else None
    if urdf_path:
        for link in links_without_inertial(urdf_path):
            print(f"  ! Link '{link}' has no <inertial>: PhysX assigns a default mass (1 kg without geometry, "
                  f"density-derived with visuals); add an inertial to the URDF.")
        for text in limit_warnings(info, config_data):
            print(f"  ! {text}")

    joints = {p.GetName(): p for p in Usd.PrimRange(robot_prim) if p.IsA(UsdPhysics.Joint)}
    gains = resolve_gains(list(joints), config_data, info)

    for name, prim in joints.items():
        k, d = gains[name]
        for api_type in ["angular", "linear"]:
            drive_api = UsdPhysics.DriveAPI.Get(prim, api_type)
            if not drive_api:
                continue
            angular = api_type == "angular"
            k_usd, d_usd = usd_gain(k, angular), usd_gain(d, angular)
            drive_api.GetStiffnessAttr().Set(k_usd)
            drive_api.GetDampingAttr().Set(d_usd)
            fn = f" | fn {natural_frequency_hz(k, info[name]):.1f} Hz" if info and name in info and k > 0 else ""
            print(f"  + Joint: {name} | {api_type} | k={k:.4g} d={d:.4g} (SI) | USD k={k_usd:.4g} d={d_usd:.4g}{fn}")
        armature = joint_armature(name, config_data)
        if armature is not None:
            # Reflected inertia (kg m^2 / kg): regularises light links (two YUBI fingers on a floating hand gave NaN)
            prim.AddAppliedSchema("PhysxJointAPI")
            prim.CreateAttribute("physxJoint:armature", Sdf.ValueTypeNames.Float).Set(float(armature))
            print(f"  + Joint: {name} | armature {float(armature):.4g}")

# Explicit +-1e10 rad (deg in USD) on URDF continuous joints: PhysX wraps a revolute joint without limits to +-2 pi
# (eREVOLUTE), with limits it stays unwrapped like MuJoCo, Gazebo and the encoders; the MJCF export reads it as unlimited
CONTINUOUS_LIMIT_DEG = float(np.degrees(1e10))

def apply_continuous_joint_limits(stage, robot_prim_path, urdf_path):
    import xml.etree.ElementTree as ET
    names = {j.get("name") for j in ET.parse(urdf_path).getroot().findall("joint") if j.get("type") == "continuous"}
    for prim in Usd.PrimRange(stage.GetPrimAtPath(robot_prim_path)):
        if prim.GetName() in names and prim.IsA(UsdPhysics.RevoluteJoint):
            joint = UsdPhysics.RevoluteJoint(prim)
            joint.CreateLowerLimitAttr().Set(-CONTINUOUS_LIMIT_DEG)
            joint.CreateUpperLimitAttr().Set(CONTINUOUS_LIMIT_DEG)
            print(f"  + Joint: {prim.GetName()} | continuous: limits +-1e10 rad (PhysX keeps it unwrapped)")

def apply_collision_approximation(stage, robot_prim_path, config_data, urdf_path):
    """Per-link mesh collision approximation from `collision_approximation` (the import uses convex hulls).

    {link: token} or {link: {approximation: convexDecomposition, max_convex_hulls, error_percentage,
    voxel_resolution, hull_vertex_limit, shrink_wrap}} (PhysX convex decomposition settings).
    """
    links = config_data.get("collision_approximation") or {}
    if not links:
        return
    import xml.etree.ElementTree as ET
    from .urdf_friction import link_colliders
    names = {l.get("name") for l in ET.parse(urdf_path).getroot().findall("link")}
    params = {"max_convex_hulls": ("MaxConvexHulls", int), "error_percentage": ("ErrorPercentage", float),
              "voxel_resolution": ("VoxelResolution", int), "hull_vertex_limit": ("HullVertexLimit", int),
              "shrink_wrap": ("ShrinkWrap", bool)}
    for link, spec in links.items():
        if link not in names:
            continue
        spec = spec if isinstance(spec, dict) else {"approximation": spec}
        token = spec["approximation"]
        count = 0
        for collider in link_colliders(stage, robot_prim_path, link, names - {link}):
            # the approximation sits on the mesh inside the instanced collider
            if collider.IsInstance():
                collider.SetInstanceable(False)
            for prim in Usd.PrimRange(collider):
                if prim.HasAPI(UsdPhysics.MeshCollisionAPI):
                    UsdPhysics.MeshCollisionAPI(prim).GetApproximationAttr().Set(token)
                    if token == "convexDecomposition" and any(k in spec for k in params):
                        from pxr import PhysxSchema
                        api = PhysxSchema.PhysxConvexDecompositionCollisionAPI.Apply(prim)
                        for key, (attr, cast) in params.items():
                            if key in spec:
                                getattr(api, f"Create{attr}Attr")().Set(cast(spec[key]))
                    count += 1
        print(f"  + Collision: {link} | {token} | {count} meshes")

def apply_disable_gravity(stage, robot_prim_path, config_data):
    """`disable_gravity: true`: no gravity on any robot link (floating rigs, as their Gazebo links)."""
    if not config_data.get("disable_gravity"):
        return
    n = 0
    for prim in Usd.PrimRange(stage.GetPrimAtPath(robot_prim_path)):
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            prim.AddAppliedSchema("PhysxRigidBodyAPI")
            prim.CreateAttribute("physxRigidBody:disableGravity", Sdf.ValueTypeNames.Bool).Set(True)
            n += 1
    print(f"  + Gravity disabled on {n} links")

def apply_physx_mimic(stage, robot_prim_path, config_data):
    """PhysX mimic constraint for the followers listed in `physx_mimic_joints` (the importer writes Newton's only)."""
    names = set(config_data.get("physx_mimic_joints") or [])
    if not names:
        return
    from pxr import PhysxSchema
    for prim in Usd.PrimRange(stage.GetPrimAtPath(robot_prim_path)):
        if prim.GetName() not in names or not prim.IsA(UsdPhysics.Joint):
            continue
        ref = prim.GetRelationship("newton:mimicJoint").GetTargets()
        coef = prim.GetAttribute("newton:mimicCoef1").Get()
        if not ref or coef is None:
            print(f"  ! {prim.GetName()}: no mimic data from the URDF, skipped")
            continue
        axis = "rot" + (UsdPhysics.RevoluteJoint(prim).GetAxisAttr().Get() or "X")
        api = PhysxSchema.PhysxMimicJointAPI.Apply(prim, axis)
        api.CreateReferenceJointRel().SetTargets(ref)
        api.CreateReferenceJointAxisAttr().Set(axis)
        # PhysX: q_follower + gearing * q_reference + offset = 0
        api.CreateGearingAttr().Set(-float(coef))
        api.CreateOffsetAttr().Set(-float(prim.GetAttribute("newton:mimicCoef0").Get() or 0.0))
        # the constraint moves the follower; its own drive would hold it at the initial target
        drive = UsdPhysics.DriveAPI.Get(prim, "angular")
        if drive:
            drive.GetStiffnessAttr().Set(0.0)
        print(f"  + PhysX mimic: {prim.GetName()} = {coef} * {ref[0].name} ({axis})")

def apply_pad_torsion(stage, robot_prim_path, config_data):
    """Torsional friction on the colliders the `pad_joints` joints move (and their children): a fixed PhysX patch radius
    PAD_TORSION, MuJoCo's torsional coefficient on the same pads. Instanced colliders are de-instanced to take it."""
    pattern = config_data.get("pad_joints")
    if not pattern:
        return
    from pxr import PhysxSchema
    from .mjcf_export import PAD_TORSION
    rx, robot = re.compile(pattern), stage.GetPrimAtPath(robot_prim_path)
    links = {str(t) for p in Usd.PrimRange(robot) if p.IsA(UsdPhysics.Joint) and rx.fullmatch(p.GetName())
             for t in UsdPhysics.Joint(p).GetBody1Rel().GetTargets()}
    done = set()
    for link in sorted(links):
        top = stage.GetPrimAtPath(link)
        roots = set()
        for p in Usd.PrimRange(top, Usd.TraverseInstanceProxies()):
            if p.HasAPI(UsdPhysics.CollisionAPI) and p.IsInstanceProxy():
                while p.IsInstanceProxy():
                    p = p.GetParent()
                roots.add(p.GetPath())
        for path in roots:
            stage.GetPrimAtPath(path).SetInstanceable(False)
        for p in Usd.PrimRange(top):
            if p.HasAPI(UsdPhysics.CollisionAPI) and p.GetPath() not in done:
                api = PhysxSchema.PhysxCollisionAPI.Apply(p)
                api.CreateTorsionalPatchRadiusAttr().Set(0.0)
                api.CreateMinTorsionalPatchRadiusAttr().Set(PAD_TORSION)
                done.add(p.GetPath())
    print(f"  + Pad torsional friction: {len(done)} colliders under {len(links)} links (patch radius {PAD_TORSION} m)")

def apply_initial_pose(stage, robot_prim_path, config_data, urdf_path=None):
    apply_initial_pose_to_stage(stage, robot_prim_path, initial_pose(urdf_path, config_data))

def apply_friction(stage, robot_prim_path, config_data, urdf_path):
    apply_link_friction(stage, robot_prim_path, urdf_path, config_data)

SENSOR_TYPES = ("Camera", "OmniLidar", "Lidar", "IsaacImuSensor")

def sensor_prim_path(stage, parent_path, name):
    """`<parent>/<name>`, or `<name>_sensor` when a link visual already has that name (lidar.stl on laser_frame)."""
    prim = stage.GetPrimAtPath(f"{parent_path}/{name}")
    return f"{parent_path}/{name}_sensor" if prim and prim.GetTypeName() not in SENSOR_TYPES else f"{parent_path}/{name}"

# ---------------------------------------------------------
# SENSOR CREATION HELPERS
# ---------------------------------------------------------
def _create_camera(stage, path, config):
    cam_prim = stage.DefinePrim(path, "Camera")
    camera = UsdGeom.Camera(cam_prim)

    # Set Physical Camera Properties
    camera.GetHorizontalApertureAttr().Set(config.get("horizontal_aperture", 20.955))
    camera.GetVerticalApertureAttr().Set(config.get("vertical_aperture", 15.2908))
    camera.GetFocalLengthAttr().Set(config.get("focal_length", 50.0))
    clipping = config.get("clipping_range", [1.0, 1000000.0])
    camera.GetClippingRangeAttr().Set(Gf.Vec2f(clipping[0], clipping[1]))

    # Lens model (6.x OmniLensDistortion schemas): `lens: {model: opencv_fisheye, fx, fy, cx, cy, k: [k1..k4]}`
    # in pixels of image_width x image_height; k = 0 is the equidistant fisheye (r = f * theta).
    # `lens: {camera_info: package://...yaml}` takes them from a ROS calibration file (utils/camera_info.py).
    # RTX renders it inside a circle whose diameter is the image width (corners stay empty), for any fx.
    lens = config.get("lens") or {}
    if lens.get("model") == "opencv_fisheye":
        w, h = int(config.get("image_width", 640)), int(config.get("image_height", 480))
        cam_prim.AddAppliedSchema("OmniLensDistortionOpenCvFisheyeAPI")
        pre = "omni:lensdistortion:opencvFisheye:"
        cam_prim.CreateAttribute("omni:lensdistortion:model", Sdf.ValueTypeNames.Token).Set("opencvFisheye")
        cam_prim.CreateAttribute(pre + "imageSize", Sdf.ValueTypeNames.Int2).Set(Gf.Vec2i(w, h))
        for key, default in (("fx", None), ("fy", lens.get("fx")), ("cx", w / 2.0), ("cy", h / 2.0)):
            cam_prim.CreateAttribute(pre + key, Sdf.ValueTypeNames.Float).Set(float(lens.get(key, default)))
        for i, k in enumerate(list(lens.get("k") or []) + [0.0] * 4):
            if i < 4:
                cam_prim.CreateAttribute(pre + f"k{i + 1}", Sdf.ValueTypeNames.Float).Set(float(k))
        print(f"  + Lens: {path} opencvFisheye fx={lens.get('fx')} {w}x{h}")
    elif lens:
        raise SystemExit(f"Error: sensor lens model '{lens.get('model')}' is not supported (opencv_fisheye)")

    # Handle Rotation (if specified)
    rot = config.get("rotation", None)
    if rot:
        UsdGeom.XformCommonAPI(cam_prim).SetRotate(Gf.Vec3f(*rot))
    # forward_offset [m]: along the viewing axis (frame +Z), as the MJCF camera; the frame and TF stay
    off = float(config.get("forward_offset", 0.0))
    if off:
        UsdGeom.XformCommonAPI(cam_prim).SetTranslate(Gf.Vec3d(0.0, 0.0, off))

    # 6.x ROS camera helpers take their rate from the sensor prim (frameSkipCount deprecated)
    if IS_6:
        cam_prim.CreateAttribute("omni:sensor:tickRate", Sdf.ValueTypeNames.Float).Set(float(config.get("update_rate", 30.0)))

    # Handle Visibility
    is_visible = config.get("visible", True) 
    imageable = UsdGeom.Imageable(cam_prim)
    if is_visible:
        imageable.MakeVisible()
    else:
        imageable.MakeInvisible()

    print(f"  + Created Camera: {path} (Visible: {is_visible})")

def lidar_implementation(config):
    impl = config.get("implementation", "rtx" if IS_6 else "physx").lower()
    if impl == "physx" and IS_6:
        print("Warning: PhysX lidar was removed in Isaac Sim 6.x, falling back to RTX lidar")
        return "rtx"
    return impl

_SPHERE_DIRS = np.array([d for d in itertools.product((-1.0, 0.0, 1.0), repeat=3) if any(d)])
_SPHERE_DIRS /= np.linalg.norm(_SPHERE_DIRS, axis=1, keepdims=True)

def _ray_tri_distances(origin, dirs, tris):
    """Nearest positive hit distance per direction against triangles (N,3,3), -1 where a ray misses (Moller-Trumbore)."""
    v0, e1, e2 = tris[:, 0], tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0]
    hits = np.full(len(dirs), -1.0)
    for i, d in enumerate(dirs):
        h = np.cross(d, e2)
        det = np.einsum("ij,ij->i", e1, h)
        ok = np.abs(det) > 1e-12
        inv = 1.0 / np.where(ok, det, 1.0)
        s = origin - v0
        u = np.einsum("ij,ij->i", s, h) * inv
        q = np.cross(s, e1)
        v = (q @ d) * inv
        t = np.einsum("ij,ij->i", e2, q) * inv
        ok &= (u >= 0) & (v >= 0) & (u + v <= 1) & (t > 1e-9)
        if ok.any():
            hits[i] = t[ok].min()
    return hits

def _mesh_world_triangles(mesh, xform):
    """Fan-triangulated mesh in world space as (N,3,3), or None if empty."""
    pts = mesh.GetPointsAttr().Get()
    counts = mesh.GetFaceVertexCountsAttr().Get()
    idx = mesh.GetFaceVertexIndicesAttr().Get()
    if pts is None or counts is None or idx is None or len(counts) == 0:
        return None
    pts, counts, idx = np.asarray(pts, dtype=float), np.asarray(counts), np.asarray(idx)
    m = np.array(xform)
    pts = pts @ m[:3, :3] + m[3, :3]  # USD row-vector convention
    if (counts == 3).all():
        return pts[idx.reshape(-1, 3)]
    starts = np.concatenate(([0], np.cumsum(counts)[:-1]))
    first = np.repeat(starts, counts - 2)
    k = np.concatenate([np.arange(1, c - 1) for c in counts])
    return pts[idx[np.stack([first, first + k, first + k + 1], axis=1)]]

def _hide_lidar_enclosure(stage, robot_prim_path, lidar_path, range_min):
    """Set purpose guide (ignored by RTX) on visual meshes enclosing the lidar origin, which would block the scan.
      Same rule as the MJCF export: hit in all 26 directions, or a scan-plane (local XY) ray hits within range_min."""
    lidar_prim = stage.GetPrimAtPath(lidar_path)
    robot_prim = stage.GetPrimAtPath(robot_prim_path)
    if not lidar_prim or not robot_prim:
        return
    lidar_m = np.array(UsdGeom.Xformable(lidar_prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default()))
    origin = lidar_m[3, :3]
    ang = np.radians(np.arange(360))
    scan_dirs = np.stack([np.cos(ang), np.sin(ang), np.zeros(360)], axis=1) @ lidar_m[:3, :3]
    scan_dirs /= np.linalg.norm(scan_dirs, axis=1, keepdims=True)
    purposes = [UsdGeom.Tokens.default_, UsdGeom.Tokens.render]
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), purposes)
    for prim in Usd.PrimRange(robot_prim, Usd.TraverseInstanceProxies()):
        if not prim.IsA(UsdGeom.Mesh) or UsdGeom.Imageable(prim).ComputePurpose() not in purposes:
            continue
        box = cache.ComputeWorldBound(prim).ComputeAlignedRange()
        if box.IsEmpty() or not all(box.GetMin()[i] <= origin[i] <= box.GetMax()[i] for i in range(3)):
            continue
        xform = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        tris = _mesh_world_triangles(UsdGeom.Mesh(prim), xform)
        if tris is None:
            continue
        hits = _ray_tri_distances(origin, _SPHERE_DIRS, tris)
        scan = _ray_tri_distances(origin, scan_dirs, tris)
        if not ((hits >= 0).all() or ((scan >= 0) & (scan < range_min)).any()):
            continue
        target = prim
        while target.IsInstanceProxy():  # proxies are not editable; hide the owning instance
            target = target.GetParent()
        UsdGeom.Imageable(target).CreatePurposeAttr(UsdGeom.Tokens.guide)
        print(f"  + Hid lidar enclosure {target.GetPath()} (purpose guide)")

def _create_lidar(stage, path, config, robot_prim_path):
    impl = lidar_implementation(config)
    if impl == "rtx":
        if "/" in path:
            parent_path, sensor_name = path.rsplit("/", 1)
        else:
            print(f"Error: Invalid path for RTX Lidar: {path}")
            return

        profile = config.get("profile", "Example_Rotary")
        extra = {}
        if IS_6:
            # 6.x xform ops need a real Quatd; tickRate must equal scanRateBaseHz or scans never accumulate
            rate = int(round(config.get("rotation_rate", 20.0)))
            extra = {"omni:sensor:tickRate": float(rate), "omni:sensor:Core:scanRateBaseHz": rate}
            # Rays per scan = firing rate / scan rate; the OmniGraph scan path only supports full 360 deg scans
            if config.get("horizontal_resolution"):
                extra["omni:sensor:Core:patternFiringRateHz"] = int(round(rate * 360.0 / config["horizontal_resolution"]))
        # Profiles carry their own range (Example_Rotary_2D: 1-200 m); explicit keys override it
        for key, attr in (("min_range", "omni:sensor:Core:nearRangeM"), ("max_range", "omni:sensor:Core:farRangeM")):
            if key in config:
                extra[attr] = float(config[key])
        if "min_range" in config:
            # Returns closer than this (profile default 0.4 m) are dropped yet still block the ray
            extra["omni:sensor:Core:minDistBetweenEchosM"] = float(config.get("min_echo_distance", config["min_range"]))
        success, _ = omni.kit.commands.execute(
            "IsaacSensorCreateRtxLidar",
            path=sensor_name,
            parent=parent_path,
            config=profile,
            translation=(0, 0, 0),
            orientation=Gf.Quatd(1, 0, 0, 0) if IS_6 else (1, 0, 0, 0), # (w, x, y, z)
            **extra,
        )

        if success:
            print(f"  + Created RTX Lidar: {sensor_name} (Profile: {profile})")
            _hide_lidar_enclosure(stage, robot_prim_path, path, float(config.get("min_range", 0.0)))
        else:
            print(f"  ! FAILED to create RTX Lidar: {sensor_name}")

    else:
        lidar_prim = stage.DefinePrim(path, "Lidar")
        
        lidar_prim.CreateAttribute("minRange", Sdf.ValueTypeNames.Float).Set(config.get("min_range", 0.1))
        lidar_prim.CreateAttribute("maxRange", Sdf.ValueTypeNames.Float).Set(config.get("max_range", 10.0))
        lidar_prim.CreateAttribute("horizontalFov", Sdf.ValueTypeNames.Float).Set(config.get("horizontal_fov", 360.0))
        lidar_prim.CreateAttribute("horizontalResolution", Sdf.ValueTypeNames.Float).Set(config.get("horizontal_resolution", 0.5))
        lidar_prim.CreateAttribute("verticalFov", Sdf.ValueTypeNames.Float).Set(config.get("vertical_fov", 10.0))
        lidar_prim.CreateAttribute("verticalResolution", Sdf.ValueTypeNames.Float).Set(config.get("vertical_resolution", 1.0))
        lidar_prim.CreateAttribute("rotationRate", Sdf.ValueTypeNames.Float).Set(config.get("rotation_rate", 20.0))
        lidar_prim.CreateAttribute("drawLines", Sdf.ValueTypeNames.Bool).Set(config.get("draw_lines", False))
        lidar_prim.CreateAttribute("drawPoints", Sdf.ValueTypeNames.Bool).Set(config.get("draw_points", False))
        lidar_prim.CreateAttribute("highLod", Sdf.ValueTypeNames.Bool).Set(config.get("high_lod", False))

        print(f"  + Created PhysX Lidar: {path}")

def _create_imu(stage, path, config):
    imu_prim = stage.DefinePrim(path, "IsaacImuSensor")
    rate = config.get("update_rate", 100.0)
    imu_prim.CreateAttribute("sensorPeriod", Sdf.ValueTypeNames.Float).Set(1.0 / rate)

    print(f"  + Created IMU: {path} (Update Rate: {rate} Hz)")

def apply_sensor_settings(stage, robot_prim_path, config_data):
    print("--- Configuring Sensors ---")
    sensors = config_data.get("sensors", {})
    if not sensors: return

    # Build Link Map
    link_map = {}
    robot_prim = stage.GetPrimAtPath(robot_prim_path)
    for prim in Usd.PrimRange(robot_prim):
        link_map[prim.GetName()] = prim.GetPath()

    for name, settings in sensors.items():
        parent = settings.get("parent_link")
        if parent in link_map:
            parent_prim = stage.GetPrimAtPath(link_map[parent])
            if parent_prim.IsInstanceable():  # a link with one visual is an instance; children cannot be authored under it
                parent_prim.SetInstanceable(False)
            full_path = sensor_prim_path(stage, link_map[parent], name)
            stype = settings.get("type")
            if stype == "camera":
                lens = lens_from_camera_info(settings.get("lens"), int(settings.get("image_width", 640)),
                                             int(settings.get("image_height", 480)),
                                             config_data.get("ros_package_paths"))
                _create_camera(stage, full_path, dict(settings, lens=lens) if lens else settings)
            elif stype == "lidar": _create_lidar(stage, full_path, settings, robot_prim_path)
            elif stype == "imu":   _create_imu(stage, full_path, settings)
        else:
            print(f"Warning: Parent link '{parent}' not found for sensor '{name}'")
