"""A camera alone as a spawnable entity (no robot): the floating rig's head camera, posed by the runner's pose drive.

  python3 scripts/export_camera.py --out <sobits_sim_worlds>/export/usd/sensors/head_camera/head_camera.usda
      [--name head_camera] [--width 1280] [--height 720] [--hfov 110] [--rate 30] [--namespace en02_op_floating]

Layout: /<name> (default prim) / <name>_link (kinematic rigid body: the pose drive's root, TF child) /
<name>_color_optical_frame / <name> (Camera) and the ROS camera graph ROS2_Camera_<name>: <ns>/<name>/color/image_raw
and color/camera_info, frame <name>_color_optical_frame, as the descriptors' head cameras. The namespace is baked as
a placeholder; SpawnEntity's entity_namespace replaces it (isaac_sim.py apply_namespace). Run in Isaac's Python.
"""
import argparse
import math
import os
import sys

os.environ.setdefault("OMNI_KIT_ACCEPT_EULA", "yes")
sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


def parse_args():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--out", required=True, help="output .usda / .usd")
    p.add_argument("--name", default="head_camera")
    p.add_argument("--width", type=int, default=1280)
    p.add_argument("--height", type=int, default=720)
    p.add_argument("--hfov", type=float, default=110.0, help="horizontal field of view [deg] (Gazebo / MuJoCo: 110)")
    p.add_argument("--rate", type=float, default=30.0)
    p.add_argument("--namespace", default="en02_op_floating")
    return p.parse_args()


def main():
    args = parse_args()
    from utils.ros_env import ensure_bundled_ros
    ensure_bundled_ros()
    from isaacsim import SimulationApp
    app = SimulationApp({"renderer": "RayTracedLighting", "headless": True})
    import omni.usd
    from pxr import Gf, UsdGeom, UsdPhysics
    from utils.isaac_ros2 import create_ros2_bridge
    from utils.isaac_wrappers import _create_camera

    ctx = omni.usd.get_context()
    ctx.new_stage()
    stage = ctx.get_stage()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    n = args.name
    top = UsdGeom.Xform.Define(stage, f"/{n}")
    stage.SetDefaultPrim(top.GetPrim())
    link = UsdGeom.Xform.Define(stage, f"/{n}/{n}_link")
    body = link.GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(body).CreateKinematicEnabledAttr(True)
    UsdPhysics.MassAPI.Apply(body).CreateMassAttr(0.1)
    optical = UsdGeom.Xform.Define(stage, f"/{n}/{n}_link/{n}_color_optical_frame")
    # REP-103 optical frame: z forward, x right, y down (rpy -pi/2, 0, -pi/2 from the link)
    UsdGeom.XformCommonAPI(optical).SetRotate(Gf.Vec3f(-90.0, 0.0, -90.0), UsdGeom.XformCommonAPI.RotationOrderXYZ)
    h_ap = 20.955
    cam_cfg = {"horizontal_aperture": h_ap, "vertical_aperture": h_ap * args.height / args.width,
               "focal_length": h_ap / (2.0 * math.tan(math.radians(args.hfov) / 2.0)),
               "clipping_range": [0.01, 20.0], "rotation": [180, 0, 0], "visible": False,
               "image_width": args.width, "image_height": args.height, "update_rate": args.rate}
    _create_camera(stage, f"{optical.GetPath()}/{n}", cam_cfg)
    frame = f"{n}_color_optical_frame"
    config = {
        "sensors": {n: {**cam_cfg, "type": "camera", "parent_link": frame, "frame_id": frame,
                        "rgb": {"topic": f"{n}/color/image_raw", "info_topic": f"{n}/color/camera_info",
                                "frame_id": frame, "compressed": False},
                        "depth": {"enabled": False}, "pcl": {"enabled": False}}},
        "ros2": {"enabled": True, "namespace": args.namespace, "domain_id": 0, "use_domain_id_env": True,
                 "publish_tf": False, "publish_joint_states": False, "ground_truth": {"enabled": False},
                 "control": {"enabled": False}, "mobile_base": {"enabled": False}},
    }
    create_ros2_bridge(stage, f"/{n}", config)
    for _ in range(5):
        app.update()
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    stage.GetRootLayer().Export(args.out)
    nodes = [p.GetPath() for p in stage.Traverse() if p.GetTypeName() == "OmniGraphNode"]
    print(f"wrote {args.out}: {len(nodes)} graph nodes, camera {cam_cfg['focal_length']:.3f} mm focal", flush=True)
    app.close()


if __name__ == "__main__":
    main()
