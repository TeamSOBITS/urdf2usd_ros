"""<asset>.manifest.json next to a converted USD: what a launch-time composer needs without pxr.

Links (rigid bodies) and their prim paths, the articulation root and its pose in the file, the ROS graph nodes
whose namespace follows the robot, the control graphs and the controller YAML. export_end_effectors.py adds the
robot's flange poses per end-effector type (`mounts`).
"""
import json
import os


def manifest_path(usd_path):
    return os.path.splitext(usd_path)[0] + ".manifest.json"


def write_manifest(usd_path, config_data):
    from pxr import Usd, UsdGeom, UsdPhysics

    stage = Usd.Stage.Open(usd_path)
    root = stage.GetDefaultPrim()
    prims = list(Usd.PrimRange(root))
    art = [p for p in prims if p.HasAPI(UsdPhysics.ArticulationRootAPI)]
    xf = UsdGeom.XformCache()
    ros = config_data.get("ros2") or {}
    data = {
        "robot_id": config_data.get("robot_descriptor") or root.GetName(),
        "default_prim": str(root.GetPath()),
        "links": {p.GetName(): str(p.GetPath()) for p in prims if p.HasAPI(UsdPhysics.RigidBodyAPI)},
        "articulation_root": str(art[0].GetPath()) if art else None,
        # row-major 4x4, USD row-vector convention (translation in the last row)
        "articulation_root_in_file": [list(r) for r in xf.GetLocalToWorldTransform(art[0])] if art else None,
        "articulation_root_schemas": [s for s in art[0].GetAppliedSchemas() if "Articulation" in s] if art else [],
        "namespace": ros.get("namespace", ""),
        "namespaced_nodes": [str(p.GetPath()) for p in prims if p.GetTypeName() == "OmniGraphNode"
                             and p.GetAttribute("inputs:nodeNamespace")],
        "control_graphs": [str(p.GetPath()) for p in prims if p.GetTypeName() == "OmniGraph"
                           and p.GetName() in ("ROS2_Control", "ROS2_GroundTruth")],
        "controller_config_nodes": [str(p.GetPath()) for p in prims if p.GetTypeName() == "OmniGraphNode"
                                    and p.GetAttribute("inputs:controllerConfig")],
        "controller_yaml": os.path.basename(os.path.splitext(usd_path)[0] + "_ros2_control.yaml"),
    }
    with open(manifest_path(usd_path), "w") as f:
        json.dump(data, f, indent=1)
    return data
