#!/usr/bin/env python3
"""Fixed-base copy of a robot selection layer: a fixed joint welds the articulation root link to the world.

usage: make_fixed_base_selection.py <select/robot_a_b.usda>   -> <select/robot_a_b_fixed.usda> (+ controller YAML)
The joint holds the link at its pose in the USD, so the robot must be spawned at the world origin.
"""
import math
import os
import shutil
import sys

from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics

src = os.path.abspath(sys.argv[1])
dst = src[:-len('.usda')] + '_fixed.usda'
stem = os.path.basename(src)[:-len('.usda')]
shutil.copyfile(src, dst)
yaml_src = src[:-len('.usda')] + '_ros2_control.yaml'
shutil.copyfile(yaml_src, dst[:-len('.usda')] + '_ros2_control.yaml')

stage = Usd.Stage.Open(dst)
root = next(p for p in stage.Traverse() if p.HasAPI(UsdPhysics.ArticulationRootAPI))
pose = UsdGeom.Xformable(root).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
joint = UsdPhysics.FixedJoint.Define(stage, stage.GetDefaultPrim().GetPath().AppendPath('Physics/fix_base'))
joint.CreateBody1Rel().SetTargets([root.GetPath()])
joint.CreateLocalPos0Attr(Gf.Vec3f(pose.ExtractTranslation()))
joint.CreateLocalRot0Attr(Gf.Quatf(pose.ExtractRotationQuat()))
joint.CreateLocalPos1Attr(Gf.Vec3f(0))
joint.CreateLocalRot1Attr(Gf.Quatf(1))
# a plain constraint next to the floating articulation, not a new articulation root
joint.CreateExcludeFromArticulationAttr(True)
# Official YUBI pads: real2sim's pad geoms have friction 4 with priority 1, so MuJoCo's pad/cup contact uses 4;
# combine "max" makes ours the pad's value (the URDF's 2.0 let the cup creep and slip at lift-off).
PAD_MU = 4.0
for side in ('left', 'right'):
    for finger in ('left', 'right'):
        mat = stage.GetPrimAtPath(stage.GetDefaultPrim().GetPath().AppendPath(
            f'PhysicsMaterials/{side}_{finger}_finger_link'))
        if mat and 'yubi_official' in stem:
            mat.GetAttribute('physxMaterial:frictionCombineMode').Set('max')
            mat.GetAttribute('physics:staticFriction').Set(PAD_MU)
            mat.GetAttribute('physics:dynamicFriction').Set(PAD_MU)
# Official YUBI arms: 4x stiffness, 2x damping (same damping ratio, 2x bandwidth). The 10 Hz auto gains let
# the hand sag/lag 5 mm, enough to put the client-replayed real2sim grasp low on the cup and drop it.
if 'yubi_official' in stem:
    for joint in stage.GetPrimAtPath(stage.GetDefaultPrim().GetPath().AppendPath('Physics')).GetChildren():
        if joint.GetName().startswith('arm_') and joint.GetName().endswith('_joint'):
            for attr, scale in (('stiffness', 4.0), ('damping', 2.0)):
                a = joint.GetAttribute(f'drive:angular:physics:{attr}')
                if a and a.Get() is not None:
                    a.Set(a.Get() * scale)
# Official YUBI jaws as yubi-real2sim's CbPC: per jaw 0.5 x (kp 120, kd 6, 0.7132 N m); a driven mimic jaw
# keeps both jaws equal under load (stiffness 0 let it trail the leader by 0.05-0.07 rad on the cup).
JAW = {'stiffness': 60.0 * math.pi / 180.0, 'damping': 3.0 * math.pi / 180.0, 'maxForce': 0.3566}
if 'yubi_official' in stem:
    for joint in stage.GetPrimAtPath(stage.GetDefaultPrim().GetPath().AppendPath('Physics')).GetChildren():
        if joint.GetName().endswith('_finger_joint'):
            for attr, value in JAW.items():
                joint.GetAttribute(f'drive:angular:physics:{attr}').Set(value)
# Official YUBI, cup-on-plate task: no cast shadows from the robot (real2sim's renders have none; the sun put
# a black arm shadow over the plate in the wrist images).
if 'yubi_official' in stem:
    for prim in Usd.PrimRange(stage.GetDefaultPrim()):
        mesh = prim.IsA(UsdGeom.Mesh) and UsdGeom.Imageable(prim).ComputePurpose() != UsdGeom.Tokens.guide
        if mesh or prim.IsInstance():                   # instanced visuals inherit it from the instance prim
            UsdGeom.PrimvarsAPI(prim).CreatePrimvar('doNotCastShadows', Sdf.ValueTypeNames.Bool).Set(True)
# Official YUBI, cup-on-plate task: unlit flat black/red hand parts, as real2sim's wrist images show them
# (0,0,0 and 148,0,0); with the camera set back as there, grey highlights were the hand's remaining difference.
FLAT = {'yubi_official_black': (0.0, 0.0, 0.0), 'yubi_official_red': (0.296, 0.0, 0.0)}
if 'yubi_official' in stem:
    for prim in Usd.PrimRange(stage.GetDefaultPrim()):
        if prim.GetName() in FLAT and prim.GetTypeName() == 'Material':
            prim.GetAttribute('inputs:diffuseColor').Set(Gf.Vec3f(0.0))
            prim.GetAttribute('inputs:roughness').Set(1.0)
            sh = prim.GetChild('PreviewSurface')
            sh.CreateAttribute('inputs:emissiveColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*FLAT[prim.GetName()]))
            sh.CreateAttribute('inputs:useSpecularWorkflow', Sdf.ValueTypeNames.Int).Set(1)
            sh.CreateAttribute('inputs:specularColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(0.0))
cm = stage.GetPrimAtPath(stage.GetDefaultPrim().GetPath().AppendPath('ROS2_Control/ControlManager'))
cm.GetAttribute('inputs:controllerConfig').Set(f'{stem}_fixed_ros2_control.yaml')
stage.GetRootLayer().Save()
print(dst, 'root', root.GetPath(), 'at', pose.ExtractTranslation())
