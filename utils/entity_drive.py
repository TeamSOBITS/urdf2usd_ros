"""Pose drive and joint exchange of spawned entities in the host runner, the protocol of mujoco_sim_server
(mujoco_ros2_control), so a robot's launch is the same for both simulators.

Joint exchange (SimEntitySystem with server /isaac_sim is the ros2_control side), for every spawned articulation
without an active in-process ROS2ControlManager (its ROS2_Control graph switched off through graphs_off):
  /isaac_sim/<entity>/joint_states    sensor_msgs/JointState every physics step, sim-time stamp
                                      (position, velocity, effort = projected joint force)
  /isaac_sim/<entity>/joint_commands  sensor_msgs/JointState: position -> drive position targets, velocity -> drive
                                      velocity targets; NaN or a missing array leaves them as they are
Pose drive of the entity's root body, set on /isaac_sim before spawning with pose_drives.<entity>.<key> (strings):
  topic       geometry_msgs/PoseStamped target of the root body (relative: under the entity namespace); unset = none
  frame_pose  "x y z qw qx qy qz", the world pose of the targets' frame when their frame_id is not world / empty
  frequency   [Hz] and damping (ratio) of the mass-normalized PD (defaults 10, 1)
  max_force   [N] and max_torque [N m]: clamp of the PD wrench (defaults 50, 5); gravity is compensated on top
  tf          true (default): <tf_frame> -> <root body> on /tf at the node's tf_rate
  tf_frame    parent frame of that transform (default world; another frame is the one at frame_pose)
An articulation root gets the clamped wrench before every physics step (at the root's centre of mass, with the
whole articulation's weight and its moment added); a kinematic rigid body (the head camera) is put at the target
through the entity's USD transform (a PhysX kinematic target alone moves neither the render nor its children). With
no target yet, or after the simulation stops, the root holds where it is. A root that flies apart (a solver blow-up,
non-finite or past BLOWUP) is put back at rest where it was a quarter second before, with a warning.
"""
import collections
import math
import time

import numpy as np

DEFAULTS = {"frequency": 10.0, "damping": 1.0, "max_force": 50.0, "max_torque": 5.0}
CONTROL_NODE = "isaacsim.ros2.control.ROS2ControlManager"
IDX = np.array([0], dtype=np.int32)
BLOWUP = (50.0, 500.0)  # root speeds [m/s, rad/s] of a solver blow-up (it reaches 1e9 within a few steps)
HISTORY = 64  # sane root poses kept (physics steps); a blow-up resets to the oldest, before the hand got stuck


def _qmul(a, b):  # quaternions as (x, y, z, w)
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return np.array([aw * bx + ax * bw + ay * bz - az * by, aw * by - ax * bz + ay * bw + az * bx,
                     aw * bz + ax * by - ay * bx + az * bw, aw * bw - ax * bx - ay * by - az * bz])


def _qconj(q):
    return np.array([-q[0], -q[1], -q[2], q[3]])


def _rot(q, v):
    return _qmul(_qmul(q, np.array([*v, 0.0])), _qconj(q))[:3]


def _matrix(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def _rotvec(q):
    """Rotation vector of a unit quaternion (x, y, z, w), the short way round."""
    if q[3] < 0:
        q = -q
    s = np.linalg.norm(q[:3])
    return np.zeros(3) if s < 1e-12 else q[:3] / s * 2.0 * math.atan2(s, q[3])


def _clamp(v, limit):
    n = np.linalg.norm(v)
    return v * (limit / n) if n > limit else v


class _Entity:
    def __init__(self, name, path, kind, root, child):
        self.name, self.path, self.kind, self.root, self.child = name, path, kind, root, child
        self.drive, self.io, self.tf, self.tf_frame = None, False, False, "world"
        self.subs, self.state_pub = [], None
        self.view, self.hold, self.target = None, None, None
        self.dof_index, self.pos_targets, self.vel_targets, self.dirty = {}, None, None, False
        self.mass = self.coms = self.inertias = None
        self.spawn_pose = self.failing = None
        self.fresh = True  # PhysX parses a spawned entity on the next frame: no view before that
        self.rel = self.xform_op = None  # kinematic: root in the entity prim's frame, the entity's transform op
        self.good, self.resets = collections.deque(maxlen=HISTORY), 0  # recent sane root poses; blow-up resets


class EntityDrives:
    """Entities by name; views are (re)built while playing, since PhysX tensor views die when the timeline stops."""

    def __init__(self, node, stage_fn):
        from geometry_msgs.msg import PoseStamped
        from sensor_msgs.msg import JointState
        from tf2_msgs.msg import TFMessage
        import rclpy.qos
        self._node, self._stage_fn = node, stage_fn
        self._PoseStamped, self._JointState, self._TFMessage = PoseStamped, JointState, TFMessage
        self._qos = rclpy.qos.qos_profile_sensor_data
        self._entities = {}
        self._sim_view = None
        self._gravity = np.array([0.0, 0.0, -9.81])
        self._tf_pub = node.create_publisher(TFMessage, "/tf", 100)
        node.declare_parameter("tf_rate", 50.0)
        self._next_tf = self._last_stamp = 0.0
        self._log = node.get_logger()
        import omni.physx
        self._step_sub = omni.physx.get_physx_interface().subscribe_physics_on_step_events(  # noqa: F841
            self._on_step, True, 10)

    # ------------------------------------------------------------------ registration (stage side)
    def note_spawn(self, prim):
        """A top-level entity just appeared: articulation (drive + joint exchange) or kinematic body (drive)."""
        from pxr import Usd, UsdGeom, UsdPhysics
        name, path = prim.GetName(), str(prim.GetPath())
        self.forget(name)
        root = kind = None
        for p in Usd.PrimRange(prim):
            if p.HasAPI(UsdPhysics.ArticulationRootAPI):
                root, kind = p, "articulation"
                break
        if root is None:
            for p in Usd.PrimRange(prim):
                kin = p.GetAttribute("physics:kinematicEnabled")
                if p.HasAPI(UsdPhysics.RigidBodyAPI) and kin and kin.Get():
                    root, kind = p, "kinematic"
                    break
        if root is None:
            return
        e = _Entity(name, path, kind, str(root.GetPath()), root.GetName())
        m = UsdGeom.XformCache(Usd.TimeCode.Default()).GetLocalToWorldTransform(root)
        t, r = m.ExtractTranslation(), m.RemoveScaleShear().ExtractRotationQuat()
        e.spawn_pose = (np.array([t[0], t[1], t[2]]), np.array([*r.GetImaginary(), r.GetReal()]))
        if kind == "kinematic":
            m, _ = UsdGeom.XformCache(Usd.TimeCode.Default()).ComputeRelativeTransform(root, prim)
            t, r = m.ExtractTranslation(), m.RemoveScaleShear().ExtractRotationQuat()
            e.rel = (np.array([t[0], t[1], t[2]]), np.array([*r.GetImaginary(), r.GetReal()]))
            e.hold = e.spawn_pose
        ns = prim.GetAttribute("isaac:namespace")
        ns = "/" + ((ns.Get() if ns else "") or name).strip("/")
        params = self._node.get_parameters_by_prefix(f"pose_drives.{name}")
        cfg = {k: v.value for k, v in params.items()}
        if cfg.get("topic"):
            e.drive = {k: float(cfg.get(k, d)) for k, d in DEFAULTS.items()}
            fp = [float(v) for v in str(cfg.get("frame_pose", "0 0 0 1 0 0 0")).split()]
            e.drive["frame"] = (np.array(fp[:3]), np.array([fp[4], fp[5], fp[6], fp[3]]))
            e.tf = str(cfg.get("tf", "true")).lower() != "false"
            e.tf_frame = str(cfg.get("tf_frame", "world"))
            topic = cfg["topic"] if cfg["topic"].startswith("/") else f"{ns}/{cfg['topic']}"
            e.subs.append(self._node.create_subscription(
                self._PoseStamped, topic, lambda msg, e=e: self._on_target(e, msg), self._qos))
        controlled = any(p.GetTypeName() == "OmniGraphNode" and p.GetAttribute("node:type").Get() == CONTROL_NODE
                         for p in Usd.PrimRange(prim))
        if kind == "articulation" and not controlled:
            e.io = True
            e.state_pub = self._node.create_publisher(self._JointState, f"~/{name}/joint_states", self._qos)
            e.subs.append(self._node.create_subscription(
                self._JointState, f"~/{name}/joint_commands", lambda msg, e=e: self._on_command(e, msg), self._qos))
        if e.drive or e.io:
            self._entities[name] = e
            self._log.info(f"entity {name}: {kind} {e.root}" + (f", pose drive on {topic}" if e.drive else "")
                           + (", joint exchange" if e.io else ""))

    def forget(self, name):
        e = self._entities.pop(name, None)
        if e:
            for s in e.subs:
                self._node.destroy_subscription(s)
            if e.state_pub:
                self._node.destroy_publisher(e.state_pub)

    # ------------------------------------------------------------------ ROS callbacks (main thread)
    def _on_target(self, e, msg):
        p, o = msg.pose.position, msg.pose.orientation
        pos, quat = np.array([p.x, p.y, p.z]), np.array([o.x, o.y, o.z, o.w])
        n = np.linalg.norm(quat)
        quat = quat / n if n > 1e-9 else np.array([0.0, 0.0, 0.0, 1.0])
        if msg.header.frame_id not in ("", "world"):
            fp, fq = e.drive["frame"]
            pos, quat = fp + _rot(fq, pos), _qmul(fq, quat)
        e.target = (pos, quat)
        if e.kind == "kinematic":
            self._place(e, pos, quat)

    def _place(self, e, pos, quat):
        """Entity prim transform that puts the kinematic root at (pos, quat)."""
        from pxr import Gf, UsdGeom
        stage = self._stage_fn()
        prim = stage.GetPrimAtPath(e.path) if stage else None
        if not prim or not prim.IsValid():
            return
        rq = _qconj(e.rel[1])
        q = _qmul(quat, rq)
        t = pos - _rot(q, e.rel[0])
        if e.xform_op is None:
            xf = UsdGeom.Xformable(prim)
            xf.ClearXformOpOrder()
            e.xform_op = xf.AddTransformOp()
        m = Gf.Matrix4d().SetRotate(Gf.Quatd(float(q[3]), float(q[0]), float(q[1]), float(q[2])))
        m.SetTranslateOnly(Gf.Vec3d(*map(float, t)))
        e.xform_op.Set(m)

    def _on_command(self, e, msg):
        if e.pos_targets is None:
            return
        for i, n in enumerate(msg.name):
            k = e.dof_index.get(n)
            if k is None:
                continue
            if i < len(msg.position) and not math.isnan(msg.position[i]):
                e.pos_targets[0, k] = msg.position[i]
                e.dirty = True
            if i < len(msg.velocity) and not math.isnan(msg.velocity[i]):
                e.vel_targets[0, k] = msg.velocity[i]
                e.dirty = True

    # ------------------------------------------------------------------ views (main loop, every frame)
    def tick(self):
        """Drop removed entities; build views while playing (after a stop they hold where they are)."""
        import omni.timeline
        stage = self._stage_fn()
        if stage is None:  # between the stages of a /load_world
            return
        for name in [n for n, e in self._entities.items() if not stage.GetPrimAtPath(e.path).IsValid()]:
            self.forget(name)
        if not self._entities or not omni.timeline.get_timeline_interface().is_playing():
            return
        if self._sim_view is None or not self._sim_view.is_valid:
            import omni.physics.tensors as tensors
            import omni.usd
            self._sim_view = tensors.create_simulation_view("numpy", stage_id=omni.usd.get_context().get_stage_id())
            self._sim_view.set_subspace_roots("/")
            self._gravity = self._scene_gravity(stage)
            for e in self._entities.values():
                e.view = None
        now = time.monotonic()
        for e in self._entities.values():
            if e.fresh:
                e.fresh = False
            elif e.view is None and e.kind == "articulation":
                try:
                    self._make_view(e)
                    e.failing = None
                except Exception as ex:  # PhysX parses a new entity a frame later: retried every frame
                    e.view, e.failing = None, e.failing or now
                    if now - e.failing > 2.0:
                        self._log.warning(f"entity {e.name}: no view ({type(ex).__name__}: {ex})",
                                          throttle_duration_sec=10.0)

    def _scene_gravity(self, stage):
        from pxr import UsdPhysics
        for p in stage.Traverse():
            if p.IsA(UsdPhysics.Scene):
                s = UsdPhysics.Scene(p)
                d, m = s.GetGravityDirectionAttr().Get(), s.GetGravityMagnitudeAttr().Get()
                d = np.array(d) if d is not None and np.linalg.norm(d) > 0 else np.array([0.0, 0.0, -1.0])
                m = 9.81 if m is None or m < 0 or math.isinf(m) else m  # -inf: the default
                return d / np.linalg.norm(d) * m
        return np.array([0.0, 0.0, -9.81])

    def _make_view(self, e):
        """Articulation view; the mass properties are read once (constant)."""
        v = self._sim_view.create_articulation_view(e.root)
        if v is None or v.count != 1:
            raise RuntimeError(f"articulation view of {e.root}")
        e.mass = np.asarray(v.get_masses(), float)[0]
        e.coms = np.asarray(v.get_coms(), float)[0]
        e.inertias = np.asarray(v.get_inertias(), float)[0].reshape(-1, 3, 3)
        e.dof_index = {n: i for i, n in enumerate(v.shared_metatype.dof_names)}
        if e.io:
            e.pos_targets = np.asarray(v.get_dof_position_targets(), np.float32).copy()
            e.vel_targets = np.asarray(v.get_dof_velocity_targets(), np.float32).copy()
        pose = np.asarray(v.get_root_transforms(), float)[0]
        e.view = v
        # first view: the spawn pose (the body may have fallen a frame before it); later: where the stop left it
        e.hold = e.spawn_pose or (pose[:3], pose[3:7])
        e.spawn_pose, e.target = None, None
        e.good.clear()

    # ------------------------------------------------------------------ physics (before every step)
    def _on_step(self, dt):
        if self._sim_view is None or not self._sim_view.is_valid:
            return
        from isaacsim.core.simulation_manager import SimulationManager
        stamp = SimulationManager.get_simulation_time()
        frames = []
        for e in list(self._entities.values()):
            if e.kind == "kinematic":
                if e.tf:
                    frames.append((e, e.target or e.hold))
                continue
            if e.view is None:
                continue
            try:
                pose = self._step_entity(e)
            except Exception as ex:  # a dead view (world reload): rebuilt by tick()
                self._log.warning(f"entity {e.name}: {type(ex).__name__}: {ex}", throttle_duration_sec=5.0)
                e.view = None
                continue
            if e.io:
                self._publish_joints(e, stamp)
            if e.tf and pose is not None:
                frames.append((e, pose))
        if stamp < self._last_stamp:  # sim time restarted (stop / world reload)
            self._next_tf = 0.0
        self._last_stamp = stamp
        if frames and stamp >= self._next_tf:
            rate = self._node.get_parameter("tf_rate").value
            self._next_tf = stamp + (1.0 / rate if rate > 0 else math.inf)
            self._publish_tf(frames, stamp)

    def _step_entity(self, e):
        v = e.view
        if e.io and e.dirty:
            v.set_dof_position_targets(e.pos_targets, IDX)
            v.set_dof_velocity_targets(e.vel_targets, IDX)
            e.dirty = False
        root = np.asarray(v.get_root_transforms(), float)[0]
        pos, quat = root[:3], root[3:7]
        if e.drive:
            vel = np.asarray(v.get_root_velocities(), float)[0]
            if (not np.isfinite(root).all() or not np.isfinite(vel).all()
                    or np.linalg.norm(vel[:3]) > BLOWUP[0] or np.linalg.norm(vel[3:6]) > BLOWUP[1]):
                return self._reset(e, v, vel)
            e.good.append((pos.copy(), quat.copy()))
            self._apply_wrench(e, v, pos, quat, vel)
        return pos, quat

    def _reset(self, e, v, vel):
        """The articulation at rest where it was HISTORY steps ago (else the hold), its joints at their targets."""
        pos, quat = e.good[0] if e.good else e.hold
        e.good.clear()
        v.set_root_transforms(np.array([[*pos, *quat]], np.float32), IDX)
        v.set_root_velocities(np.zeros((1, 6), np.float32), IDX)
        q = np.asarray(v.get_dof_position_targets(), np.float32).copy()
        v.set_dof_positions(np.where(np.isfinite(q), q, 0.0).astype(np.float32), IDX)
        v.set_dof_velocities(np.zeros_like(q), IDX)
        e.resets += 1
        self._log.warning(f"entity {e.name}: physics blew up (root {np.linalg.norm(vel[:3]):.3g} m/s, "
                          f"{np.linalg.norm(vel[3:6]):.3g} rad/s), reset ({e.resets} so far)", throttle_duration_sec=2.0)
        return pos, quat

    def _apply_wrench(self, e, v, pos, quat, vel):
        """mujoco_sim_server's drive: clamped mass-normalized PD on the root plus the articulation's weight."""
        d = e.drive
        w = 2.0 * math.pi * d["frequency"]
        kp, kd = w * w, 2.0 * d["damping"] * w
        links = np.asarray(v.get_link_transforms(), float)[0]
        n = len(e.mass)
        rots = [_matrix(links[i, 3:7]) for i in range(n)]
        coms = np.array([links[i, :3] + rots[i] @ e.coms[i, :3] for i in range(n)])
        mass = float(e.mass.sum())
        com = (e.mass[:, None] * coms).sum(0) / mass
        inertia = np.zeros((3, 3))
        for i in range(n):  # composite inertia about the articulation's centre of mass, world axes
            r = coms[i] - com
            inertia += rots[i] @ e.inertias[i] @ rots[i].T + e.mass[i] * (r @ r * np.eye(3) - np.outer(r, r))
        tpos, tquat = e.target or e.hold
        force = _clamp(mass * (kp * (tpos - pos) - kd * vel[:3]), d["max_force"])
        err = _rotvec(_qmul(tquat, _qconj(quat)))
        torque = _clamp(np.maximum(np.diag(inertia), 1e-4) * (kp * err - kd * vel[3:6]), d["max_torque"])
        weight = -mass * self._gravity
        at = coms[0]  # the root's centre of mass, where the PD force acts (MuJoCo: xipos)
        torque = torque + np.cross(com - at, weight)
        forces, torques, where = (np.zeros((1, v.max_links, 3), dtype=np.float32) for _ in range(3))
        forces[0, 0], torques[0, 0], where[0, 0] = force + weight, torque, at
        v.apply_forces_and_torques_at_position(forces, torques, where, IDX, True)

    def _publish_joints(self, e, stamp):
        v = e.view
        msg = self._JointState()
        msg.header.stamp = self._stamp(stamp)
        msg.name = list(e.dof_index)
        msg.position = np.asarray(v.get_dof_positions(), float)[0].tolist()
        msg.velocity = np.asarray(v.get_dof_velocities(), float)[0].tolist()
        try:
            msg.effort = np.asarray(v.get_dof_projected_joint_forces(), float)[0].tolist()
        except Exception:
            msg.effort = [0.0] * len(msg.name)
        e.state_pub.publish(msg)

    def _publish_tf(self, frames, stamp):
        from geometry_msgs.msg import TransformStamped
        msg = self._TFMessage()
        for e, (pos, quat) in frames:
            parent = e.tf_frame
            if parent != "world":  # the root in the frame at frame_pose
                fpos, fquat = e.drive["frame"]
                inv = _qconj(fquat)
                pos, quat = _rot(inv, np.asarray(pos) - fpos), _qmul(inv, quat)
            t = TransformStamped()
            t.header.stamp, t.header.frame_id, t.child_frame_id = self._stamp(stamp), parent, e.child
            t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = map(float, pos)
            r = t.transform.rotation
            r.x, r.y, r.z, r.w = map(float, quat)
            msg.transforms.append(t)
        self._tf_pub.publish(msg)

    @staticmethod
    def _stamp(t):
        from builtin_interfaces.msg import Time
        sec = int(math.floor(t))
        return Time(sec=sec, nanosec=int((t - sec) * 1e9))
