"""Robot teleport for the host runner: /isaac_sim/set_robot_state (simulation_interfaces/SetEntityState).

sim_control's /set_entity_state on a robot entity (/<name>) only rewrites the Xform prim: physics moves the
articulation's links inside it without updating it, so after driving the base lands at target minus the distance
driven since spawn, and after a turn the mismatch makes PhysX diverge (paused or not). This moves the articulation
root body through the PhysX tensor API instead and zeroes root and joint velocities.
Request: entity = the robot's top prim (/sobit_home) or any prim below it; state.pose = the pose of the link named
by REF_LINK (base_footprint) in the world frame. Joint positions are left to the caller's controllers.
"""
import math

import numpy as np

REF_LINK = "base_footprint"


def _qmul(a, b):  # quaternions as (x, y, z, w)
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return np.array([aw * bx + ax * bw + ay * bz - az * by, aw * by - ax * bz + ay * bw + az * bx,
                     aw * bz + ax * by - ay * bx + az * bw, aw * bw - ax * bx - ay * by - az * bz])


def _qconj(q):
    return np.array([-q[0], -q[1], -q[2], q[3]])


def _rot(q, v):
    return _qmul(_qmul(q, np.array([*v, 0.0])), _qconj(q))[:3]


def _compose(p1, q1, p2, q2):  # (p1, q1) * (p2, q2)
    return p1 + _rot(q1, p2), _qmul(q1, q2)


def _inverse(p, q):
    qi = _qconj(q)
    return -_rot(qi, p), qi


class RobotTeleport:
    """Owns a numpy simulation view; rebuilt whenever the timeline restarts (views die on stop)."""

    def __init__(self, node, stage_fn):
        from simulation_interfaces.srv import SetEntityState
        self._stage_fn = stage_fn
        self._sim_view = None
        self._views = {}
        self._offsets = {}
        self._log = node.get_logger()
        self._srv = node.create_service(SetEntityState, "/isaac_sim/set_robot_state", self._on_set)

    def _root_path(self, entity):
        """Path of the ArticulationRootAPI prim at or below the entity's top-level prim."""
        from pxr import Usd, UsdPhysics
        stage = self._stage_fn()
        top = "/" + entity.strip("/").split("/")[0]
        prim = stage.GetPrimAtPath(top)
        if not prim or not prim.IsValid():
            return None
        for p in Usd.PrimRange(prim):
            if p.HasAPI(UsdPhysics.ArticulationRootAPI):
                return str(p.GetPath())
        return None

    def _view(self, root):
        import omni.physics.tensors as tensors
        import omni.usd
        if self._sim_view is None or not self._sim_view.is_valid:
            # As isaacsim.core.simulation_manager: explicit stage id, subspace root "/".
            stage_id = omni.usd.get_context().get_stage_id()
            self._sim_view, self._views = tensors.create_simulation_view("numpy", stage_id=stage_id), {}
            self._sim_view.set_subspace_roots("/")
        if root not in self._views:
            self._views[root] = self._sim_view.create_articulation_view(root)
        return self._views[root]

    def note_spawn(self, prim):
        """Record REF_LINK -> root body for a robot just spawned, before physics moves it."""
        from pxr import Usd, UsdPhysics
        for p in Usd.PrimRange(prim):
            if p.HasAPI(UsdPhysics.ArticulationRootAPI):
                self._offsets.pop(str(p.GetPath()), None)
                self._offset(str(p.GetPath()))
                return

    def _offset(self, root):
        """REF_LINK -> root body transform, read from USD when the robot spawns (see note_spawn).

        base_footprint is a plain Xform above the root body (sobit_home: .../base_footprint/base_link/
        plate_middle_link), so it is not among the articulation's links. PhysX writes the root body's pose
        back into its USD transform, so a read after the robot moved is off by the drive (16.97 cm seen)."""
        if root in self._offsets:
            return self._offsets[root]
        self._log.warning(f"{root}: offset read after spawn; correct only if the robot has not moved yet")
        from pxr import Usd, UsdGeom
        stage = self._stage_fn()
        prim = stage.GetPrimAtPath(root)
        ref = prim
        while ref and ref.IsValid() and ref.GetName() != REF_LINK:
            ref = ref.GetParent()
        if not ref or not ref.IsValid():
            return None
        cache = UsdGeom.XformCache(Usd.TimeCode.Default())
        m, _ = cache.ComputeRelativeTransform(prim, ref)  # root in REF_LINK's frame
        t, r = m.ExtractTranslation(), m.ExtractRotationQuat()
        im = r.GetImaginary()
        off = (np.array([t[0], t[1], t[2]]), np.array([im[0], im[1], im[2], r.GetReal()]))
        self._offsets[root] = off
        self._log.info(f"{REF_LINK} -> {root}: t {off[0].round(4).tolist()} q {off[1].round(4).tolist()}")
        return off

    def teleport(self, entity, pos, quat):
        """Move the robot so REF_LINK sits at (pos, quat xyzw); returns an error string or ''."""
        import omni.timeline
        if not omni.timeline.get_timeline_interface().is_playing():
            return "simulation is not playing"
        root = self._root_path(entity)
        if root is None:
            return f"no articulation root under {entity!r}"
        view = self._view(root)
        if view is None or view.count != 1:
            return f"articulation view for {root} not usable"
        off = self._offset(root)
        if off is None:
            return f"no {REF_LINK} prim above or at {root}"
        p, q = _compose(np.asarray(pos, float), np.asarray(quat, float), *off)
        q = q / np.linalg.norm(q)
        idx = np.array([0], dtype=np.int32)
        view.set_root_transforms(np.array([[*p, *q]], dtype=np.float32), idx)
        view.set_root_velocities(np.zeros((1, 6), dtype=np.float32), idx)
        view.set_dof_velocities(np.zeros((1, view.max_dofs), dtype=np.float32), idx)
        return ""

    def _on_set(self, req, res):
        from simulation_interfaces.msg import Result
        o, p = req.state.pose.orientation, req.state.pose.position
        quat = (o.x, o.y, o.z, o.w) if any((o.x, o.y, o.z, o.w)) else (0.0, 0.0, 0.0, 1.0)
        try:
            err = self.teleport(req.entity, (p.x, p.y, p.z), quat)
        except Exception as e:  # keep the runner alive; the caller logs the message
            err = f"{type(e).__name__}: {e}"
        res.result.result = Result.RESULT_OPERATION_FAILED if err else Result.RESULT_OK
        res.result.error_message = err
        yaw = math.degrees(2 * math.atan2(quat[2], quat[3]))
        self._log.info(f"set_robot_state {req.entity} -> ({p.x:.3f}, {p.y:.3f}, yaw {yaw:.1f}): {err or 'ok'}")
        return res
