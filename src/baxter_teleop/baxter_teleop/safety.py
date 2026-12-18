"""Validation policy and Pinocchio collision guards for teleop command streams."""

import threading
from pathlib import Path

import numpy as np
import pinocchio as pin


class CommandValidator:
    """Stateful guard that validates modality deltas before IK is applied."""

    def __init__(
        self,
        dt,
        max_linear_velocity,
        max_angular_velocity,
        max_linear_delta,
        max_angular_delta,
        max_delta_jump,
    ):
        self.dt = float(dt)
        self.max_linear_velocity = float(max_linear_velocity)
        self.max_angular_velocity = float(max_angular_velocity)
        self.max_linear_delta = float(max_linear_delta)
        self.max_angular_delta = float(max_angular_delta)
        self.max_delta_jump = float(max_delta_jump)
        self._last_accepted_delta = np.zeros(6, dtype=np.float32)

    def validate(self, delta, logger=None):
        """Return True when delta is safe to apply, otherwise False."""
        linear_norm = float(np.linalg.norm(delta[:3]))
        angular_norm = float(np.linalg.norm(delta[3:]))

        if linear_norm > self.max_linear_delta:
            self._warn(
                logger,
                f'Rejected delta: linear magnitude {linear_norm:.6f} exceeds {self.max_linear_delta:.6f}',
            )
            return False

        if angular_norm > self.max_angular_delta:
            self._warn(
                logger,
                f'Rejected delta: angular magnitude {angular_norm:.6f} exceeds {self.max_angular_delta:.6f}',
            )
            return False

        linear_velocity = linear_norm / self.dt
        angular_velocity = angular_norm / self.dt

        if linear_velocity > self.max_linear_velocity:
            self._warn(
                logger,
                f'Rejected delta: linear velocity {linear_velocity:.6f} exceeds {self.max_linear_velocity:.6f}',
            )
            return False

        if angular_velocity > self.max_angular_velocity:
            self._warn(
                logger,
                f'Rejected delta: angular velocity {angular_velocity:.6f} exceeds {self.max_angular_velocity:.6f}',
            )
            return False

        jump = float(np.linalg.norm(delta - self._last_accepted_delta))
        if jump > self.max_delta_jump:
            self._warn(logger, f'Rejected delta: jump {jump:.6f} exceeds {self.max_delta_jump:.6f}')
            return False

        return True

    def mark_accepted(self, delta):
        """Update internal continuity state after a command is accepted."""
        self._last_accepted_delta = np.asarray(delta, dtype=np.float32)

    @staticmethod
    def _warn(logger, msg):
        if logger is not None:
            logger.warn(msg)


class HeadKeepOut:
    """A sphere around Baxter's head and screen that the arm's elbow, wrist and TCP must not enter.

    Baxter's own collision avoidance acts only in its position mode; raw position and torque commands bypass it,
    so a played plan needs its own. Head (0.06, 0, 0.686) and screen (0.183, 0, 0.686) are the URDF's frames in
    the base frame (baxter_description); the centre lies between them and the radius covers the screen's
    corners with a link's thickness to spare. allows() lets a step leave or skirt the sphere, never go deeper.
    """

    CENTER = (0.12, 0.0, 0.69)  # m, base frame
    RADIUS = 0.25  # m

    def __init__(self, kinematics, center=CENTER, radius=RADIUS):
        self.kinematics, self.center, self.radius = kinematics, np.asarray(center, dtype=float), float(radius)

    def clearance(self, q):
        """The least distance (m) of the elbow, wrist or TCP outside the sphere at joints q; negative inside."""
        return float(np.min(np.linalg.norm(self.kinematics.points(q) - self.center, axis=1))) - self.radius

    def allows(self, q_from, q_to):
        """Whether a step from q_from to q_to may be commanded: it ends outside, or goes no deeper in."""
        after = self.clearance(q_to)
        return after >= 0.0 or q_from is None or after >= self.clearance(q_from)


def _resolve_baxter_paths():
    """Return (description_share_parent, srdf_path) from resolve_baxter_urdf / ament_index / source tree."""
    from ament_index_python.packages import get_package_share_directory

    from .kinematics import resolve_baxter_urdf

    desc_parent = str(Path(resolve_baxter_urdf()).resolve().parents[2])
    try:
        srdf_path = Path(get_package_share_directory('baxter_moveit_config')) / 'config' / 'baxter.srdf'
        if srdf_path.exists():
            return [desc_parent], str(srdf_path)
    except Exception:
        pass
    srdf_fallback = Path(desc_parent) / 'baxter_moveit_config' / 'config' / 'baxter.srdf'
    if srdf_fallback.exists():
        return [desc_parent], str(srdf_fallback)
    raise RuntimeError('Could not locate baxter_moveit_config/config/baxter.srdf')


class RobotCollisionGuard:
    """URDF + SRDF collision guard for raw teleop: blocks head, torso, and arm collisions.

    Reuses Baxter's official URDF collision geometry and MoveIt SRDF disabled pairs via Pinocchio,
    filtering out opposite-arm `w2`-down pairs (wrist, hand, and gripper against each other) so hands
    can work closely for bimanual grasps while keeping each gripper collided against the head, screen,
    torso, and the opposite arm's upper/forearm links.
    """

    def __init__(self, arm, margin=0.08, stop_margin=0.035, self_collision=True, exempt_grippers=True):
        from .kinematics import load_baxter_urdf_xml
        from .settings import joint_names

        if arm not in ('left', 'right'):
            raise ValueError(f"arm must be 'left' or 'right', got {arm}")
        self.arm = arm
        self._margin = float(margin)
        self._stop_margin = min(float(stop_margin), self._margin)
        other = 'right' if arm == 'left' else 'left'
        xml = load_baxter_urdf_xml()
        pkg_dirs, srdf_path = _resolve_baxter_paths()
        self._model = pin.buildModelFromXML(xml)
        self._geom = pin.buildGeomFromUrdfString(self._model, xml, pin.GeometryType.COLLISION, package_dirs=pkg_dirs)
        self._geom.addAllCollisionPairs()
        pin.removeCollisionPairs(self._model, self._geom, srdf_path)

        def is_arm(obj_name, side):
            prefix = 'l_' if side == 'left' else 'r_'
            return obj_name.startswith(side + '_') or obj_name.startswith(prefix + 'gripper')

        def is_w2_down(obj_name):
            return 'gripper' in obj_name or '_wrist' in obj_name or '_hand' in obj_name

        kept = []
        for cp in list(self._geom.collisionPairs):
            n1 = self._geom.geometryObjects[cp.first].name
            n2 = self._geom.geometryObjects[cp.second].name
            if not (is_arm(n1, arm) or is_arm(n2, arm)):
                continue
            other_involved = is_arm(n1, other) or is_arm(n2, other)
            if other_involved and not self_collision:
                continue
            if is_w2_down(n1) and is_w2_down(n2):
                if not other_involved or exempt_grippers:
                    continue
            kept.append(cp)

        self._geom.removeAllCollisionPairs()
        for cp in kept:
            self._geom.addCollisionPair(cp)
        self._data = self._model.createData()
        self._gdata = self._geom.createData()
        for req in self._gdata.collisionRequests:
            req.security_margin = float(margin)

        self._arm_iq = np.array([self._model.joints[self._model.getJointId(n)].idx_q for n in joint_names(arm)])
        self._other_iq = np.array([self._model.joints[self._model.getJointId(n)].idx_q for n in joint_names(other)])
        self._q = pin.neutral(self._model)
        self._other_lock = threading.Lock()
        try:
            import baxter_interface

            self._other_q = np.array(baxter_interface.settings.UNTUCK_POSITIONS[other], dtype=float)
        except Exception:
            self._other_q = np.zeros(len(self._other_iq), dtype=float)

    def set_other_arm(self, q_other):
        """Update the opposite arm's 7 joint angles (rad) from live joint states."""
        arr = np.asarray(q_other, dtype=float)
        if arr.shape != (len(self._other_iq),):
            raise ValueError(f'expected {len(self._other_iq)} joint angles, got {arr.shape}')
        with self._other_lock:
            self._other_q = arr.copy()

    def _full_q(self, q_arm):
        q = self._q.copy()
        q[self._arm_iq] = np.asarray(q_arm, dtype=float)
        with self._other_lock:
            q[self._other_iq] = self._other_q
        return q

    def _active_pairs(self, qf):
        """Return active `(min_distance, pair_index)` tuples within `margin`, sorted worst-first."""
        pin.updateGeometryPlacements(self._model, self._data, self._geom, self._gdata, qf)
        pin.computeCollisions(self._geom, self._gdata, False)
        cols = [i for i, r in enumerate(self._gdata.collisionResults) if r.isCollision()]
        if not cols:
            return []
        return sorted(
            ((float(pin.computeDistance(self._geom, self._gdata, i).min_distance), i) for i in cols),
            key=lambda item: item[0],
        )

    def _pair_min_distance(self, qf, pair_indices):
        pin.updateGeometryPlacements(self._model, self._data, self._geom, self._gdata, qf)
        return float(min(pin.computeDistance(self._geom, self._gdata, i).min_distance for i in pair_indices))

    def _pair_gradient(self, qf, idx, eps=1e-4):
        """Return `(d0, unit_normal)` in active-arm coordinates for collision pair `idx`."""
        pin.updateGeometryPlacements(self._model, self._data, self._geom, self._gdata, qf)
        d0 = float(pin.computeDistance(self._geom, self._gdata, idx).min_distance)
        grad = np.zeros(len(self._arm_iq), dtype=float)
        for j, iq in enumerate(self._arm_iq):
            q_eps = qf.copy()
            q_eps[iq] += eps
            pin.updateGeometryPlacements(self._model, self._data, self._geom, self._gdata, q_eps)
            grad[j] = (float(pin.computeDistance(self._geom, self._gdata, idx).min_distance) - d0) / eps
        norm = float(np.linalg.norm(grad))
        return d0, (grad / norm if norm > 1e-6 else None)

    def is_clear(self, q_arm):
        """Return True when `q_arm` has no active collision within `margin`."""
        return not pin.computeCollisions(self._model, self._data, self._geom, self._gdata, self._full_q(q_arm), True)

    def min_distance(self, q_arm):
        """Minimum signed distance (m) across all guarded pairs at `q_arm`."""
        qf = self._full_q(q_arm)
        active = self._active_pairs(qf)
        if active:
            return active[0][0]
        pin.computeDistances(self._model, self._data, self._geom, self._gdata, qf)
        if not self._gdata.distanceResults:
            return np.inf
        return float(min(r.min_distance for r in self._gdata.distanceResults))

    def allows(self, q_from, q_to):
        """Allow `q_to` when outside `stop_margin`, or when inside it and not moving deeper."""
        qf_to = self._full_q(q_to)
        active_to = [(d, i) for d, i in self._active_pairs(qf_to) if d < self._stop_margin]
        if not active_to:
            return True
        if q_from is None:
            return False
        qf_from = self._full_q(q_from)
        d_from = self._pair_min_distance(qf_from, [i for _, i in active_to])
        return active_to[0][0] >= d_from - 1e-4

    def project(self, q, qdot, dt):
        """Apply a velocity damper inside `margin` down to a hard stop at `stop_margin`.

        Returns `(qdot_safe, pair_label)` where `pair_label` is None when unclipped.
        """
        q = np.asarray(q, dtype=float)
        qdot = np.asarray(qdot, dtype=float)
        q_next = q + qdot * dt
        if self.is_clear(q) and self.is_clear(q_next):
            return qdot, None
        qf = self._full_q(q)
        active = self._active_pairs(qf)
        if not active:
            active = self._active_pairs(self._full_q(q_next))
        if not active:
            return qdot, None

        cp = self._geom.collisionPairs[active[0][1]]
        pair_name = f'{self._geom.geometryObjects[cp.first].name} and {self._geom.geometryObjects[cp.second].name}'
        out = qdot.copy()
        clipped = False
        normals = []
        damper_span = max(self._margin - self._stop_margin, 1e-3)
        for d_cur, idx in active[:4]:
            d0, n = self._pair_gradient(qf, idx)
            if n is None:
                continue
            normals.append((idx, d0, n))
            dot = float(np.dot(n, out))
            if d_cur <= self._stop_margin:
                # Hard stop at stop_margin; gently push outward if penetrated past it.
                min_out = max(0.0, min(0.35, 6.0 * (self._stop_margin - d_cur)))
            else:
                # Smooth velocity damper: allow inward speed proportional to remaining clearance.
                max_in = 1.5 * ((d_cur - self._stop_margin) / damper_span)
                min_out = -max_in
            if dot < min_out:
                out = out + (min_out - dot) * n
                clipped = True

        # Compensate finite-step curvature so projected tangent slides stay accepted by allows().
        if dt > 0.0 and normals:
            qf_out = self._full_q(q + out * dt)
            for idx, d0, n in normals:
                if d0 > self._stop_margin:
                    continue
                target_d = min(d0 - 5e-5, self._stop_margin + 2e-5)
                d_after = self._pair_min_distance(qf_out, (idx,))
                if d_after < target_d:
                    out = out + min(0.35, (target_d - d_after) / dt) * n
                    clipped = True

        return out.astype(qdot.dtype), (pair_name if clipped else None)

    WALL_TORQUE_LIMIT = np.array([15.0, 15.0, 12.0, 12.0, 5.0, 5.0, 3.0])

    def repulsive_torque(self, q, qd, stiffness=180.0, damping=8.0, limit=WALL_TORQUE_LIMIT):
        """Return `(tau, pair_label)` for a passive haptic collision wall in joint space."""
        q = np.asarray(q, dtype=float)
        qd = np.asarray(qd, dtype=float)
        if self.is_clear(q):
            return np.zeros(len(self._arm_iq), dtype=float), None
        qf = self._full_q(q)
        active = self._active_pairs(qf)
        if not active:
            return np.zeros(len(self._arm_iq), dtype=float), None

        cp = self._geom.collisionPairs[active[0][1]]
        pair_name = f'{self._geom.geometryObjects[cp.first].name} and {self._geom.geometryObjects[cp.second].name}'
        tau = np.zeros(len(self._arm_iq), dtype=float)
        for _, idx in active[:4]:
            d0, n = self._pair_gradient(qf, idx)
            if n is None or d0 >= self._margin:
                continue
            pen = self._margin - d0
            v_in = max(0.0, -float(np.dot(n, qd)))
            tau += (stiffness * pen + damping * v_in) * n
        if not np.any(tau):
            return tau, None
        return np.clip(tau, -limit, limit), pair_name
