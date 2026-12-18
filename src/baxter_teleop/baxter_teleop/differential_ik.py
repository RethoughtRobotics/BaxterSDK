"""Differential IK utilities for Baxter teleop."""

import numpy as np
from scipy.optimize import lsq_linear


class BoundedLeastSquaresIK:
    """Differential IK as a box-constrained least-squares problem with hard joint limits.

    Solves each cycle:
        min  |W (J qdot - v)|^2 + lambda^2 |qdot|^2 + eps |qdot - qdot_posture|^2
        s.t. lo <= qdot <= hi
    with lo/hi the joint velocity limits and per-joint velocity dampers (sqrt(2 a d)) so each
    joint brakes in time before its position limit while the other joints keep sliding the hand.
    """

    def __init__(
        self,
        dt=0.01,
        damping=0.1,
        singular_threshold=0.1,
        max_joint_velocity=1.5,
        posture=None,
        posture_gain=0.0,
        rotation_weight=1.0,
        eps=1e-4,
    ):
        self.dt = float(dt)
        self.damping = float(damping)
        self.singular_threshold = float(singular_threshold)
        self.max_joint_velocity = float(max_joint_velocity)
        self.posture = None if posture is None else np.asarray(posture, dtype=np.float32)
        self.posture_gain = float(posture_gain)
        self.rotation_weight = float(rotation_weight)
        self.eps = float(eps)

    def joint_velocity(
        self,
        q,
        jacobian,
        v_ee,
        joint_velocity_limits=None,
        joint_position_limits=None,
        joint_acceleration_limits=None,
    ):
        J = np.asarray(jacobian, dtype=float)
        q_np = np.asarray(q, dtype=float)
        v = np.asarray(v_ee, dtype=float)
        n = J.shape[1]
        vmax = (
            np.full(n, self.max_joint_velocity)
            if joint_velocity_limits is None
            else np.asarray(joint_velocity_limits, dtype=float)
        )
        lo, hi = -vmax.copy(), vmax.copy()
        if joint_position_limits is not None:
            to_low = np.maximum(q_np - np.asarray(joint_position_limits[0], dtype=float), 0.0)
            to_high = np.maximum(np.asarray(joint_position_limits[1], dtype=float) - q_np, 0.0)
            if joint_acceleration_limits is None:
                brake_low, brake_high = to_low / self.dt, to_high / self.dt
            else:
                a = np.asarray(joint_acceleration_limits, dtype=float)
                brake_low, brake_high = np.sqrt(2.0 * a * to_low), np.sqrt(2.0 * a * to_high)
            lo, hi = np.maximum(lo, -brake_low), np.minimum(hi, brake_high)
        hi = np.maximum(hi, lo + 1e-9)  # lsq_linear needs lo < hi; a joint at its limit gets [0, 1e-9]

        sigma_min = float(np.linalg.svd(J, compute_uv=False)[-1])
        ratio = min(sigma_min / self.singular_threshold, 1.0)
        damping = np.sqrt(1.0 - ratio**2) * self.damping
        posture = np.zeros(n)
        if self.posture is not None and self.posture_gain > 0.0:
            posture = self.posture_gain * (self.posture - q_np)
        W = np.diag([1.0, 1.0, 1.0] + [self.rotation_weight] * 3)
        A = np.vstack([W @ J, damping * np.eye(n), np.sqrt(self.eps) * np.eye(n)])
        b = np.concatenate([W @ v, np.zeros(n), np.sqrt(self.eps) * posture])
        return lsq_linear(A, b, bounds=(lo, hi), method='bvls').x.astype(np.float32)
