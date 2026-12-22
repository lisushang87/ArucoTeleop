"""Gravity alignment ported from aruco_lite/imu_get.py (d85eaef).

Acceleration must already be expressed in the reference frame. The original
camera mode uses a +Y down optical convention. The odom mode uses -Z down.
RealSense specific force points up at rest; default accel_sign=-1.
No gyro integration, full camera/IMU extrinsic fitting, or SLAM fusion here.
"""
import numpy as np


def unit(vector):
    a = np.asarray(vector, dtype=float)
    if a.shape != (3,) or not np.all(np.isfinite(a)):
        raise ValueError("Expected a finite 3-vector")
    norm = np.linalg.norm(a)
    if norm < 1e-9:
        raise ValueError("Zero gravity vector")
    return a / norm


def align_rotation(measured_down, target_down):
    """Return a proper rotation mapping measured_down onto target_down."""
    a, b = unit(measured_down), unit(target_down)
    v = np.cross(a, b)
    c = float(np.clip(a @ b, -1., 1.))
    s = float(np.linalg.norm(v))
    if s < 1e-8:
        if c > 0:
            return np.eye(3)
        # Deterministic perpendicular axis for the antiparallel case.
        axis = unit(np.cross(a, np.eye(3)[np.argmin(np.abs(a))]))
        return 2 * np.outer(axis, axis) - np.eye(3)
    k = v / s
    K = np.array([[0., -k[2], k[1]], [k[2], 0., -k[0]], [-k[1], k[0], 0.]])
    return np.eye(3) + s * K + (1. - c) * (K @ K)


def optical_correction(measured_down):
    """Original aruco_lite optical-frame pitch-then-roll correction."""
    x, y, z = unit(measured_down)
    pitch = np.arctan2(z, y)
    roll = np.arctan2(-x, np.hypot(y, z))
    cx, sx = np.cos(-pitch), np.sin(-pitch)
    cz, sz = np.cos(-roll), np.sin(-roll)
    Rx = np.array([[1., 0., 0.], [0., cx, -sx], [0., sx, cx]])
    Rz = np.array([[cz, -sz, 0.], [sz, cz, 0.], [0., 0., 1.]])
    return Rz @ Rx


class IMUGravityAlign:
    """Low-pass acceleration-based correction; never accept invalid samples."""

    def __init__(self, alpha=0.01, target_down=(0., 1., 0.),
                 accel_sign=-1., min_norm=7., max_norm=12.5):
        if not 0 < alpha <= 1 or accel_sign not in (-1., 1.):
            raise ValueError("Invalid alpha or accel_sign")
        if not 0 < min_norm < max_norm:
            raise ValueError("Invalid gravity magnitude gate")
        self.alpha = alpha
        self.target_down = unit(target_down)
        self.accel_sign = accel_sign
        self.min_norm, self.max_norm = min_norm, max_norm
        self.accel_data = None
        self.correction_matrix = None

    def update_imu_data(self, accel):
        raw = np.asarray(accel, dtype=float)
        direction = unit(raw)
        magnitude = np.linalg.norm(raw)
        if not self.min_norm <= magnitude <= self.max_norm:
            raise ValueError("Acceleration outside gravity magnitude gate")
        raw = self.accel_sign * magnitude * direction
        candidate = raw if self.accel_data is None else (
            (1 - self.alpha) * self.accel_data + self.alpha * raw)
        correction = (optical_correction(candidate) if np.allclose(self.target_down, [0, 1, 0])
                      else align_rotation(candidate, self.target_down))
        self.accel_data, self.correction_matrix = candidate, correction
        return correction.copy()

    def correct_position(self, point):
        if self.correction_matrix is None:
            raise ValueError("IMU alignment is not initialized")
        return self.correction_matrix @ np.asarray(point)

    def correct_orientation(self, rotation):
        if self.correction_matrix is None:
            raise ValueError("IMU alignment is not initialized")
        return self.correction_matrix @ np.asarray(rotation)


def reference_to_child_quaternion(correction):
    """TF stores child orientation in parent, inverse of vector correction."""
    from scipy.spatial.transform import Rotation
    return Rotation.from_matrix(np.asarray(correction).T).as_quat()
