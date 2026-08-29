"""Regression test locking in quaternion double-cover equivalence (q and -q)."""

import math
import numpy as np
from scipy.spatial.transform import Rotation as R
from backend.adcs.estimator import compute_attitude_error


def test_quaternion_double_cover_identity():
    # Identity quaternion [0, 0, 0, 1] vs negated identity [0, 0, 0, -1]
    q1 = np.array([0.0, 0.0, 0.0, 1.0])
    q2 = np.array([0.0, 0.0, 0.0, -1.0])

    err = compute_attitude_error(q1, q2)
    assert abs(err["angular_error_deg"]) < 1e-4, f"Double cover failed for identity! Angular error: {err['angular_error_deg']}°"
    assert abs(err["mae_deg"]) < 1e-4, f"Double cover MAE failed! MAE: {err['mae_deg']}°"


def test_quaternion_double_cover_arbitrary_rotations():
    # Arbitrary 3D orientation quaternion
    rot = R.from_euler("xyz", [45.0, -30.0, 60.0], degrees=True)
    q1 = rot.as_quat()
    q2 = -q1  # Negated quaternion (exact same physical orientation)

    err = compute_attitude_error(q1, q2)
    assert abs(err["angular_error_deg"]) < 1e-4, f"Double cover failed for arbitrary rot! Angular error: {err['angular_error_deg']}°"
    assert abs(err["mae_deg"]) < 1e-4, f"Double cover MAE failed! MAE: {err['mae_deg']}°"
