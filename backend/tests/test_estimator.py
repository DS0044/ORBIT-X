"""Unit tests for Attitude Estimator and Error Metrics."""

import pytest
import numpy as np
from backend.adcs.estimator import ComplementaryFilter, compute_attitude_error


def test_complementary_filter_propagation():
    filt = ComplementaryFilter(alpha=0.98)
    filt.reset([0.0, 0.0, 0.0, 1.0])

    # Pure z rotation 0.1 rad/s for 1 second
    dt = 0.1
    gyro = np.array([0.0, 0.0, 0.1])
    for _ in range(10):
        res = filt.update(dt=dt, gyro_rads=gyro)

    assert res["source"] == "ESTIMATED"
    # Yaw should increase approx 5.73 degrees
    assert 5.0 < res["yaw_deg"] < 6.5


def test_compute_attitude_error():
    q_true = np.array([0.0, 0.0, 0.0, 1.0])
    q_est = np.array([0.0, 0.0, 0.0, 1.0])

    err = compute_attitude_error(q_true, q_est)
    assert err["angular_error_deg"] == 0.0
    assert err["mae_deg"] == 0.0

    # Slight angle deviation
    # 10 degree yaw rotation quaternion
    sin5 = np.sin(np.radians(5))
    cos5 = np.cos(np.radians(5))
    q_est_yaw = np.array([0.0, 0.0, sin5, cos5])

    err_yaw = compute_attitude_error(q_true, q_est_yaw)
    assert pytest.approx(err_yaw["angular_error_deg"], abs=0.1) == 10.0
