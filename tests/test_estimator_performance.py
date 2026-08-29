"""Automated tests for EKF and Complementary estimator performance under noisy sensors."""

import pytest
import numpy as np
from scipy.spatial.transform import Rotation as R
from backend.adcs.estimator import ComplementaryFilter, ExtendedKalmanFilterEstimator, compute_attitude_error


def test_estimators_bounded_error():
    comp_filter = ComplementaryFilter()
    ekf_filter = ExtendedKalmanFilterEstimator()

    # Ground truth attitude constant or slowly rotating
    true_q = np.array([0.0, 0.0, 0.0, 1.0])
    mag_ref = np.array([20.0, 0.0, 40.0])  # uT ECI
    sun_ref = np.array([1.0, 0.0, 0.0])   # ECI unit vector

    dt = 0.1
    np.random.seed(42)

    for _ in range(200):
        # Generate synthetic noisy measurements in body frame (body = ECI frame for identity q)
        gyro_noise = np.random.normal(0.0, 0.001, size=3)
        mag_noise = np.random.normal(0.0, 0.5, size=3)
        sun_noise = np.random.normal(0.0, 0.01, size=3)

        gyro_meas = gyro_noise
        mag_meas = mag_ref + mag_noise
        sun_meas = sun_ref + sun_noise

        comp_state = comp_filter.update(dt, gyro_meas, mag_meas, mag_ref, sun_meas, sun_ref)
        ekf_state = ekf_filter.update(dt, gyro_meas, mag_meas, mag_ref, sun_meas, sun_ref)

    comp_err = compute_attitude_error(true_q, np.array(comp_state["quaternion_xyzw"]))
    ekf_err = compute_attitude_error(true_q, np.array(ekf_state["quaternion_xyzw"]))

    assert comp_err["angular_error_deg"] < 5.0, f"Complementary filter diverged: {comp_err['angular_error_deg']} deg"
    assert ekf_err["angular_error_deg"] < 5.0, f"EKF filter diverged: {ekf_err['angular_error_deg']} deg"
