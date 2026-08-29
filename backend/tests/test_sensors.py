"""Unit tests for sensor simulation models."""

import pytest
import numpy as np
from backend.simulation.sensors import IMUSensor, MagnetometerSensor, SunSensor


def test_imu_sensor():
    imu = IMUSensor(gyro_noise_std=0.0, gyro_bias=[0.01, -0.02, 0.0])
    q = np.array([0.0, 0.0, 0.0, 1.0])
    omega = np.array([0.1, 0.2, 0.3])
    pos_eci = np.array([6878.0, 0.0, 0.0])

    data = imu.read(q, omega, pos_eci, 0.0)

    assert data["source"] == "HARDWARE"
    assert data["sensor"] == "IMU"
    # Gyro should read true_omega + gyro_bias = [0.11, 0.18, 0.3]
    assert pytest.approx(data["gyroscope_rads"][0], abs=1e-3) == 0.11
    assert pytest.approx(data["gyroscope_rads"][1], abs=1e-3) == 0.18


def test_magnetometer_sensor():
    mag = MagnetometerSensor(noise_std_ut=0.0)
    q = np.array([0.0, 0.0, 0.0, 1.0])
    omega = np.zeros(3)
    pos_eci = np.array([6878.0, 0.0, 0.0])

    data = mag.read(q, omega, pos_eci, 0.0)

    assert data["source"] == "HARDWARE"
    assert data["valid"] is True
    assert len(data["magnetic_field_ut"]) == 3

    # Inject dropout
    mag.set_dropout(True)
    data_dropped = mag.read(q, omega, pos_eci, 0.0)
    assert data_dropped["valid"] is False
    assert data_dropped["magnetic_field_ut"] is None


def test_sun_sensor():
    sun = SunSensor(fov_deg=60.0, noise_std=0.0)
    # Target boresight (+Z axis towards sun vector [1, 0, 0])
    # Rotate 90 deg around Y axis so +Z body aligned with +X ECI
    # scipy quaternion [x, y, z, w] for 90 deg around Y: [0, sin(45 deg), 0, cos(45 deg)]
    sin45 = np.sin(np.radians(45))
    q_sun = np.array([0.0, sin45, 0.0, sin45])
    pos_eci = np.array([6878.0, 0.0, 0.0])

    data = sun.read(q_sun, np.zeros(3), pos_eci, 0.0)
    assert data["source"] == "HARDWARE"
    assert data["sun_visible"] is True

    # Test eclipse injection
    sun.set_eclipse(True)
    data_eclipsed = sun.read(q_sun, np.zeros(3), pos_eci, 0.0)
    assert data_eclipsed["sun_visible"] is False
