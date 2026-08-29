"""Disturbance Injection module for ORBIT-X.

Provides helpers for injecting environmental disturbance torques and sensor anomalies:
- Initial attitude error injection
- Gyroscope bias injection
- Magnetometer dropout injection
- Solar eclipse / sun sensor blockage injection
"""

from typing import Dict, Any
import numpy as np
from scipy.spatial.transform import Rotation as R


class DisturbanceInjector:
    """Manager for injecting disturbances into simulation components."""

    @staticmethod
    def inject_attitude_error(
        attitude_sim, roll_err_deg: float = 15.0, pitch_err_deg: float = -10.0, yaw_err_deg: float = 20.0
    ) -> None:
        """Inject an impulse orientation offset into ground-truth attitude."""
        rot_offset = R.from_euler(
            "xyz", [roll_err_deg, pitch_err_deg, yaw_err_deg], degrees=True
        )
        current_rot = R.from_quat(attitude_sim.q)
        new_rot = current_rot * rot_offset
        attitude_sim.q = new_rot.as_quat()

    @staticmethod
    def inject_gyro_bias(imu_sensor, bias_rads: np.ndarray) -> None:
        """Inject a constant bias vector into IMU gyroscope."""
        imu_sensor.set_gyro_bias(bias_rads)

    @staticmethod
    def inject_magnetometer_dropout(mag_sensor, dropout: bool = True) -> None:
        """Inject a hardware dropout into magnetometer."""
        mag_sensor.set_dropout(dropout)

    @staticmethod
    def inject_sun_sensor_eclipse(sun_sensor, eclipsed: bool = True) -> None:
        """Inject solar eclipse into sun sensor."""
        sun_sensor.set_eclipse(eclipsed)
