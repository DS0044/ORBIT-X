"""Sensor Simulation module for ORBIT-X.

Provides abstract SensorInterface and realistic hardware sensor models:
- IMUSensor (Gyroscope + Accelerometer with noise & bias)
- MagnetometerSensor (Earth magnetic field vector in body frame + noise)
- SunSensor (Sun vector with field-of-view limits & visibility dropout)
"""

from abc import ABC, abstractmethod
import math
from typing import Dict, Any, Tuple
import numpy as np
from scipy.spatial.transform import Rotation as R


class SensorInterface(ABC):
    """Abstract base class for all simulated sensors."""

    @abstractmethod
    def read(
        self,
        true_q: np.ndarray,
        true_omega: np.ndarray,
        pos_eci: np.ndarray,
        time_sec: float,
    ) -> Dict[str, Any]:
        """Generate sensor reading from true state with noise/bias applied.

        Returns data marked with source='HARDWARE' or sensor name.
        """
        pass


class IMUSensor(SensorInterface):
    """Simulated 6-DOF IMU (3-axis Gyroscope + 3-axis Accelerometer)."""

    def __init__(
        self,
        gyro_noise_std: float = 0.001,  # rad/s noise std dev
        gyro_bias: np.ndarray | None = None,  # rad/s constant bias
        accel_noise_std: float = 0.01,  # m/s^2 noise std dev
        is_enabled: bool = True,
    ):
        self.gyro_noise_std = gyro_noise_std
        self.gyro_bias = (
            np.array(gyro_bias, dtype=float)
            if gyro_bias is not None
            else np.zeros(3)
        )
        self.accel_noise_std = accel_noise_std
        self.is_enabled = is_enabled

    def set_gyro_bias(self, bias: np.ndarray) -> None:
        """Inject runtime gyro bias."""
        self.gyro_bias = np.array(bias, dtype=float)

    def set_noise_std(self, noise_std: float) -> None:
        """Update runtime gyroscope noise standard deviation."""
        self.gyro_noise_std = float(noise_std)

    def set_enabled(self, enabled: bool) -> None:
        """Enable or disable IMU sensor."""
        self.is_enabled = bool(enabled)

    def read(
        self,
        true_q: np.ndarray,
        true_omega: np.ndarray,
        pos_eci: np.ndarray,
        time_sec: float,
    ) -> Dict[str, Any]:
        if not self.is_enabled:
            return {
                "source": "HARDWARE",
                "sensor": "IMU",
                "valid": False,
                "gyroscope_rads": [0.0, 0.0, 0.0],
                "accelerometer_ms2": [0.0, 0.0, 0.0],
            }

        # Gyroscope: true angular velocity + bias + Gaussian noise
        gyro_noise = np.random.normal(0, self.gyro_noise_std, size=3)
        gyro_reading = true_omega + self.gyro_bias + gyro_noise

        # Accelerometer: gravitational acceleration in body frame
        r_mag = np.linalg.norm(pos_eci)
        if r_mag > 1e-3:
            # Gravity acceleration vector in ECI (m/s^2)
            mu_m = 398600.4418 * 1e9  # m^3/s^2
            r_m = pos_eci * 1000.0  # meters
            g_eci = -mu_m * r_m / (np.linalg.norm(r_m) ** 3)

            # Rotate ECI acceleration into Body frame using true_q
            rot = R.from_quat(true_q)
            g_body = rot.inv().apply(g_eci)
        else:
            g_body = np.zeros(3)

        accel_noise = np.random.normal(0, self.accel_noise_std, size=3)
        accel_reading = g_body + accel_noise

        return {
            "source": "HARDWARE",
            "sensor": "IMU",
            "valid": True,
            "gyroscope_rads": gyro_reading.tolist(),
            "accelerometer_ms2": accel_reading.tolist(),
        }


class MagnetometerSensor(SensorInterface):
    """Simulated 3-axis Magnetometer using Earth Dipole Model with dropout capability."""

    def __init__(
        self,
        noise_std_ut: float = 0.5,  # microTesla noise
        is_dropped_out: bool = False,
    ):
        self.noise_std = noise_std_ut
        self.is_dropped_out = is_dropped_out

    def set_dropout(self, dropped_out: bool) -> None:
        """Inject magnetometer dropout fault."""
        self.is_dropped_out = dropped_out

    def set_noise_std(self, noise_std: float) -> None:
        """Update magnetometer noise standard deviation."""
        self.noise_std = float(noise_std)

    def read(
        self,
        true_q: np.ndarray,
        true_omega: np.ndarray,
        pos_eci: np.ndarray,
        time_sec: float,
    ) -> Dict[str, Any]:
        if self.is_dropped_out:
            return {
                "source": "HARDWARE",
                "sensor": "MAGNETOMETER",
                "valid": False,
                "magnetic_field_ut": None,
            }

        # Simple Earth Magnetic Dipole Model (B-field in ECI frame)
        # Magnetic moment vector (simplified along Z-axis)
        M_dipole = 7.8e22  # A*m^2 Earth magnetic moment
        r_m = pos_eci * 1000.0  # meters
        r_norm = np.linalg.norm(r_m)

        if r_norm < 1e-3:
            b_eci = np.array([0.0, 0.0, 50.0])  # fallback microTesla
        else:
            r_hat = r_m / r_norm
            m_hat = np.array([0.0, 0.0, 1.0])  # approx Z magnetic axis
            # B = (mu0 / 4pi / r^3) * (3(m.r_hat)r_hat - m)
            # mu0 / 4pi = 1e-7 T*m/A -> converted to microTesla (1e6)
            factor = (1e-7 * M_dipole / (r_norm**3)) * 1e6  # uT
            b_eci = factor * (3.0 * np.dot(m_hat, r_hat) * r_hat - m_hat)

        # Rotate into satellite body frame
        rot = R.from_quat(true_q)
        b_body = rot.inv().apply(b_eci)

        # Add Gaussian noise
        noise = np.random.normal(0, self.noise_std, size=3)
        b_reading = b_body + noise

        return {
            "source": "HARDWARE",
            "sensor": "MAGNETOMETER",
            "valid": True,
            "magnetic_field_ut": b_reading.tolist(),
            "reference_field_eci_ut": b_eci.tolist(),
        }


class SunSensor(SensorInterface):
    """Simulated Coarse Sun Sensor with FOV limits & eclipse / visibility dropouts."""

    def __init__(
        self,
        fov_deg: float = 60.0,  # Field of View half-angle
        noise_std: float = 0.01,  # unit vector noise std
        is_eclipsed: bool = False,
    ):
        self.fov_rad = math.radians(fov_deg)
        self.noise_std = noise_std
        self.is_eclipsed = is_eclipsed

    def set_eclipse(self, eclipsed: bool) -> None:
        """Simulate eclipse or solar blockage."""
        self.is_eclipsed = eclipsed

    def set_noise_std(self, noise_std: float) -> None:
        """Update sun sensor noise standard deviation."""
        self.noise_std = float(noise_std)

    def read(
        self,
        true_q: np.ndarray,
        true_omega: np.ndarray,
        pos_eci: np.ndarray,
        time_sec: float,
    ) -> Dict[str, Any]:
        if self.is_eclipsed:
            return {
                "source": "HARDWARE",
                "sensor": "SUN_SENSOR",
                "sun_visible": False,
                "sun_vector_body": None,
            }

        # Sun vector in ECI frame (approx static along +X for simple LEO sim)
        sun_vector_eci = np.array([1.0, 0.0, 0.0])

        # Rotate into satellite body frame (6-face CSS array covers all faces)
        rot = R.from_quat(true_q)
        sun_vector_body = rot.inv().apply(sun_vector_eci)

        # Add noise and re-normalize
        noise = np.random.normal(0, self.noise_std, size=3)
        noisy_vec = sun_vector_body + noise
        noisy_vec /= np.linalg.norm(noisy_vec)

        return {
            "source": "HARDWARE",
            "sensor": "SUN_SENSOR",
            "sun_visible": True,
            "sun_vector_body": noisy_vec.tolist(),
            "reference_sun_eci": sun_vector_eci.tolist(),
        }


class CameraSensor(SensorInterface):
    """Simulated Horizon / Horizon Camera Star Tracker sensor model."""

    def __init__(self, noise_std: float = 0.005, is_enabled: bool = True):
        self.noise_std = noise_std
        self.is_enabled = is_enabled

    def set_enabled(self, enabled: bool) -> None:
        self.is_enabled = bool(enabled)

    def set_noise_std(self, noise_std: float) -> None:
        self.noise_std = float(noise_std)

    def read(
        self,
        true_q: np.ndarray,
        true_omega: np.ndarray,
        pos_eci: np.ndarray,
        time_sec: float,
    ) -> Dict[str, Any]:
        if not self.is_enabled:
            return {
                "source": "HARDWARE",
                "sensor": "CAMERA",
                "valid": False,
                "horizon_vector_body": None,
            }

        rot = R.from_quat(true_q)
        r_mag = np.linalg.norm(pos_eci)
        nadiron_eci = -pos_eci / r_mag if r_mag > 1e-3 else np.array([0.0, 0.0, -1.0])
        nadir_body = rot.inv().apply(nadiron_eci)

        noise = np.random.normal(0, self.noise_std, size=3)
        noisy_nadir = nadir_body + noise
        noisy_nadir /= np.linalg.norm(noisy_nadir)

        return {
            "source": "HARDWARE",
            "sensor": "CAMERA",
            "valid": True,
            "horizon_vector_body": noisy_nadir.tolist(),
        }

