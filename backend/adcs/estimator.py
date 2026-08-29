"""Attitude Estimator module for ORBIT-X.

Provides abstract EstimatorInterface and a ComplementaryFilter implementation
fusing Gyroscope rates with Magnetometer/Sun vector measurements.
Also includes error metrics computation against ground truth (TRUE - ESTIMATED).
"""

from abc import ABC, abstractmethod
import math
from typing import Dict, Any, List
import numpy as np
from scipy.spatial.transform import Rotation as R


class EstimatorInterface(ABC):
    """Abstract base class for ADCS attitude estimators."""

    @abstractmethod
    def reset(self, initial_q: np.ndarray | None = None) -> None:
        pass

    @abstractmethod
    def update(
        self,
        dt: float,
        gyro_rads: np.ndarray,
        mag_body: np.ndarray | None = None,
        mag_ref_eci: np.ndarray | None = None,
        sun_body: np.ndarray | None = None,
        sun_ref_eci: np.ndarray | None = None,
    ) -> Dict[str, Any]:
        """Update attitude estimate given sensor measurements."""
        pass


class ComplementaryFilter(EstimatorInterface):
    """Complementary Filter fusing Gyro angular rate with Vector orientation observations."""

    def __init__(self, alpha: float = 0.98):
        """Initialize filter with weighting coefficient alpha (gyro weight vs vector correction)."""
        self.alpha = alpha
        self.q_est = np.array([0.0, 0.0, 0.0, 1.0])  # [x, y, z, w]

    def reset(self, initial_q: np.ndarray | None = None) -> None:
        if initial_q is not None:
            self.q_est = self._normalize(np.array(initial_q, dtype=float))
        else:
            self.q_est = np.array([0.0, 0.0, 0.0, 1.0])

    def update(
        self,
        dt: float,
        gyro_rads: np.ndarray,
        mag_body: np.ndarray | None = None,
        mag_ref_eci: np.ndarray | None = None,
        sun_body: np.ndarray | None = None,
        sun_ref_eci: np.ndarray | None = None,
    ) -> Dict[str, Any]:
        # 1. Gyro Kinematic Integration (High-frequency step)
        w = np.array(gyro_rads, dtype=float)
        w_norm = np.linalg.norm(w)

        if w_norm > 1e-8:
            angle = w_norm * dt
            axis = w / w_norm
            dq = R.from_rotvec(axis * angle).as_quat()  # [x, y, z, w]
            q_predicted = (R.from_quat(self.q_est) * R.from_quat(dq)).as_quat()
        else:
            q_predicted = self.q_est.copy()

        q_predicted = self._normalize(q_predicted)

        # 2. Vector Measurement Correction (Low-frequency step)
        q_corrected = q_predicted

        # Collect valid vector observation pairs (measured_body, reference_eci)
        vec_pairs = []
        if mag_body is not None and mag_ref_eci is not None:
            if np.linalg.norm(mag_body) > 1e-5 and np.linalg.norm(mag_ref_eci) > 1e-5:
                vec_pairs.append((np.array(mag_body, dtype=float), np.array(mag_ref_eci, dtype=float)))

        if sun_body is not None and sun_ref_eci is not None:
            if np.linalg.norm(sun_body) > 1e-5 and np.linalg.norm(sun_ref_eci) > 1e-5:
                vec_pairs.append((np.array(sun_body, dtype=float), np.array(sun_ref_eci, dtype=float)))

        for v_meas, v_ref in vec_pairs:
            v_meas = v_meas / np.linalg.norm(v_meas)
            v_ref = v_ref / np.linalg.norm(v_ref)

            # Rotate reference into predicted body frame
            rot_pred = R.from_quat(q_corrected)
            v_pred_body = rot_pred.inv().apply(v_ref)

            # Correction rotation axis & angle between predicted and measured vector
            correction_axis = np.cross(v_pred_body, v_meas)
            sin_angle = np.linalg.norm(correction_axis)
            cos_angle = np.dot(v_pred_body, v_meas)

            if sin_angle > 1e-6:
                correction_axis /= sin_angle
                correction_angle = math.atan2(sin_angle, cos_angle)
                # Adaptive innovation gain: scale up vector correction weight when residual error is large
                base_weight = 1.0 - self.alpha
                adaptive_weight = max(base_weight, min(0.35, correction_angle * 0.4))
                blended_angle = adaptive_weight * correction_angle
                # Rotate v_pred_body towards v_meas in body frame (-correction_axis)
                q_blend = R.from_rotvec(-correction_axis * blended_angle).as_quat()
                q_corrected = (R.from_quat(q_corrected) * R.from_quat(q_blend)).as_quat()

        self.q_est = self._normalize(q_corrected)
        rot_est = R.from_quat(self.q_est)
        roll, pitch, yaw = rot_est.as_euler("xyz", degrees=True)

        return {
            "source": "ESTIMATED",
            "quaternion_xyzw": self.q_est.tolist(),
            "roll_deg": round(float(roll), 4),
            "pitch_deg": round(float(pitch), 4),
            "yaw_deg": round(float(yaw), 4),
        }

    @staticmethod
    def _normalize(q: np.ndarray) -> np.ndarray:
        norm = np.linalg.norm(q)
        if norm < 1e-12:
            return np.array([0.0, 0.0, 0.0, 1.0])
        return q / norm



class ExtendedKalmanFilterEstimator(EstimatorInterface):
    """Multiplicative Extended Kalman Filter (MEKF) fusing Gyro angular rates and Vector measurements.

    Estimates 6D state: [delta_theta (3D error angles), gyro_bias (3D)].
    Tracks 6x6 error covariance matrix P.
    """

    def __init__(
        self,
        q_noise_std: float = 1e-3,
        gyro_bias_noise_std: float = 1e-5,
        mag_meas_std: float = 0.05,
        sun_meas_std: float = 0.02,
    ):
        self.q_noise = q_noise_std
        self.bias_noise = gyro_bias_noise_std
        self.mag_std = mag_meas_std
        self.sun_std = sun_meas_std

        self.q_est = np.array([0.0, 0.0, 0.0, 1.0])  # [x, y, z, w]
        self.gyro_bias = np.zeros(3, dtype=float)
        self.P = np.diag([1e-2, 1e-2, 1e-2, 1e-4, 1e-4, 1e-4])

    def reset(self, initial_q: np.ndarray | None = None) -> None:
        if initial_q is not None:
            self.q_est = self._normalize(np.array(initial_q, dtype=float))
        else:
            self.q_est = np.array([0.0, 0.0, 0.0, 1.0])
        self.gyro_bias = np.zeros(3, dtype=float)
        self.P = np.diag([1e-2, 1e-2, 1e-2, 1e-4, 1e-4, 1e-4])

    def update(
        self,
        dt: float,
        gyro_rads: np.ndarray,
        mag_body: np.ndarray | None = None,
        mag_ref_eci: np.ndarray | None = None,
        sun_body: np.ndarray | None = None,
        sun_ref_eci: np.ndarray | None = None,
    ) -> Dict[str, Any]:
        if dt > 1e-12:
            # 1. Prediction step
            w_meas = np.array(gyro_rads, dtype=float)
            w_corrected = w_meas - self.gyro_bias
            w_norm = np.linalg.norm(w_corrected)

            if w_norm > 1e-8:
                angle = w_norm * dt
                axis = w_corrected / w_norm
                dq = R.from_rotvec(axis * angle).as_quat()
                self.q_est = self._normalize((R.from_quat(self.q_est) * R.from_quat(dq)).as_quat())

            # State transition matrix F for error state [delta_theta, delta_bias]
            wx, wy, wz = w_corrected
            skew_w = np.array([
                [0.0, -wz, wy],
                [wz, 0.0, -wx],
                [-wy, wx, 0.0]
            ])
            F = np.eye(6)
            F[0:3, 0:3] = np.eye(3) - skew_w * dt
            F[0:3, 3:6] = -np.eye(3) * dt

            # Process noise Q
            Q = np.eye(6)
            Q[0:3, 0:3] *= (self.q_noise ** 2) * dt
            Q[3:6, 3:6] *= (self.bias_noise ** 2) * dt

            self.P = F @ self.P @ F.T + Q

            # 2. Measurement update step
            vec_pairs = []
            if mag_body is not None and mag_ref_eci is not None:
                if np.linalg.norm(mag_body) > 1e-5 and np.linalg.norm(mag_ref_eci) > 1e-5:
                    vec_pairs.append((
                        np.array(mag_body, dtype=float),
                        np.array(mag_ref_eci, dtype=float),
                        self.mag_std
                    ))

            if sun_body is not None and sun_ref_eci is not None:
                if np.linalg.norm(sun_body) > 1e-5 and np.linalg.norm(sun_ref_eci) > 1e-5:
                    vec_pairs.append((
                        np.array(sun_body, dtype=float),
                        np.array(sun_ref_eci, dtype=float),
                        self.sun_std
                    ))

            for v_meas, v_ref, std_dev in vec_pairs:
                v_m = v_meas / np.linalg.norm(v_meas)
                v_r = v_ref / np.linalg.norm(v_ref)

                rot_pred = R.from_quat(self.q_est)
                v_pred_b = rot_pred.inv().apply(v_r)

                # Innovation residual
                y_res = v_m - v_pred_b

                # Measurement matrix H = [skew(v_pred_b), zeros(3,3)]
                vx, vy, vz = v_pred_b
                skew_v = np.array([
                    [0.0, -vz, vy],
                    [vz, 0.0, -vx],
                    [-vy, vx, 0.0]
                ])
                H = np.zeros((3, 6))
                H[0:3, 0:3] = skew_v

                R_mat = (std_dev ** 2) * np.eye(3)
                S_mat = H @ self.P @ H.T + R_mat
                K_gain = self.P @ H.T @ np.linalg.inv(S_mat)

                dx = K_gain @ y_res
                d_theta = dx[0:3]
                d_bias = dx[3:6]

                # Update attitude quaternion
                rot_corr = R.from_rotvec(d_theta)
                self.q_est = self._normalize((R.from_quat(self.q_est) * rot_corr).as_quat())

                # Update gyro bias
                self.gyro_bias += d_bias

                # Joseph form covariance update
                I_KH = np.eye(6) - K_gain @ H
                self.P = I_KH @ self.P @ I_KH.T + K_gain @ R_mat @ K_gain.T

        rot_est = R.from_quat(self.q_est)
        roll, pitch, yaw = rot_est.as_euler("xyz", degrees=True)

        return {
            "source": "ESTIMATED_EKF",
            "quaternion_xyzw": self.q_est.tolist(),
            "gyro_bias_rads": self.gyro_bias.tolist(),
            "roll_deg": round(float(roll), 4),
            "pitch_deg": round(float(pitch), 4),
            "yaw_deg": round(float(yaw), 4),
            "covariance_diag": np.diag(self.P).tolist(),
        }

    @staticmethod
    def _normalize(q: np.ndarray) -> np.ndarray:
        norm = np.linalg.norm(q)
        if norm < 1e-12:
            return np.array([0.0, 0.0, 0.0, 1.0])
        return q / norm


def compute_attitude_error(
    true_q: np.ndarray, est_q: np.ndarray
) -> Dict[str, float]:
    """Compute error between ground-truth quaternion and estimated quaternion.

    Handles quaternion double-cover (q and -q equivalence).

    Returns:
        angular_error_deg: Smallest geodesic angle between orientation frames (deg).
        quaternion_diff: [dx, dy, dz, dw] element-wise difference.
        mae_deg: Mean absolute element-wise angle error approximation.
    """
    q_t = true_q / np.linalg.norm(true_q)
    q_e = est_q / np.linalg.norm(est_q)

    # Quaternion double-cover: |q_t . q_e| treats q and -q as identical physical rotations
    dot = abs(np.dot(q_t, q_e))
    dot = np.clip(dot, -1.0, 1.0)

    # Angular difference theta = 2 * acos(|q1 . q2|)
    angular_error_rad = 2.0 * math.acos(dot)
    angular_error_deg = math.degrees(angular_error_rad)

    # Roll, pitch, yaw differences
    r_t, p_t, y_t = R.from_quat(q_t).as_euler("xyz", degrees=True)
    r_e, p_e, y_e = R.from_quat(q_e).as_euler("xyz", degrees=True)

    diff = np.array([r_t - r_e, p_t - p_e, y_t - y_e])
    # Wrap angle differences to [-180, 180] before taking absolute value
    wrapped_diff = np.mod(diff + 180.0, 360.0) - 180.0
    errors = np.abs(wrapped_diff)

    mae_deg = float(np.mean(errors))
    rmse_deg = float(np.sqrt(np.mean(errors**2)))

    return {
        "angular_error_deg": round(angular_error_deg, 4),
        "roll_error_deg": round(float(errors[0]), 4),
        "pitch_error_deg": round(float(errors[1]), 4),
        "yaw_error_deg": round(float(errors[2]), 4),
        "mae_deg": round(mae_deg, 4),
        "rmse_deg": round(rmse_deg, 4),
    }

