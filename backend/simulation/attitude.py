"""Attitude Dynamics module for ORBIT-X.

Simulates rigid-body 3D rotational dynamics and kinematics using quaternions (RK4 integration).
Computes roll, pitch, yaw strictly for telemetry display.
"""

import numpy as np
from scipy.spatial.transform import Rotation as R
from typing import Dict, Any, Tuple


class AttitudeDynamics:
    """Quaternion-based rigid-body attitude dynamics simulator for a CubeSat."""

    def __init__(
        self,
        inertia_matrix: np.ndarray | None = None,
        initial_q: np.ndarray | None = None,  # [x, y, z, w]
        initial_omega: np.ndarray | None = None,  # rad/s [wx, wy, wz]
        dt: float = 0.1,
    ):
        """Initialize attitude dynamics.

        Args:
            inertia_matrix: 3x3 Moment of Inertia matrix (kg*m^2). Default: 3U CubeSat.
            initial_q: Initial attitude quaternion [x, y, z, w]. Default: identity [0, 0, 0, 1].
            initial_omega: Initial angular velocity vector in body frame (rad/s). Default: zero.
            dt: Simulation timestep in seconds.
        """
        if inertia_matrix is None:
            # Typical 3U CubeSat: ~4kg, 10x10x30 cm
            # Ix = Iy = 1/12 * m * (0.1^2 + 0.3^2) ~ 0.0333
            # Iz = 1/12 * m * (0.1^2 + 0.1^2) ~ 0.0067
            self.I = np.diag([0.033, 0.033, 0.0067])
        else:
            self.I = np.array(inertia_matrix, dtype=float)

        self.I_inv = np.linalg.inv(self.I)

        if initial_q is None:
            self.q = np.array([0.0, 0.0, 0.0, 1.0])  # [x, y, z, w]
        else:
            self.q = self._normalize_q(np.array(initial_q, dtype=float))

        if initial_omega is None:
            self.omega = np.zeros(3, dtype=float)
        else:
            self.omega = np.array(initial_omega, dtype=float)

        self.dt = float(dt)

    def reset(
        self,
        q: np.ndarray | None = None,
        omega: np.ndarray | None = None,
    ) -> None:
        """Reset quaternion and angular velocity state."""
        if q is not None:
            self.q = self._normalize_q(np.array(q, dtype=float))
        else:
            self.q = np.array([0.0, 0.0, 0.0, 1.0])

        if omega is not None:
            self.omega = np.array(omega, dtype=float)
        else:
            self.omega = np.zeros(3, dtype=float)

    def step(
        self,
        applied_torque: np.ndarray | None = None,
        custom_dt: float | None = None,
    ) -> Dict[str, Any]:
        """Integrate rotational dynamics by dt using 4th-order Runge-Kutta (RK4).

        Args:
            applied_torque: Total torque vector in body frame (N*m).
            custom_dt: Optional timestep override.

        Returns:
            Dict containing SIMULATION ground-truth attitude state.
        """
        step_dt = custom_dt if custom_dt is not None else self.dt
        tau = applied_torque if applied_torque is not None else np.zeros(3)

        # RK4 integration for state vector [q (4), omega (3)]
        y = np.concatenate([self.q, self.omega])

        k1 = self._derivatives(y, tau)
        k2 = self._derivatives(y + 0.5 * step_dt * k1, tau)
        k3 = self._derivatives(y + 0.5 * step_dt * k2, tau)
        k4 = self._derivatives(y + step_dt * k3, tau)

        y_next = y + (step_dt / 6.0) * (k1 + 2 * k2 + 2 * k3 + k4)

        # Update and normalize quaternion
        self.q = self._normalize_q(y_next[0:4])
        self.omega = y_next[4:7]

        return self.get_state()

    def get_state(self) -> Dict[str, Any]:
        """Return current SIMULATION attitude state.

        Roll, pitch, and yaw are derived using Euler angles (zyx convention) for display only.
        """
        rot = R.from_quat(self.q)
        # scipy uses 'xyz' or 'zyx' Euler angles. Let's use 'xyz' (roll, pitch, yaw)
        roll_deg, pitch_deg, yaw_deg = rot.as_euler("xyz", degrees=True)

        return {
            "source": "SIMULATION",
            "quaternion_xyzw": self.q.tolist(),
            "angular_velocity_rads": self.omega.tolist(),
            "roll_deg": round(float(roll_deg), 4),
            "pitch_deg": round(float(pitch_deg), 4),
            "yaw_deg": round(float(yaw_deg), 4),
        }

    def _derivatives(self, y: np.ndarray, tau: np.ndarray) -> np.ndarray:
        """Compute state derivative [dq/dt, domega/dt].

        Kinematics: dq/dt = 0.5 * q * [omega, 0]
        Dynamics: domega/dt = I^-1 * (tau - omega x (I * omega))
        """
        q = self._normalize_q(y[0:4])
        omega = y[4:7]

        # Quaternion derivative dq/dt
        # scipy Rotation quaternion format is [x, y, z, w]
        qx, qy, qz, qw = q
        wx, wy, wz = omega

        # Quaternion multiplication matrix for q * [wx, wy, wz, 0]
        dq_dt = 0.5 * np.array(
            [
                qw * wx + qy * wz - qz * wy,
                qw * wy + qz * wx - qx * wz,
                qw * wz + qx * wy - qy * wx,
                -qx * wx - qy * wy - qz * wz,
            ]
        )

        # Euler dynamics: domega/dt
        gyro_torque = np.cross(omega, self.I @ omega)
        domega_dt = self.I_inv @ (tau - gyro_torque)

        return np.concatenate([dq_dt, domega_dt])

    @staticmethod
    def _normalize_q(q: np.ndarray) -> np.ndarray:
        """Normalize quaternion to unit length."""
        norm = np.linalg.norm(q)
        if norm < 1e-12:
            return np.array([0.0, 0.0, 0.0, 1.0])
        return q / norm
