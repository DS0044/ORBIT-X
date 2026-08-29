"""PID Attitude Controller & Actuator Model for ORBIT-X.

Implements closed-loop quaternion PID control and a Reaction Wheel actuator model
with torque saturation and motor limits.
"""

from typing import Dict, Any, List
import numpy as np
from scipy.spatial.transform import Rotation as R


class ReactionWheelAssembly:
    """Simulated 3-axis Reaction Wheel assembly with speed & torque saturation limits."""

    def __init__(
        self,
        max_torque_nm: float = 0.02,
        max_speed_rpm: float = 6000.0,
        i_wheel: float = 1e-5,
    ):
        self.max_torque = float(max_torque_nm)
        self.max_speed = float(max_speed_rpm)
        self.i_wheel = float(i_wheel)
        self.current_speed = np.zeros(3, dtype=float)  # RPM for 3 wheels (x, y, z)

    def reset(self) -> None:
        """Reset wheel speeds to zero."""
        self.current_speed = np.zeros(3, dtype=float)

    def apply_torque(self, commanded_torque: np.ndarray, dt: float) -> np.ndarray:
        """Apply requested control torque subject to wheel torque and speed saturation limits.

        Returns actual torque applied to satellite body (-1 * wheel reaction torque).
        """
        cmd = np.array(commanded_torque, dtype=float)
        clamped_cmd = np.clip(cmd, -self.max_torque, self.max_torque)

        if dt <= 1e-12:
            return clamped_cmd

        max_rads = self.max_speed * (2.0 * np.pi / 60.0)
        curr_rads = self.current_speed * (2.0 * np.pi / 60.0)
        actual_torque = np.zeros(3, dtype=float)

        for i in range(3):
            desired_tau = clamped_cmd[i]
            # Torque T = I_wheel * alpha => d_omega = T * dt / I_wheel
            d_omega = (desired_tau / self.i_wheel) * dt
            candidate_rads = curr_rads[i] + d_omega

            if candidate_rads > max_rads:
                actual_d_omega = max(0.0, max_rads - curr_rads[i])
                actual_torque[i] = (actual_d_omega * self.i_wheel) / dt
                curr_rads[i] = max_rads
            elif candidate_rads < -max_rads:
                actual_d_omega = min(0.0, -max_rads - curr_rads[i])
                actual_torque[i] = (actual_d_omega * self.i_wheel) / dt
                curr_rads[i] = -max_rads
            else:
                actual_torque[i] = desired_tau
                curr_rads[i] = candidate_rads

        self.current_speed = curr_rads * (60.0 / (2.0 * np.pi))
        return actual_torque

    def get_state(self) -> Dict[str, Any]:
        curr_rads = self.current_speed * (2.0 * np.pi / 60.0)
        momentum_nms = self.i_wheel * curr_rads
        saturated_flags = (np.abs(self.current_speed) >= self.max_speed - 1e-3).tolist()

        return {
            "wheel_speeds_rpm": self.current_speed.tolist(),
            "wheel_momentum_nms": momentum_nms.tolist(),
            "saturated": saturated_flags,
            "is_saturated": any(saturated_flags),
        }


# Alias for backwards compatibility
ReactionWheel = ReactionWheelAssembly


class BDotController:
    """Magnetorquer-based B-dot detumble controller.

    Computes magnetic dipole command m = -k * dB_body / dt
    and resulting body torque tau = m x B_body.
    """

    def __init__(self, gain: float = 1e4, max_dipole_am2: float = 0.2):
        self.gain = float(gain)
        self.max_dipole = float(max_dipole_am2)
        self.prev_b_body: np.ndarray | None = None

    def reset(self) -> None:
        self.prev_b_body = None

    def compute_control_torque(
        self,
        b_body_ut: np.ndarray | List[float] | None,
        dt: float,
    ) -> Dict[str, Any]:
        """Compute detumble torque using rate of change of body-frame magnetic field (uT)."""
        if b_body_ut is None or dt <= 1e-12:
            return {
                "source": "BDOT_CONTROLLER",
                "commanded_torque_nm": [0.0, 0.0, 0.0],
                "applied_torque_nm": [0.0, 0.0, 0.0],
                "magnetic_dipole_am2": [0.0, 0.0, 0.0],
                "wheel_speeds_rpm": [0.0, 0.0, 0.0],
                "wheel_momentum_nms": [0.0, 0.0, 0.0],
                "saturated": [False, False, False],
                "is_saturated": False,
                "target_quaternion": [0.0, 0.0, 0.0, 1.0],
                "target_euler_deg": [0.0, 0.0, 0.0],
                "error_vector": [0.0, 0.0, 0.0],
            }

        b_curr = np.array(b_body_ut, dtype=float)

        if self.prev_b_body is None:
            self.prev_b_body = b_curr.copy()
            return {
                "source": "BDOT_CONTROLLER",
                "commanded_torque_nm": [0.0, 0.0, 0.0],
                "applied_torque_nm": [0.0, 0.0, 0.0],
                "magnetic_dipole_am2": [0.0, 0.0, 0.0],
                "wheel_speeds_rpm": [0.0, 0.0, 0.0],
                "wheel_momentum_nms": [0.0, 0.0, 0.0],
                "saturated": [False, False, False],
                "is_saturated": False,
                "target_quaternion": [0.0, 0.0, 0.0, 1.0],
                "target_euler_deg": [0.0, 0.0, 0.0],
                "error_vector": [0.0, 0.0, 0.0],
            }

        # Rate of change of B in body frame (uT / s)
        db_dt = (b_curr - self.prev_b_body) / dt
        self.prev_b_body = b_curr.copy()

        # Commanded dipole moment m = -k * db_dt (A * m^2)
        # Note: 1 uT = 1e-6 T
        dipole = -self.gain * db_dt * 1e-6
        dipole = np.clip(dipole, -self.max_dipole, self.max_dipole)

        # Torque tau = m x B (B in Tesla)
        b_tesla = b_curr * 1e-6
        torque_nm = np.cross(dipole, b_tesla)

        return {
            "source": "BDOT_CONTROLLER",
            "commanded_torque_nm": torque_nm.tolist(),
            "applied_torque_nm": torque_nm.tolist(),
            "magnetic_dipole_am2": dipole.tolist(),
            "wheel_speeds_rpm": [0.0, 0.0, 0.0],
            "wheel_momentum_nms": [0.0, 0.0, 0.0],
            "saturated": [False, False, False],
            "is_saturated": False,
            "target_quaternion": [0.0, 0.0, 0.0, 1.0],
            "target_euler_deg": [0.0, 0.0, 0.0],
            "error_vector": [0.0, 0.0, 0.0],
        }


class PIDAttitudeController:
    """Quaternion PID Controller for satellite attitude stabilization and pointing."""

    def __init__(
        self,
        kp: float = 0.05,
        ki: float = 0.001,
        kd: float = 0.1,
        max_integral: float = 0.1,
    ):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.max_integral = max_integral

        self.integral_error = np.zeros(3)
        self.target_q = np.array([0.0, 0.0, 0.0, 1.0])  # Default identity target

        self.actuator = ReactionWheelAssembly()

    def set_target_attitude(self, q_target: np.ndarray) -> None:
        """Set target attitude quaternion [x, y, z, w]."""
        norm = np.linalg.norm(q_target)
        if norm > 1e-12:
            self.target_q = np.array(q_target, dtype=float) / norm
        else:
            self.target_q = np.array([0.0, 0.0, 0.0, 1.0])

    def compute_control_torque(
        self,
        current_q: np.ndarray,
        current_omega: np.ndarray,
        dt: float,
    ) -> Dict[str, Any]:
        """Compute control torque required to align current_q with target_q.

        Error quaternion q_err = q_target * inv(current_q).
        Proportional error e_p = 2 * sign(q_err.w) * q_err.vec
        """
        # Ensure unit quaternions
        q_curr = current_q / np.linalg.norm(current_q)
        rot_target = R.from_quat(self.target_q)
        rot_curr = R.from_quat(q_curr)

        # q_err = q_target * inverse(q_curr)
        rot_err = rot_target * rot_curr.inv()
        q_err = rot_err.as_quat()  # [x, y, z, w]

        qx, qy, qz, qw = q_err
        sign_w = 1.0 if qw >= 0 else -1.0
        error_vector = 2.0 * sign_w * np.array([qx, qy, qz])

        # Integral term with anti-windup clamping
        self.integral_error += error_vector * dt
        self.integral_error = np.clip(
            self.integral_error, -self.max_integral, self.max_integral
        )

        # Derivative term: angular velocity error (assuming target omega = 0)
        derivative_error = -np.array(current_omega, dtype=float)

        # PID control law: tau_cmd = Kp*e_p + Ki*e_i + Kd*e_d
        tau_commanded = (
            self.kp * error_vector
            + self.ki * self.integral_error
            + self.kd * derivative_error
        )

        # Pass through reaction wheel actuator
        applied_torque = self.actuator.apply_torque(tau_commanded, dt)
        rw_state = self.actuator.get_state()

        rot_target = R.from_quat(self.target_q)
        target_roll, target_pitch, target_yaw = rot_target.as_euler("xyz", degrees=True)

        return {
            "source": "SIMULATION",
            "commanded_torque_nm": tau_commanded.tolist(),
            "applied_torque_nm": applied_torque.tolist(),
            "wheel_speeds_rpm": rw_state["wheel_speeds_rpm"],
            "wheel_momentum_nms": rw_state["wheel_momentum_nms"],
            "saturated": rw_state["saturated"],
            "is_saturated": rw_state["is_saturated"],
            "target_quaternion": self.target_q.tolist(),
            "target_euler_deg": [
                round(float(target_roll), 4),
                round(float(target_pitch), 4),
                round(float(target_yaw), 4),
            ],
            "error_vector": error_vector.tolist(),
        }
