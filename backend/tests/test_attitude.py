"""Unit tests for AttitudeDynamics."""

import pytest
import numpy as np
from backend.simulation.attitude import AttitudeDynamics


def test_attitude_initialization():
    att = AttitudeDynamics()
    state = att.get_state()

    assert state["source"] == "SIMULATION"
    assert state["quaternion_xyzw"] == [0.0, 0.0, 0.0, 1.0]
    assert state["angular_velocity_rads"] == [0.0, 0.0, 0.0]
    assert state["roll_deg"] == 0.0
    assert state["pitch_deg"] == 0.0
    assert state["yaw_deg"] == 0.0


def test_attitude_pure_rotation():
    # Rotate around Z axis with omega_z = 0.1 rad/s for 1.0 s -> delta_yaw approx 0.1 rad = ~5.73 deg
    att = AttitudeDynamics(initial_omega=[0.0, 0.0, 0.1], dt=0.01)

    for _ in range(100):  # 1 second
        state = att.step()

    # Quaternion norm must be 1.0
    q = np.array(state["quaternion_xyzw"])
    assert pytest.approx(np.linalg.norm(q), abs=1e-6) == 1.0

    # Yaw should be approximately 5.73 degrees
    assert pytest.approx(state["yaw_deg"], abs=0.2) == pytest.approx(np.degrees(0.1), abs=0.2)


def test_attitude_torque_acceleration():
    att = AttitudeDynamics(dt=0.1)
    # Apply constant torque around X axis: tau_x = 0.001 N*m
    # I_x = 0.033 -> alpha_x = tau_x / I_x = 0.001 / 0.033 ~ 0.0303 rad/s^2
    tau = np.array([0.001, 0.0, 0.0])

    for _ in range(10):  # 1 second
        state = att.step(applied_torque=tau)

    omega_x = state["angular_velocity_rads"][0]
    assert omega_x > 0.025  # Velocity increased due to torque
