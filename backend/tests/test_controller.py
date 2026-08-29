"""Unit tests for PID Attitude Controller and Reaction Wheel."""

import pytest
import numpy as np
from backend.adcs.controller import PIDAttitudeController, ReactionWheel
from backend.simulation.attitude import AttitudeDynamics


def test_reaction_wheel_saturation():
    rw = ReactionWheel(max_torque_nm=0.02)
    applied = rw.apply_torque(np.array([0.05, -0.1, 0.01]), dt=0.1)

    assert applied[0] == 0.02
    assert applied[1] == -0.02
    assert applied[2] == 0.01


def test_pid_controller_convergence():
    # Initialize controller and attitude dynamics
    controller = PIDAttitudeController(kp=0.2, ki=0.001, kd=0.3)

    # Set target attitude: [0, 0, 0, 1] (identity)
    controller.set_target_attitude([0.0, 0.0, 0.0, 1.0])

    # Initial attitude perturbed by 20 deg roll angle
    sin10 = np.sin(np.radians(10))
    cos10 = np.cos(np.radians(10))
    att_sim = AttitudeDynamics(initial_q=[sin10, 0.0, 0.0, cos10], dt=0.05)

    # Closed-loop control simulation loop
    dt = 0.05
    for _ in range(300):  # 15 seconds simulation
        state = att_sim.get_state()
        ctrl = controller.compute_control_torque(
            current_q=np.array(state["quaternion_xyzw"]),
            current_omega=np.array(state["angular_velocity_rads"]),
            dt=dt,
        )
        att_sim.step(applied_torque=np.array(ctrl["applied_torque_nm"]), custom_dt=dt)

    final_state = att_sim.get_state()
    # Roll angle should have converged close to 0 degrees
    assert abs(final_state["roll_deg"]) < 1.0
