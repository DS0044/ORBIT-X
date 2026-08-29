"""Automated tests for PID attitude controller convergence."""

import pytest
import numpy as np
from scipy.spatial.transform import Rotation as R
from backend.adcs.controller import PIDAttitudeController
from backend.simulation.attitude import AttitudeDynamics
from backend.adcs.estimator import compute_attitude_error


def test_pid_controller_convergence():
    controller = PIDAttitudeController(kp=0.1, ki=0.001, kd=0.2)
    target_q = np.array([0.0, 0.0, 0.0, 1.0])
    controller.set_target_attitude(target_q)

    # Initial perturbed attitude (30 deg roll offset)
    rot_init = R.from_euler("xyz", [30.0, 0.0, 0.0], degrees=True)
    q_init = rot_init.as_quat()

    att_sim = AttitudeDynamics(initial_q=q_init, dt=0.1)
    dt = 0.1

    # Simulate 300 steps (30 seconds)
    for _ in range(300):
        state = att_sim.get_state()
        curr_q = np.array(state["quaternion_xyzw"])
        curr_omega = np.array(state["angular_velocity_rads"])

        ctrl = controller.compute_control_torque(curr_q, curr_omega, dt)
        applied = np.array(ctrl["applied_torque_nm"])
        att_sim.step(applied_torque=applied, custom_dt=dt)

    final_state = att_sim.get_state()
    final_q = np.array(final_state["quaternion_xyzw"])
    error_metrics = compute_attitude_error(target_q, final_q)

    # Attitude error should converge below 1.0 degree
    assert error_metrics["angular_error_deg"] < 1.0, f"Failed to converge: error = {error_metrics['angular_error_deg']} deg"
