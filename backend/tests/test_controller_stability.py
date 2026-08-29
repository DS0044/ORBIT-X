"""Regression test verifying PID controller stability under extreme target angles."""

import math
import numpy as np
from scipy.spatial.transform import Rotation as R
from backend.adcs.controller import PIDAttitudeController
from backend.simulation.attitude import AttitudeDynamics


def run_pid_control_loop(target_euler_deg, num_steps=100, dt=0.1):
    attitude_sim = AttitudeDynamics(dt=dt)
    controller = PIDAttitudeController(kp=0.05, ki=0.001, kd=0.1)

    q_target = R.from_euler("xyz", target_euler_deg, degrees=True).as_quat()
    controller.set_target_attitude(q_target)

    rolls, pitches, yaws = [], [], []
    for _ in range(num_steps):
        true_state = attitude_sim.get_state()
        ctrl = controller.compute_control_torque(
            current_q=np.array(true_state["quaternion_xyzw"]),
            current_omega=np.array(true_state["angular_velocity_rads"]),
            dt=dt,
        )
        attitude_sim.step(applied_torque=np.array(ctrl["applied_torque_nm"]), custom_dt=dt)

        rolls.append(true_state["roll_deg"])
        pitches.append(true_state["pitch_deg"])
        yaws.append(true_state["yaw_deg"])

    return attitude_sim, rolls, pitches, yaws


def test_extreme_target_179_deg():
    sim, rolls, _, _ = run_pid_control_loop([179.0, 0.0, 0.0], num_steps=150)
    final_roll = sim.get_state()["roll_deg"]

    # Assert bounded, non-divergent convergence toward target
    assert not np.isnan(final_roll)
    assert not np.isinf(final_roll)
    assert abs(final_roll) > 50.0  # Moving smoothly toward 179°


def test_extreme_target_negative_179_deg():
    sim, rolls, _, _ = run_pid_control_loop([-179.0, 0.0, 0.0], num_steps=150)
    final_roll = sim.get_state()["roll_deg"]

    assert not np.isnan(final_roll)
    assert not np.isinf(final_roll)
    assert abs(final_roll) > 50.0  # Moving smoothly toward -179°


def test_rapid_target_flip():
    # Flip target from -170° to +170° mid-flight
    attitude_sim = AttitudeDynamics(dt=0.1)
    controller = PIDAttitudeController(kp=0.05, ki=0.001, kd=0.1)

    # Phase 1: -170° target
    q_target1 = R.from_euler("xyz", [-170.0, 0.0, 0.0], degrees=True).as_quat()
    controller.set_target_attitude(q_target1)

    for _ in range(50):
        true_state = attitude_sim.get_state()
        ctrl = controller.compute_control_torque(
            current_q=np.array(true_state["quaternion_xyzw"]),
            current_omega=np.array(true_state["angular_velocity_rads"]),
            dt=0.1,
        )
        attitude_sim.step(applied_torque=np.array(ctrl["applied_torque_nm"]), custom_dt=0.1)

    # Phase 2: Rapid flip to +170° target
    q_target2 = R.from_euler("xyz", [170.0, 0.0, 0.0], degrees=True).as_quat()
    controller.set_target_attitude(q_target2)

    for _ in range(50):
        true_state = attitude_sim.get_state()
        ctrl = controller.compute_control_torque(
            current_q=np.array(true_state["quaternion_xyzw"]),
            current_omega=np.array(true_state["angular_velocity_rads"]),
            dt=0.1,
        )
        attitude_sim.step(applied_torque=np.array(ctrl["applied_torque_nm"]), custom_dt=0.1)

    final_state = attitude_sim.get_state()
    assert not np.isnan(final_state["roll_deg"])
    assert not np.isinf(final_state["roll_deg"])
