"""Automated test for Reaction Wheel Assembly speed saturation and torque clipping."""

import pytest
import numpy as np
from backend.adcs.controller import ReactionWheelAssembly


def test_reaction_wheel_speed_saturation_and_clipping():
    rw = ReactionWheelAssembly(max_torque_nm=0.02, max_speed_rpm=6000.0, i_wheel=1e-5)
    dt = 0.1

    # Apply maximum positive torque [0.02, 0.0, 0.0] repeatedly
    # dt = 0.1s, I_w = 1e-5 => d_omega per step = 0.02 / 1e-5 * 0.1 = 200 rad/s (~1910 RPM)
    # Reaching 6000 RPM takes ~ 4 steps
    for _ in range(10):
        applied = rw.apply_torque(np.array([0.02, 0.0, 0.0]), dt=dt)

    state = rw.get_state()
    # Wheel 0 should be saturated at max speed 6000 RPM
    assert abs(state["wheel_speeds_rpm"][0] - 6000.0) < 1e-2, f"Wheel 0 speed: {state['wheel_speeds_rpm'][0]}"
    assert state["saturated"][0] is True, "Wheel 0 flag saturated should be True"

    # Once saturated, applying further positive torque on axis 0 must return 0 delivered torque!
    next_applied = rw.apply_torque(np.array([0.02, 0.0, 0.0]), dt=dt)
    assert abs(next_applied[0]) < 1e-6, f"Torque was not clipped on saturation! Delivered: {next_applied[0]}"

    # However, applying negative (reversing) torque should succeed
    reverse_applied = rw.apply_torque(np.array([-0.02, 0.0, 0.0]), dt=dt)
    assert abs(reverse_applied[0] - (-0.02)) < 1e-6, f"Reversing torque failed: {reverse_applied[0]}"
