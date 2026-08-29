"""Automated test verifying estimator MAE recovery after forced attitude disturbances."""

import numpy as np
from scipy.spatial.transform import Rotation as R
from backend.api.main import SimulationEngine
from backend.simulation.disturbances import DisturbanceInjector


def test_estimator_recovery_after_forced_jump():
    sim = SimulationEngine()
    sim.reset()

    # Step baseline for 1 second
    for _ in range(10):
        sim.tick()

    # Inject forced attitude disturbance jump (+35° Roll, -20° Pitch, +15° Yaw)
    DisturbanceInjector.inject_attitude_error(sim.attitude_sim, 35.0, -20.0, 15.0)

    # Step simulation for 10 seconds (100 steps)
    maes = []
    for _ in range(100):
        state = sim.tick()
        maes.append(state["estimation_error"]["mae_deg"])

    initial_mae = maes[0]
    final_mae = maes[-1]

    # Assert MAE starts elevated after jump and decays back below 5°
    assert initial_mae > 10.0, f"Expected elevated initial MAE after jump, got {initial_mae}°"
    assert final_mae < 5.0, f"Estimator failed to recover! Final MAE: {final_mae}° (expected < 5.0°)"
