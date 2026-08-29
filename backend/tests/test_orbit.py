"""Unit tests for OrbitSimulator."""

import pytest
import numpy as np
from backend.simulation.orbit import OrbitSimulator


def test_orbit_simulator_initialization():
    sim = OrbitSimulator(altitude_km=500.0, inclination_deg=51.6)
    state = sim.get_state(0.0)

    assert state["source"] == "SIMULATION"
    assert state["time_sec"] == 0.0
    assert pytest.approx(state["altitude_km"], abs=0.1) == 500.0
    # Orbital speed for ~500km LEO is around 7.6 km/s
    assert 7.5 < state["orbital_speed_kms"] < 7.8
    # Period for 500km LEO is ~94 minutes (~5600 seconds)
    assert 5400 < state["period_sec"] < 5800


def test_orbit_simulator_propagation():
    sim = OrbitSimulator(altitude_km=500.0, dt=1.0)
    state0 = sim.get_state(0.0)

    # Step 10 seconds
    for _ in range(10):
        state = sim.step()

    assert state["time_sec"] == 10.0
    assert state["position_eci_km"] != state0["position_eci_km"]

    # Position vector norm should remain constant (circular orbit)
    r0 = np.linalg.norm(state0["position_eci_km"])
    r10 = np.linalg.norm(state["position_eci_km"])
    assert pytest.approx(r0, abs=1e-3) == r10


def test_orbit_determinism():
    sim1 = OrbitSimulator(altitude_km=600.0, inclination_deg=98.0)
    sim2 = OrbitSimulator(altitude_km=600.0, inclination_deg=98.0)

    state1 = sim1.get_state(100.0)
    state2 = sim2.get_state(100.0)

    assert state1["position_eci_km"] == state2["position_eci_km"]
    assert state1["velocity_eci_kms"] == state2["velocity_eci_kms"]
    assert state1["latitude_deg"] == state2["latitude_deg"]
    assert state1["longitude_deg"] == state2["longitude_deg"]
