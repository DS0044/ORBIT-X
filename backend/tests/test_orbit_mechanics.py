"""Regression test validating Keplerian orbit mechanics against Vis-Viva analytical equations."""

import math
import pytest
from backend.simulation.orbit import OrbitSimulator


def test_vis_viva_circular_500km():
    # 500 km circular orbit
    alt_km = 500.0
    orbit = OrbitSimulator(altitude_km=alt_km, eccentricity=0.0, dt=0.1)
    state = orbit.get_state()

    r = OrbitSimulator.RADIUS_EARTH + alt_km  # 6878.137 km
    expected_speed_kms = math.sqrt(OrbitSimulator.MU_EARTH / r)  # ~7.6126 km/s

    assert abs(state["orbital_speed_kms"] - expected_speed_kms) < 1e-3, (
        f"Speed mismatch at 500km! Got {state['orbital_speed_kms']}, expected {expected_speed_kms}"
    )


def test_vis_viva_circular_1000km():
    # 1000 km circular orbit
    alt_km = 1000.0
    orbit = OrbitSimulator(altitude_km=alt_km, eccentricity=0.0, dt=0.1)
    state = orbit.get_state()

    r = OrbitSimulator.RADIUS_EARTH + alt_km  # 7378.137 km
    expected_speed_kms = math.sqrt(OrbitSimulator.MU_EARTH / r)  # ~7.3501 km/s

    assert abs(state["orbital_speed_kms"] - expected_speed_kms) < 1e-3, (
        f"Speed mismatch at 1000km! Got {state['orbital_speed_kms']}, expected {expected_speed_kms}"
    )


def test_orbit_parameter_live_mutation():
    orbit = OrbitSimulator(altitude_km=500.0, eccentricity=0.0)
    speed_500 = orbit.get_state()["orbital_speed_kms"]

    orbit.update_parameters(altitude_km=1000.0)
    speed_1000 = orbit.get_state()["orbital_speed_kms"]

    # Higher altitude must produce lower orbital speed
    assert speed_1000 < speed_500
    assert abs(orbit.altitude_km - 1000.0) < 1e-5
