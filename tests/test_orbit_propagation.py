"""Automated tests for orbit propagation energy and angular momentum conservation."""

import pytest
import numpy as np
from backend.simulation.orbit import OrbitSimulator


def test_keplerian_orbit_conservation():
    # Standard Earth gravitational parameter (km^3 / s^2)
    MU = 398600.4418

    orbit = OrbitSimulator(altitude_km=500.0, inclination_deg=51.6, dt=1.0)
    state_0 = orbit.get_state()

    r0 = np.array(state_0["position_eci_km"])
    v0 = np.array(state_0["velocity_eci_kms"])

    r0_norm = np.linalg.norm(r0)
    v0_norm = np.linalg.norm(v0)

    # Specific orbital energy E = v^2/2 - mu/r
    energy_0 = 0.5 * (v0_norm ** 2) - (MU / r0_norm)

    # Specific angular momentum h = r x v
    h0 = np.cross(r0, v0)
    h0_norm = np.linalg.norm(h0)

    # Propagate 1000 steps (~1000 seconds)
    for _ in range(1000):
        orbit.step(custom_dt=1.0)

    state_n = orbit.get_state()
    rn = np.array(state_n["position_eci_km"])
    vn = np.array(state_n["velocity_eci_kms"])

    rn_norm = np.linalg.norm(rn)
    vn_norm = np.linalg.norm(vn)

    energy_n = 0.5 * (vn_norm ** 2) - (MU / rn_norm)
    hn = np.cross(rn, vn)
    hn_norm = np.linalg.norm(hn)

    # Relative conservation errors
    rel_energy_err = abs(energy_n - energy_0) / abs(energy_0)
    rel_h_err = abs(hn_norm - h0_norm) / h0_norm

    assert rel_energy_err < 1e-4, f"Energy variation too high: {rel_energy_err}"
    assert rel_h_err < 1e-4, f"Angular momentum variation too high: {rel_h_err}"
