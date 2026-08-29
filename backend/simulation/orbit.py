"""Orbit Simulator module for ORBIT-X.

Provides deterministic ground-truth orbit propagation (position, velocity, altitude, lat/lon, speed)
using 2-body Keplerian orbital mechanics.
"""

import math
from typing import Dict, Any
import numpy as np


class OrbitSimulator:
    """Ground-truth Keplerian Orbit Simulator for Earth LEO/MEO orbits."""

    # Earth Constants
    MU_EARTH = 398600.4418  # km^3 / s^2
    RADIUS_EARTH = 6378.137  # km
    EARTH_ROTATION_RATE = 7.2921159e-5  # rad / s

    def __init__(
        self,
        altitude_km: float = 500.0,
        inclination_deg: float = 51.6,
        eccentricity: float = 0.001,
        raan_deg: float = 0.0,
        arg_perigee_deg: float = 0.0,
        true_anomaly_start_deg: float = 0.0,
        dt: float = 0.1,
    ):
        """Initialize the orbit simulator with Keplerian parameters.

        Args:
            altitude_km: Perigee altitude above Earth surface in km.
            inclination_deg: Orbit inclination in degrees.
            eccentricity: Orbital eccentricity (0 <= e < 1).
            raan_deg: Right Ascension of Ascending Node in degrees.
            arg_perigee_deg: Argument of perigee in degrees.
            true_anomaly_start_deg: Initial true anomaly in degrees.
            dt: Default simulation timestep in seconds.
        """
        self.altitude_km = float(altitude_km)
        self.inclination_rad = math.radians(inclination_deg)
        self.eccentricity = float(eccentricity)
        self.raan_rad = math.radians(raan_deg)
        self.arg_perigee_rad = math.radians(arg_perigee_deg)
        self.true_anomaly_rad = math.radians(true_anomaly_start_deg)
        self.dt = float(dt)
        self.sim_time = 0.0

        # Semi-major axis: a = (R_E + alt) / (1 - e)
        self.semi_major_axis = (self.RADIUS_EARTH + self.altitude_km) / (
            1.0 - self.eccentricity
        )
        # Mean motion n = sqrt(mu / a^3)
        self.mean_motion = math.sqrt(
            self.MU_EARTH / (self.semi_major_axis**3)
        )
        self.orbital_period = 2.0 * math.pi / self.mean_motion

    def reset(self, initial_time: float = 0.0) -> None:
        """Reset orbital time."""
        self.sim_time = initial_time

    def update_parameters(
        self,
        altitude_km: float | None = None,
        inclination_deg: float | None = None,
        eccentricity: float | None = None,
    ) -> None:
        """Update orbital parameters dynamically without resetting simulation clock."""
        if altitude_km is not None:
            self.altitude_km = float(altitude_km)
        if inclination_deg is not None:
            self.inclination_rad = math.radians(float(inclination_deg))
        if eccentricity is not None:
            self.eccentricity = float(eccentricity)

        # Recalculate Keplerian orbit properties
        self.semi_major_axis = (self.RADIUS_EARTH + self.altitude_km) / (
            1.0 - self.eccentricity
        )
        self.mean_motion = math.sqrt(
            self.MU_EARTH / (self.semi_major_axis**3)
        )
        self.orbital_period = 2.0 * math.pi / self.mean_motion

    def step(self, custom_dt: float | None = None) -> Dict[str, Any]:
        """Advance orbit simulation by dt seconds and return current ground-truth state."""
        step_dt = custom_dt if custom_dt is not None else self.dt
        self.sim_time += step_dt
        return self.get_state(self.sim_time)

    def get_state(self, time_sec: float | None = None) -> Dict[str, Any]:
        """Compute exact state at a given elapsed time (default current sim_time).

        Returns:
            Dict containing SIMULATION ground-truth orbit telemetry.
        """
        t = time_sec if time_sec is not None else self.sim_time

        # Mean anomaly M = M0 + n * t
        mean_anomaly = (self.true_anomaly_rad + self.mean_motion * t) % (
            2.0 * math.pi
        )

        # Solve Kepler's equation for Eccentric Anomaly E: M = E - e*sin(E)
        eccentric_anomaly = self._solve_kepler(mean_anomaly, self.eccentricity)

        # True anomaly nu
        sin_nu = (
            math.sqrt(1.0 - self.eccentricity**2)
            * math.sin(eccentric_anomaly)
            / (1.0 - self.eccentricity * math.cos(eccentric_anomaly))
        )
        cos_nu = (
            math.cos(eccentric_anomaly) - self.eccentricity
        ) / (1.0 - self.eccentricity * math.cos(eccentric_anomaly))
        nu = math.atan2(sin_nu, cos_nu)

        # Radius r
        r = self.semi_major_axis * (
            1.0 - self.eccentricity * math.cos(eccentric_anomaly)
        )

        # Position and Velocity in orbital plane (pqw frame)
        pos_pqw = np.array([r * math.cos(nu), r * math.sin(nu), 0.0])

        p = self.semi_major_axis * (1.0 - self.eccentricity**2)
        h = math.sqrt(self.MU_EARTH * p)
        vel_pqw = np.array(
            [
                - (self.MU_EARTH / h) * math.sin(nu),
                (self.MU_EARTH / h) * (self.eccentricity + math.cos(nu)),
                0.0,
            ]
        )

        # Transformation matrix from PQW to ECI
        R = self._pqw_to_eci_matrix(
            self.raan_rad, self.inclination_rad, self.arg_perigee_rad
        )
        pos_eci = R @ pos_pqw
        vel_eci = R @ vel_pqw

        # Derived parameters
        r_mag = np.linalg.norm(pos_eci)
        v_mag = np.linalg.norm(vel_eci)
        alt = r_mag - self.RADIUS_EARTH

        # ECEF conversion for latitude / longitude
        theta_earth = self.EARTH_ROTATION_RATE * t
        x_eci, y_eci, z_eci = pos_eci
        x_ecef = x_eci * math.cos(theta_earth) + y_eci * math.sin(theta_earth)
        y_ecef = -x_eci * math.sin(theta_earth) + y_eci * math.cos(theta_earth)
        z_ecef = z_eci

        lat_deg = math.degrees(math.atan2(z_ecef, math.hypot(x_ecef, y_ecef)))
        lon_deg = math.degrees(math.atan2(y_ecef, x_ecef))

        return {
            "source": "SIMULATION",
            "time_sec": round(t, 4),
            "position_eci_km": pos_eci.tolist(),
            "velocity_eci_kms": vel_eci.tolist(),
            "altitude_km": round(float(alt), 3),
            "latitude_deg": round(float(lat_deg), 4),
            "longitude_deg": round(float(lon_deg), 4),
            "orbital_speed_kms": round(float(v_mag), 4),
            "period_sec": round(float(self.orbital_period), 2),
        }

    @staticmethod
    def _solve_kepler(M: float, e: float, max_iter: int = 100) -> float:
        """Newton-Raphson solver for Kepler's Equation: M = E - e*sin(E)."""
        E = M
        for _ in range(max_iter):
            f = E - e * math.sin(E) - M
            f_prime = 1.0 - e * math.cos(E)
            delta = f / f_prime
            E -= delta
            if abs(delta) < 1e-10:
                break
        return E

    @staticmethod
    def _pqw_to_eci_matrix(
        raan: float, inc: float, arg_p: float
    ) -> np.ndarray:
        """3x3 Rotation matrix converting Perifocal (PQW) to ECI frame."""
        c_r, s_r = math.cos(raan), math.sin(raan)
        c_i, s_i = math.cos(inc), math.sin(inc)
        c_w, s_w = math.cos(arg_p), math.sin(arg_p)

        R_z_raan = np.array([[c_r, -s_r, 0], [s_r, c_r, 0], [0, 0, 1]])
        R_x_inc = np.array([[1, 0, 0], [0, c_i, -s_i], [0, s_i, c_i]])
        R_z_w = np.array([[c_w, -s_w, 0], [s_w, c_w, 0], [0, 0, 1]])

        return R_z_raan @ R_x_inc @ R_z_w
