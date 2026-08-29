# ORBIT-X — Physics, Estimation, & Technical Limitations

ORBIT-X is an educational ground-based Attitude Determination and Control System (ADCS) software simulator designed for learning, algorithm testing, and telemetry visualization.

---

## 1. Simulated vs. Real Hardware

| Feature | ORBIT-X Implementation | Real CubeSat Hardware |
|---|---|---|
| **Environment / Orbit** | 2-body analytical Keplerian equations ($M = E - e \sin E$) | Perturbed 6-DOF orbit (J2/J4 gravity zonal harmonics, atmospheric drag, solar radiation pressure, third-body lunar/solar gravity) |
| **Sensors** | Idealized software models with additive Gaussian noise and bias injection | Physical MEMS gyroscopes, accelerometers, fluxgate magnetometers with thermal drift, cross-axis coupling, scale-factor errors, and saturation |
| **Actuators** | Idealized 3-axis reaction wheel model with torque limits & momentum integration | Physical reaction wheels with friction, motor current limits, jitter, magnetic torquers, and desaturation thrusters |
| **B-Field Reference** | Simplified Z-axis Earth magnetic dipole model | International Geomagnetic Reference Field (IGRF-13) 13th-order spherical harmonic model |
| **Sun Sensor Reference** | Vector geometry relative to static ECI solar vector $[1, 0, 0]$ | High-precision ephemeris (SPICE / Skyfield solar vector propagation) |

---

## 2. Deferred Features & Not Yet Implemented

The following advanced satellite systems are scoped out of the MVP architecture:

1. **GPS Navigation**: Pseudorange processing, ECEF positioning, and SGP4 TLE propagator integration.
2. **Camera / Computer Vision Sun Tracking**: Camera-based optical sun center detection pipeline.
3. **AI/ML & Extended Kalman Filter (EKF)**: Neural-network state estimation and non-linear EKF vs complementary filter comparisons.
4. **Hardware-in-the-Loop (HIL)**: Serial protocol bridge (UART / CAN) for physical STM32 / ESP32 microcontroller integration.
5. **Magnetic Desaturation**: Closed-loop B-dot algorithm using magnetorquers to desaturate reaction wheel angular momentum.

---

## 3. Known Edge Cases & Mathematical Approximations

1. **Keplerian 2-Body Simplification**:
   Orbit calculations assume a spherical Earth with no J2 oblateness pertubations. Orbit plane precessions (RAAN nodal precession) are not propagated.
2. **Quaternion Gimbal Lock / Singularities**:
   Euler angle displays (roll, pitch, yaw) derived from quaternions using $xyz$ sequence incur gimbal lock at pitch $\pm 90^\circ$. Internal kinematics use non-singular unit quaternions exclusively.
3. **Single Vector Sensor Unobservability**:
   When the solar face is eclipsed, single-vector magnetometer observations leave yaw rotation around the B-field vector unobservable unless integrated via gyroscope rates.
