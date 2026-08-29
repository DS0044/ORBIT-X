"""FastAPI Backend Application for ORBIT-X ADCS Simulator.

Exposes REST endpoints and WebSockets for real-time telemetry streaming at 10Hz.
"""

from typing import List
import asyncio
import json
import logging
import math
import sys
from pathlib import Path
from contextlib import asynccontextmanager
from typing import Set, Dict, Any

# Ensure project root directory is in sys.path when running script directly
ROOT_DIR = Path(__file__).resolve().parent.parent.parent
if str(ROOT_DIR) not in sys.path:
    sys.path.insert(0, str(ROOT_DIR))

import numpy as np
from fastapi import FastAPI, WebSocket, WebSocketDisconnect, Response, HTTPException
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import FileResponse, HTMLResponse, PlainTextResponse
from fastapi.staticfiles import StaticFiles
from scipy.spatial.transform import Rotation as R

from backend.simulation.orbit import OrbitSimulator
from backend.simulation.attitude import AttitudeDynamics
from backend.simulation.sensors import IMUSensor, MagnetometerSensor, SunSensor, CameraSensor
from backend.simulation.disturbances import DisturbanceInjector
from backend.simulation.logger import TelemetryLogger
from backend.adcs.estimator import ComplementaryFilter, ExtendedKalmanFilterEstimator, compute_attitude_error
from backend.adcs.controller import PIDAttitudeController, BDotController, ReactionWheelAssembly
from backend.api.models import (
    OrbitControlRequest,
    AttitudeTargetEulerRequest,
    AttitudeSetEulerRequest,
    DisturbanceControlRequest,
    SensorNoiseRequest,
    SensorFaultRequest,
    SimControlRequest,
    DisturbanceRequest,
    TargetAttitudeRequest,
    ModeControlRequest,
    EstimatorControlRequest,
    SimulationConfig,
)

# Setup logging
logging.basicConfig(level=logging.INFO)
logger = logging.getLogger("ORBIT-X")


class SimulationEngine:
    """Master simulation engine managing sub-components and background loop."""

    def __init__(self, dt: float = 0.1):
        self.dt = dt
        self.orbit_sim = OrbitSimulator(dt=dt)
        self.attitude_sim = AttitudeDynamics(dt=dt)
        self.imu = IMUSensor()
        self.magnetometer = MagnetometerSensor()
        self.sun_sensor = SunSensor()
        self.camera = CameraSensor()
        self.comp_estimator = ComplementaryFilter()
        self.ekf_estimator = ExtendedKalmanFilterEstimator()
        self.estimator = self.comp_estimator  # Alias for backward compatibility
        self.active_estimator_type = "complementary"

        self.controller = PIDAttitudeController()
        self.bdot_controller = BDotController()
        self.telemetry_logger = TelemetryLogger()

        self.mode = "FINE_POINTING"
        self._detumble_stable_count = 0 
        self._safe_stable_count = 0

        self.active_websockets: Set[WebSocket] = set()
        self.is_running = False
        self.sim_paused = False
        self.speed_multiplier = 1.0
        self.audit_log: List[Dict[str, Any]] = []
        self._task = None
        self._last_snapshot: Dict[str, Any] = {}
        self.reset()

    def log_audit_event(self, action: str, details: Dict[str, Any]) -> Dict[str, Any]:
        event = {
            "timestamp": round(self.orbit_sim.sim_time, 3),
            "action": action,
            "details": details,
        }
        self.audit_log.append(event)
        if len(self.audit_log) > 50:
            self.audit_log = self.audit_log[-50:]
        return event

    def reset(self, config: SimulationConfig | None = None):
        if config:
            self.dt = config.dt
            self.orbit_sim = OrbitSimulator(
                altitude_km=config.altitude_km,
                inclination_deg=config.inclination_deg,
                dt=config.dt,
            )
        else:
            self.orbit_sim.reset()

        self.attitude_sim.reset()
        self.comp_estimator.reset()
        self.ekf_estimator.reset()
        self.bdot_controller.reset()
        if hasattr(self, "telemetry_logger"):
            self.telemetry_logger.clear()
        self.imu = IMUSensor()
        self.magnetometer = MagnetometerSensor()
        self.sun_sensor = SunSensor()
        self.camera = CameraSensor()
        self.mode = "FINE_POINTING"
        self._detumble_stable_count = 0
        self._safe_stable_count = 0
        self.sim_paused = False
        self.speed_multiplier = 1.0
        self.log_audit_event("SIM_RESET", {})
        self._last_snapshot = self._compute_snapshot_without_step()

    def get_snapshot(self) -> Dict[str, Any]:
        """Return the last computed telemetry snapshot without mutating state."""
        return self._last_snapshot

    def _compute_snapshot_without_step(self) -> Dict[str, Any]:
        orbit_state = self.orbit_sim.get_state()
        pos_eci = np.array(orbit_state["position_eci_km"])

        true_att_state = self.attitude_sim.get_state()
        true_q = np.array(true_att_state["quaternion_xyzw"])
        true_w = np.array(true_att_state["angular_velocity_rads"])

        imu_read = self.imu.read(true_q, true_w, pos_eci, self.orbit_sim.sim_time)
        mag_read = self.magnetometer.read(true_q, true_w, pos_eci, self.orbit_sim.sim_time)
        sun_read = self.sun_sensor.read(true_q, true_w, pos_eci, self.orbit_sim.sim_time)
        camera_read = self.camera.read(true_q, true_w, pos_eci, self.orbit_sim.sim_time)

        mag_body = mag_read.get("magnetic_field_ut") if mag_read["valid"] else None
        mag_ref = mag_read.get("reference_field_eci_ut") if mag_read["valid"] else None

        sun_body = sun_read.get("sun_vector_body") if sun_read["sun_visible"] else None
        sun_ref = sun_read.get("reference_sun_eci") if sun_read["sun_visible"] else None

        gyro_rates = np.array(imu_read["gyroscope_rads"])

        comp_state = self.comp_estimator.update(
            dt=0.0,
            gyro_rads=gyro_rates,
            mag_body=mag_body,
            mag_ref_eci=mag_ref,
            sun_body=sun_body,
            sun_ref_eci=sun_ref,
        )
        ekf_state = self.ekf_estimator.update(
            dt=0.0,
            gyro_rads=gyro_rates,
            mag_body=mag_body,
            mag_ref_eci=mag_ref,
            sun_body=sun_body,
            sun_ref_eci=sun_ref,
        )

        comp_error = compute_attitude_error(true_q, np.array(comp_state["quaternion_xyzw"]))
        ekf_error = compute_attitude_error(true_q, np.array(ekf_state["quaternion_xyzw"]))

        if self.active_estimator_type == "ekf":
            active_est_state = ekf_state
            active_error = ekf_error
        else:
            active_est_state = comp_state
            active_error = comp_error

        est_q = np.array(active_est_state["quaternion_xyzw"])
        if self.mode == "DETUMBLE":
            ctrl_state = self.bdot_controller.compute_control_torque(mag_body, 0.0)
        else:
            ctrl_state = self.controller.compute_control_torque(
                current_q=est_q,
                current_omega=gyro_rates,
                dt=0.0,
            )

        return {
            "timestamp_sec": round(self.orbit_sim.sim_time, 3),
            "sim_paused": self.sim_paused,
            "speed_multiplier": self.speed_multiplier,
            "mode": self.mode,
            "active_estimator": self.active_estimator_type,
            "orbit": orbit_state,
            "ground_truth_attitude": true_att_state,
            "estimated_attitude": active_est_state,
            "complementary_attitude": comp_state,
            "complementary_error": comp_error,
            "ekf_attitude": ekf_state,
            "ekf_error": ekf_error,
            "sensors": {
                "imu": imu_read,
                "magnetometer": mag_read,
                "sun_sensor": sun_read,
                "camera": camera_read,
            },
            "control": ctrl_state,
            "estimation_error": active_error,
            "last_audit_event": self.audit_log[-1] if self.audit_log else None,
        }

    def tick(self) -> Dict[str, Any]:
        """Perform one simulation timestep across all subsystems."""
        step_dt = self.dt * self.speed_multiplier

        if self.sim_paused:
            orbit_state = self.orbit_sim.get_state()
        else:
            orbit_state = self.orbit_sim.step(custom_dt=step_dt)

        pos_eci = np.array(orbit_state["position_eci_km"])

        true_att_state = self.attitude_sim.get_state()
        true_q = np.array(true_att_state["quaternion_xyzw"])
        true_w = np.array(true_att_state["angular_velocity_rads"])

        # 2. Sample Sensors
        imu_read = self.imu.read(true_q, true_w, pos_eci, self.orbit_sim.sim_time)
        mag_read = self.magnetometer.read(true_q, true_w, pos_eci, self.orbit_sim.sim_time)
        sun_read = self.sun_sensor.read(true_q, true_w, pos_eci, self.orbit_sim.sim_time)
        camera_read = self.camera.read(true_q, true_w, pos_eci, self.orbit_sim.sim_time)

        # 3. Update Estimators (Both Complementary and EKF)
        mag_body = mag_read.get("magnetic_field_ut") if mag_read["valid"] else None
        mag_ref = mag_read.get("reference_field_eci_ut") if mag_read["valid"] else None

        sun_body = sun_read.get("sun_vector_body") if sun_read["sun_visible"] else None
        sun_ref = sun_read.get("reference_sun_eci") if sun_read["sun_visible"] else None

        gyro_rates = np.array(imu_read["gyroscope_rads"])
        dt_eff = step_dt if not self.sim_paused else 0.0

        comp_state = self.comp_estimator.update(
            dt=dt_eff,
            gyro_rads=gyro_rates,
            mag_body=mag_body,
            mag_ref_eci=mag_ref,
            sun_body=sun_body,
            sun_ref_eci=sun_ref,
        )
        ekf_state = self.ekf_estimator.update(
            dt=dt_eff,
            gyro_rads=gyro_rates,
            mag_body=mag_body,
            mag_ref_eci=mag_ref,
            sun_body=sun_body,
            sun_ref_eci=sun_ref,
        )

        comp_error = compute_attitude_error(true_q, np.array(comp_state["quaternion_xyzw"]))
        ekf_error = compute_attitude_error(true_q, np.array(ekf_state["quaternion_xyzw"]))

        if self.active_estimator_type == "ekf":
            active_est_state = ekf_state
            active_error = ekf_error
        else:
            active_est_state = comp_state
            active_error = comp_error

        est_q = np.array(active_est_state["quaternion_xyzw"])
        omega_norm = np.linalg.norm(gyro_rates)

        # 4. Mode State Machine & Actuation Selection
        if self.mode == "DETUMBLE":
            ctrl_state = self.bdot_controller.compute_control_torque(
                b_body_ut=mag_body,
                dt=dt_eff,
            )
            applied_torque = np.array(ctrl_state["applied_torque_nm"])

            if omega_norm < 0.03:
                self._detumble_stable_count += 1
            else:
                self._detumble_stable_count = 0

            if self._detumble_stable_count >= 10:
                self.mode = "SAFE"
                self._detumble_stable_count = 0
                self.log_audit_event("MODE_TRANSITION_AUTO", {"from": "DETUMBLE", "to": "SAFE"})

        elif self.mode == "SAFE":
            # Sun-pointing safe mode
            if sun_read["sun_visible"] and sun_body is not None:
                s_b = np.array(sun_body) / np.linalg.norm(sun_body)
                z_axis = np.array([0.0, 0.0, 1.0])
                v_rot = np.cross(z_axis, s_b)
                sin_a = np.linalg.norm(v_rot)
                cos_a = np.dot(z_axis, s_b)
                if sin_a > 1e-6:
                    rot_vec = (v_rot / sin_a) * math.atan2(sin_a, cos_a)
                    q_sun_target = R.from_rotvec(rot_vec).as_quat()
                    self.controller.set_target_attitude(q_sun_target)

            ctrl_state = self.controller.compute_control_torque(
                current_q=est_q,
                current_omega=gyro_rates,
                dt=dt_eff,
            )
            applied_torque = np.array(ctrl_state["applied_torque_nm"])

            sun_angle_err = 0.0
            if sun_read["sun_visible"] and sun_body is not None:
                s_b = np.array(sun_body) / np.linalg.norm(sun_body)
                sun_angle_err = math.degrees(math.acos(np.clip(np.dot(s_b, [0, 0, 1]), -1.0, 1.0)))

            if sun_read["sun_visible"] and sun_angle_err < 5.0 and omega_norm < 0.03:
                self._safe_stable_count += 1
            else:
                self._safe_stable_count = 0

            if self._safe_stable_count >= 10:
                self.mode = "FINE_POINTING"
                self._safe_stable_count = 0
                self.log_audit_event("MODE_TRANSITION_AUTO", {"from": "SAFE", "to": "FINE_POINTING"})

        else:  # FINE_POINTING
            ctrl_state = self.controller.compute_control_torque(
                current_q=est_q,
                current_omega=gyro_rates,
                dt=dt_eff,
            )
            applied_torque = np.array(ctrl_state["applied_torque_nm"])

        if not self.sim_paused:
            self.attitude_sim.step(applied_torque=applied_torque, custom_dt=step_dt)

        snapshot = {
            "timestamp_sec": round(self.orbit_sim.sim_time, 3),
            "sim_paused": self.sim_paused,
            "speed_multiplier": self.speed_multiplier,
            "mode": self.mode,
            "active_estimator": self.active_estimator_type,
            "orbit": orbit_state,
            "ground_truth_attitude": true_att_state,
            "estimated_attitude": active_est_state,
            "complementary_attitude": comp_state,
            "complementary_error": comp_error,
            "ekf_attitude": ekf_state,
            "ekf_error": ekf_error,
            "sensors": {
                "imu": imu_read,
                "magnetometer": mag_read,
                "sun_sensor": sun_read,
                "camera": camera_read,
            },
            "control": ctrl_state,
            "estimation_error": active_error,
            "last_audit_event": self.audit_log[-1] if self.audit_log else None,
        }
        self.telemetry_logger.log_tick(snapshot)
        self._last_snapshot = snapshot
        return snapshot


sim_engine = SimulationEngine()


async def run_simulation_loop():
    while sim_engine.is_running:
        try:
            telemetry = sim_engine.tick()

            # Broadcast via WebSockets
            if sim_engine.active_websockets:
                payload = json.dumps(telemetry)
                disconnected = set()
                for ws in list(sim_engine.active_websockets):
                    try:
                        await ws.send_text(payload)
                    except Exception:
                        disconnected.add(ws)
                sim_engine.active_websockets -= disconnected
        except Exception as e:
            logger.error(f"Error in simulation loop tick: {e}", exc_info=True)

        # Sleep adjusted for speed multiplier
        sleep_dt = max(0.01, sim_engine.dt / max(0.1, sim_engine.speed_multiplier))
        await asyncio.sleep(sleep_dt)


@asynccontextmanager
async def lifespan(app: FastAPI):
    """Lifespan event handler replacing deprecated on_event."""
    sim_engine.is_running = True
    sim_engine._task = asyncio.create_task(run_simulation_loop())
    logger.info("ORBIT-X backend started simulation loop at 10Hz.")
    yield
    sim_engine.is_running = False
    if sim_engine._task:
        sim_engine._task.cancel()


app = FastAPI(
    title="ORBIT-X CubeSat ADCS Simulator API",
    version="1.0.0",
    description="Educational ground-based CubeSat ADCS simulator REST & WebSocket API",
    lifespan=lifespan,
)

ALLOWED_ORIGINS = [
    "http://localhost:5173",
    "http://127.0.0.1:5173",
    "http://localhost:8000",
    "http://127.0.0.1:8000",
    "http://localhost:3000",
    "http://127.0.0.1:3000",
]

# Enable CORS for React frontend
app.add_middleware(
    CORSMiddleware,
    allow_origins=ALLOWED_ORIGINS,
    allow_credentials=True,
    allow_methods=["*"],
    allow_headers=["*"],
)

# Mount static assets if compiled React dashboard exists
FRONTEND_DIST = ROOT_DIR / "frontend" / "dist"
if (FRONTEND_DIST / "assets").exists():
    app.mount("/assets", StaticFiles(directory=str(FRONTEND_DIST / "assets")), name="assets")


# --- Root & Static Endpoints ---

@app.get("/favicon.ico", include_in_schema=False)
def favicon():
    fav_path = FRONTEND_DIST / "favicon.svg"
    if fav_path.exists():
        return FileResponse(fav_path)
    return Response(status_code=204)


@app.get("/", response_class=HTMLResponse)
def read_root():
    """Serve built React Telemetry Dashboard if present, or an interactive API Landing Hub."""
    index_path = FRONTEND_DIST / "index.html"
    if index_path.exists():
        return FileResponse(index_path)

    return """<!DOCTYPE html>
<html>
<head>
    <title>ORBIT-X CubeSat ADCS Simulator API</title>
    <style>
        body { font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif; background: #0f172a; color: #f8fafc; padding: 2rem; max-width: 800px; margin: 0 auto; }
        h1 { color: #38bdf8; }
        .card { background: #1e293b; border-radius: 8px; padding: 1.5rem; margin-bottom: 1rem; border: 1px solid #334155; }
        a { color: #38bdf8; text-decoration: none; font-weight: bold; }
        a:hover { text-decoration: underline; }
        code { background: #090d16; padding: 0.2rem 0.5rem; border-radius: 4px; color: #a5f3fc; }
        ul { line-height: 1.8; }
    </style>
</head>
<body>
    <h1>🛰️ ORBIT-X CubeSat ADCS Simulator API</h1>
    <p>Backend simulation engine is active and streaming telemetry at 10Hz.</p>
    
    <div class="card">
        <h2>📚 Interactive API Documentation</h2>
        <p>Explore and test all REST endpoints directly: <a href="/docs">Open Swagger API Docs (/docs)</a></p>
    </div>

    <div class="card">
        <h2>📡 Telemetry & Control Endpoints</h2>
        <ul>
            <li><strong>Full Simulation State:</strong> <a href="/api/state"><code>GET /api/state</code></a></li>
            <li><strong>Attitude State:</strong> <a href="/api/attitude"><code>GET /api/attitude</code></a></li>
            <li><strong>Hardware Sensors:</strong> <a href="/api/sensors"><code>GET /api/sensors</code></a></li>
            <li><strong>PID & Actuator State:</strong> <a href="/api/control"><code>GET /api/control</code></a></li>
            <li><strong>WebSocket Telemetry Stream:</strong> <code>ws://127.0.0.1:8000/ws/telemetry</code></li>
        </ul>
    </div>
</body>
</html>"""


# --- REST Endpoints ---

@app.get("/api/state")
def get_full_state():
    """Return complete instantaneous state of the satellite simulation."""
    return sim_engine.get_snapshot()


@app.get("/api/attitude")
def get_attitude_state():
    """Return ground truth and estimated attitude states."""
    state = sim_engine.get_snapshot()
    return {
        "ground_truth": state["ground_truth_attitude"],
        "estimated": state["estimated_attitude"],
        "error": state["estimation_error"],
    }


@app.get("/api/sensors")
def get_sensors_state():
    """Return current hardware sensor readings."""
    state = sim_engine.get_snapshot()
    return state["sensors"]


@app.get("/api/control")
def get_control_state():
    """Return PID controller and reaction wheel actuator state."""
    state = sim_engine.get_snapshot()
    return state["control"]


@app.post("/api/disturbance")
def inject_disturbance(req: DisturbanceRequest):
    """Inject attitude errors, gyro bias, or sensor dropouts."""
    if req.roll_err_deg or req.pitch_err_deg or req.yaw_err_deg:
        DisturbanceInjector.inject_attitude_error(
            sim_engine.attitude_sim,
            req.roll_err_deg,
            req.pitch_err_deg,
            req.yaw_err_deg,
        )
    if req.gyro_bias is not None:
        DisturbanceInjector.inject_gyro_bias(sim_engine.imu, np.array(req.gyro_bias))
    if req.magnetometer_dropout is not None:
        DisturbanceInjector.inject_magnetometer_dropout(
            sim_engine.magnetometer, req.magnetometer_dropout
        )
    if req.sun_sensor_eclipse is not None:
        DisturbanceInjector.inject_sun_sensor_eclipse(
            sim_engine.sun_sensor, req.sun_sensor_eclipse
        )
    return {"status": "success", "injected": req.model_dump()}


@app.post("/api/target")
def set_target_attitude(req: TargetAttitudeRequest):
    """Set target orientation quaternion."""
    sim_engine.controller.set_target_attitude(np.array(req.quaternion_xyzw))
    return {"status": "success", "target_quaternion": req.quaternion_xyzw}


@app.post("/api/reset")
def reset_simulation(config: SimulationConfig | None = None):
    """Reset simulation engine state."""
    sim_engine.reset(config)
    return {"status": "success", "message": "Simulation engine reset."}


# --- Mission Control Panel REST Endpoints ---

@app.post("/api/control/orbit")
def control_orbit(req: OrbitControlRequest):
    """Mutate live Keplerian orbit parameters (altitude, inclination, eccentricity)."""
    sim_engine.orbit_sim.update_parameters(
        altitude_km=req.altitude_km,
        inclination_deg=req.inclination_deg,
        eccentricity=req.eccentricity,
    )
    sim_engine.log_audit_event("ORBIT_MUTATED", req.model_dump())
    return {
        "status": "success",
        "orbit": sim_engine.orbit_sim.get_state(),
    }


@app.post("/api/control/mode")
def control_mode(req: ModeControlRequest):
    """Force satellite control mode ('DETUMBLE', 'SAFE', 'FINE_POINTING')."""
    target_mode = req.mode.upper()
    if target_mode not in ("DETUMBLE", "SAFE", "FINE_POINTING"):
        raise HTTPException(status_code=400, detail=f"Invalid mode: {req.mode}. Must be DETUMBLE, SAFE, or FINE_POINTING.")

    sim_engine.mode = target_mode
    sim_engine._detumble_stable_count = 0
    sim_engine._safe_stable_count = 0
    sim_engine.log_audit_event("MODE_MUTATED", {"mode": target_mode})
    return {"status": "success", "mode": target_mode}


@app.post("/api/control/estimator")
def control_estimator(req: EstimatorControlRequest):
    """Switch active estimator type ('complementary' or 'ekf')."""
    est_type = req.type.lower()
    if est_type not in ("complementary", "ekf"):
        raise HTTPException(status_code=400, detail=f"Invalid estimator: {req.type}. Must be complementary or ekf.")

    sim_engine.active_estimator_type = est_type
    sim_engine.log_audit_event("ESTIMATOR_MUTATED", {"type": est_type})
    return {"status": "success", "active_estimator": est_type}




@app.post("/api/control/attitude/target")
def control_attitude_target(req: AttitudeTargetEulerRequest):
    """Set target satellite attitude via Euler angles (deg)."""
    rot = R.from_euler(
        "xyz", [req.target_roll, req.target_pitch, req.target_yaw], degrees=True
    )
    q_target = rot.as_quat()
    sim_engine.controller.set_target_attitude(q_target)
    sim_engine.log_audit_event("TARGET_ATTITUDE_MUTATED", req.model_dump())
    return {
        "status": "success",
        "target_euler_deg": [req.target_roll, req.target_pitch, req.target_yaw],
        "target_quaternion": q_target.tolist(),
    }


@app.post("/api/control/attitude/set")
def control_attitude_set(req: AttitudeSetEulerRequest):
    """Force current satellite orientation via Euler angles (deg)."""
    rot = R.from_euler(
        "xyz", [req.roll, req.pitch, req.yaw], degrees=True
    )
    q_new = rot.as_quat()
    sim_engine.attitude_sim.reset(q=q_new)
    sim_engine.log_audit_event("ATTITUDE_FORCED", req.model_dump())
    return {
        "status": "success",
        "attitude": sim_engine.attitude_sim.get_state(),
    }


@app.post("/api/control/disturbance")
def control_disturbance(req: DisturbanceControlRequest):
    """Inject physical attitude offset or torque disturbances."""
    if req.type == "torque" and req.axis:
        axis = np.array(req.axis, dtype=float)
        if np.linalg.norm(axis) > 1e-6:
            axis /= np.linalg.norm(axis)
        tau = axis * float(req.magnitude or 0.0)
        sim_engine.attitude_sim.step(applied_torque=tau, custom_dt=sim_engine.dt)
        sim_engine.log_audit_event(
            "TORQUE_DISTURBANCE_INJECTED", {"torque_nm": tau.tolist()}
        )
    else:
        roll_err = float(req.roll_err_deg or (req.magnitude if req.type == "attitude_offset" else 0.0))
        pitch_err = float(req.pitch_err_deg or 0.0)
        yaw_err = float(req.yaw_err_deg or 0.0)
        DisturbanceInjector.inject_attitude_error(
            sim_engine.attitude_sim, roll_err, pitch_err, yaw_err
        )
        sim_engine.log_audit_event(
            "ATTITUDE_DISTURBANCE_INJECTED",
            {"roll_err_deg": roll_err, "pitch_err_deg": pitch_err, "yaw_err_deg": yaw_err},
        )

    return {"status": "success", "message": "Disturbance applied"}


@app.post("/api/control/sensor-noise")
def control_sensor_noise(req: SensorNoiseRequest):
    """Mutate noise standard deviation for a given hardware sensor."""
    sensor_name = req.sensor.lower()
    if sensor_name == "imu":
        sim_engine.imu.set_noise_std(req.noise_std)
    elif sensor_name in ("mag", "magnetometer"):
        sim_engine.magnetometer.set_noise_std(req.noise_std)
    elif sensor_name == "sun":
        sim_engine.sun_sensor.set_noise_std(req.noise_std)
    elif sensor_name == "camera":
        sim_engine.camera.set_noise_std(req.noise_std)
    else:
        raise HTTPException(status_code=400, detail=f"Unknown sensor: {req.sensor}")

    sim_engine.log_audit_event("SENSOR_NOISE_MUTATED", req.model_dump())
    return {"status": "success", "sensor": req.sensor, "noise_std": req.noise_std}


@app.post("/api/control/sensor-fault")
def control_sensor_fault(req: SensorFaultRequest):
    """Toggle enable/disable status or dropout/eclipse fault for a sensor."""
    sensor_name = req.sensor.lower()
    if sensor_name == "imu":
        sim_engine.imu.set_enabled(req.enabled)
    elif sensor_name in ("mag", "magnetometer"):
        sim_engine.magnetometer.set_dropout(not req.enabled)
    elif sensor_name == "sun":
        sim_engine.sun_sensor.set_eclipse(not req.enabled)
    elif sensor_name == "camera":
        sim_engine.camera.set_enabled(req.enabled)
    else:
        raise HTTPException(status_code=400, detail=f"Unknown sensor: {req.sensor}")

    sim_engine.log_audit_event("SENSOR_FAULT_MUTATED", req.model_dump())
    return {"status": "success", "sensor": req.sensor, "enabled": req.enabled}


@app.post("/api/control/sim")
def control_sim(req: SimControlRequest):
    """Control simulation execution (start, pause, reset) and speed multiplier."""
    if req.action:
        act = req.action.lower()
        if act == "pause":
            sim_engine.sim_paused = True
        elif act == "start":
            sim_engine.sim_paused = False
        elif act == "reset":
            sim_engine.reset()

    if req.speed_multiplier is not None:
        sim_engine.speed_multiplier = float(req.speed_multiplier)

    sim_engine.log_audit_event("SIM_CONTROL_MUTATED", req.model_dump())
    return {
        "status": "success",
        "paused": sim_engine.sim_paused,
        "speed_multiplier": sim_engine.speed_multiplier,
    }


# --- Telemetry Export & Summary Endpoints ---

@app.get("/api/telemetry/export")
def export_telemetry_csv(format: str = "csv"):
    """Export complete simulation telemetry run as downloadable CSV."""
    if format.lower() != "csv":
        raise HTTPException(status_code=400, detail="Only 'csv' format is supported.")

    csv_data = sim_engine.telemetry_logger.export_csv()
    headers = {"Content-Disposition": 'attachment; filename="telemetry.csv"'}
    return PlainTextResponse(content=csv_data, media_type="text/csv", headers=headers)


@app.get("/api/telemetry/summary")
def get_telemetry_summary():
    """Compute control-system performance metrics (settling time, overshoot, steady state error)."""
    return sim_engine.telemetry_logger.get_summary_metrics()



# --- WebSocket Endpoint ---

@app.websocket("/ws/telemetry")
async def websocket_telemetry(websocket: WebSocket):
    await websocket.accept()
    sim_engine.active_websockets.add(websocket)
    logger.info("WebSocket client connected to /ws/telemetry.")
    try:
        while True:
            # Keep connection open & receive commands if any
            _ = await websocket.receive_text()
    except WebSocketDisconnect:
        logger.info("WebSocket client disconnected.")
        sim_engine.active_websockets.remove(websocket)


if __name__ == "__main__":
    import uvicorn
    uvicorn.run("backend.api.main:app", host="127.0.0.1", port=8000, reload=True)

