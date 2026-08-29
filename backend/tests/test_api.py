"""Unit tests for FastAPI REST Endpoints."""

import pytest
from fastapi.testclient import TestClient
from backend.api.main import app, sim_engine

client = TestClient(app)


def test_root_endpoint():
    response = client.get("/")
    assert response.status_code == 200


def test_get_state_endpoint():
    response = client.get("/api/state")
    assert response.status_code == 200
    data = response.json()
    assert "orbit" in data
    assert "ground_truth_attitude" in data
    assert "estimated_attitude" in data
    assert "sensors" in data
    assert "control" in data
    assert "estimation_error" in data


def test_get_state_does_not_mutate():
    # Read state twice without calling tick()
    r1 = client.get("/api/state").json()
    t1 = r1["timestamp_sec"]
    r2 = client.get("/api/state").json()
    t2 = r2["timestamp_sec"]
    assert t1 == t2, f"GET /api/state mutated state: t1={t1}, t2={t2}"


def test_get_attitude_endpoint():
    response = client.get("/api/attitude")
    assert response.status_code == 200
    data = response.json()
    assert data["ground_truth"]["source"] == "SIMULATION"
    assert data["estimated"]["source"] == "ESTIMATED"


def test_inject_disturbance_endpoint():
    payload = {
        "roll_err_deg": 15.0,
        "pitch_err_deg": -5.0,
        "magnetometer_dropout": True,
    }
    response = client.post("/api/disturbance", json=payload)
    assert response.status_code == 200
    assert response.json()["status"] == "success"


def test_set_target_endpoint():
    payload = {"quaternion_xyzw": [0.0, 0.0, 0.0, 1.0]}
    response = client.post("/api/target", json=payload)
    assert response.status_code == 200
    assert response.json()["status"] == "success"


def test_reset_endpoint():
    response = client.post("/api/reset")
    assert response.status_code == 200
    assert response.json()["status"] == "success"


def test_control_orbit_endpoint():
    # Valid orbit parameter mutation
    payload = {"altitude_km": 1000.0, "inclination_deg": 45.0, "eccentricity": 0.005}
    response = client.post("/api/control/orbit", json=payload)
    assert response.status_code == 200
    assert response.json()["status"] == "success"
    assert response.json()["orbit"]["altitude_km"] == 1000.0

    # Invalid negative altitude rejection
    bad_payload = {"altitude_km": -500.0, "inclination_deg": 45.0}
    bad_response = client.post("/api/control/orbit", json=bad_payload)
    assert bad_response.status_code == 422


def test_control_attitude_target_endpoint():
    payload = {"target_roll": 45.0, "target_pitch": -15.0, "target_yaw": 30.0}
    response = client.post("/api/control/attitude/target", json=payload)
    assert response.status_code == 200
    assert response.json()["status"] == "success"
    assert response.json()["target_euler_deg"] == [45.0, -15.0, 30.0]


def test_control_attitude_set_endpoint():
    payload = {"roll": 20.0, "pitch": 10.0, "yaw": -5.0}
    response = client.post("/api/control/attitude/set", json=payload)
    assert response.status_code == 200
    assert response.json()["status"] == "success"


def test_control_disturbance_endpoint():
    payload = {"type": "attitude_offset", "magnitude": 15.0}
    response = client.post("/api/control/disturbance", json=payload)
    assert response.status_code == 200

    torque_payload = {"type": "torque", "axis": [1.0, 0.0, 0.0], "magnitude": 0.01}
    torque_response = client.post("/api/control/disturbance", json=torque_payload)
    assert torque_response.status_code == 200


def test_control_sensor_noise_and_fault_endpoints():
    noise_payload = {"sensor": "mag", "noise_std": 2.5}
    response = client.post("/api/control/sensor-noise", json=noise_payload)
    assert response.status_code == 200
    assert response.json()["noise_std"] == 2.5

    fault_payload = {"sensor": "mag", "enabled": False}
    fault_response = client.post("/api/control/sensor-fault", json=fault_payload)
    assert fault_response.status_code == 200
    assert fault_response.json()["enabled"] is False


def test_control_sim_endpoint():
    payload = {"action": "pause", "speed_multiplier": 2.0}
    response = client.post("/api/control/sim", json=payload)
    assert response.status_code == 200
    assert response.json()["paused"] is True
    assert response.json()["speed_multiplier"] == 2.0

