"""Pydantic schemas for ORBIT-X FastAPI Backend."""

from typing import List, Optional, Dict, Any
from pydantic import BaseModel, Field


class OrbitControlRequest(BaseModel):
    altitude_km: float = Field(..., ge=100.0, le=50000.0, description="Altitude in km (100 to 50,000 km)")
    inclination_deg: float = Field(..., ge=0.0, le=180.0, description="Inclination in degrees (0 to 180)")
    eccentricity: float = Field(default=0.001, ge=0.0, le=0.95, description="Eccentricity (0 to 0.95)")


class AttitudeTargetEulerRequest(BaseModel):
    target_roll: float = Field(..., ge=-180.0, le=180.0, description="Target Roll angle (deg)")
    target_pitch: float = Field(..., ge=-180.0, le=180.0, description="Target Pitch angle (deg)")
    target_yaw: float = Field(..., ge=-180.0, le=180.0, description="Target Yaw angle (deg)")


class AttitudeSetEulerRequest(BaseModel):
    roll: float = Field(..., ge=-180.0, le=180.0, description="Force Roll angle (deg)")
    pitch: float = Field(..., ge=-180.0, le=180.0, description="Force Pitch angle (deg)")
    yaw: float = Field(..., ge=-180.0, le=180.0, description="Force Yaw angle (deg)")


class DisturbanceControlRequest(BaseModel):
    type: Optional[str] = Field(default="attitude_offset", description="Disturbance type: 'attitude_offset' or 'torque'")
    axis: Optional[List[float]] = Field(default=None, description="Vector axis [x, y, z] for torque")
    magnitude: Optional[float] = Field(default=0.0, description="Torque magnitude (N*m) or offset angle (deg)")
    roll_err_deg: Optional[float] = Field(default=0.0, description="Roll error impulse (deg)")
    pitch_err_deg: Optional[float] = Field(default=0.0, description="Pitch error impulse (deg)")
    yaw_err_deg: Optional[float] = Field(default=0.0, description="Yaw error impulse (deg)")


class SensorNoiseRequest(BaseModel):
    sensor: str = Field(..., description="Sensor identifier ('imu', 'mag', 'sun', 'camera')")
    noise_std: float = Field(..., ge=0.0, description="Noise standard deviation (>= 0)")


class SensorFaultRequest(BaseModel):
    sensor: str = Field(..., description="Sensor identifier ('imu', 'mag', 'sun', 'camera')")
    enabled: bool = Field(..., description="True if sensor is healthy/enabled, False if fault/disabled")


class SimControlRequest(BaseModel):
    action: Optional[str] = Field(default=None, description="Simulation action ('start', 'pause', 'reset')")
    speed_multiplier: Optional[float] = Field(default=None, ge=0.1, le=10.0, description="Simulation speed multiplier (0.1x to 10x)")


class DisturbanceRequest(BaseModel):
    roll_err_deg: Optional[float] = Field(default=0.0, description="Roll error impulse (deg)")
    pitch_err_deg: Optional[float] = Field(default=0.0, description="Pitch error impulse (deg)")
    yaw_err_deg: Optional[float] = Field(default=0.0, description="Yaw error impulse (deg)")
    gyro_bias: Optional[List[float]] = Field(default=None, description="Gyro bias [x, y, z] rad/s")
    magnetometer_dropout: Optional[bool] = Field(default=None, description="Enable/disable mag dropout")
    sun_sensor_eclipse: Optional[bool] = Field(default=None, description="Enable/disable sun eclipse")


class TargetAttitudeRequest(BaseModel):
    quaternion_xyzw: List[float] = Field(
        ..., json_schema_extra={"example": [0.0, 0.0, 0.0, 1.0]}
    )


class ModeControlRequest(BaseModel):
    mode: str = Field(..., description="Target control mode: 'DETUMBLE', 'SAFE', or 'FINE_POINTING'")


class EstimatorControlRequest(BaseModel):
    type: str = Field(..., description="Estimator type: 'complementary' or 'ekf'")


class SimulationConfig(BaseModel):
    altitude_km: float = 500.0
    inclination_deg: float = 51.6
    dt: float = 0.1

