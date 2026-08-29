export interface OrbitState {
  source: 'SIMULATION';
  time_sec: number;
  position_eci_km: [number, number, number];
  velocity_eci_kms: [number, number, number];
  altitude_km: number;
  latitude_deg: number;
  longitude_deg: number;
  orbital_speed_kms: number;
  period_sec: number;
}

export interface AttitudeState {
  source: 'SIMULATION' | 'ESTIMATED';
  quaternion_xyzw: [number, number, number, number];
  angular_velocity_rads?: [number, number, number];
  roll_deg: number;
  pitch_deg: number;
  yaw_deg: number;
}

export interface EstimationError {
  angular_error_deg: number;
  roll_error_deg: number;
  pitch_error_deg: number;
  yaw_error_deg: number;
  mae_deg: number;
  rmse_deg: number;
}

export interface IMUSensorData {
  source: 'HARDWARE';
  sensor: 'IMU';
  valid?: boolean;
  gyroscope_rads: [number, number, number];
  accelerometer_ms2: [number, number, number];
}

export interface MagnetometerData {
  source: 'HARDWARE';
  sensor: 'MAGNETOMETER';
  valid: boolean;
  magnetic_field_ut: [number, number, number] | null;
}

export interface SunSensorData {
  source: 'HARDWARE';
  sensor: 'SUN_SENSOR';
  sun_visible: boolean;
  sun_vector_body: [number, number, number] | null;
}

export interface CameraData {
  source: 'HARDWARE';
  sensor: 'CAMERA';
  valid: boolean;
  horizon_vector_body: [number, number, number] | null;
}

export interface ControlState {
  source: 'SIMULATION';
  commanded_torque_nm: [number, number, number];
  applied_torque_nm: [number, number, number];
  wheel_speeds_rpm: [number, number, number];
  wheel_momentum_nms?: [number, number, number];
  saturated?: [boolean, boolean, boolean];
  is_saturated?: boolean;
  target_quaternion: [number, number, number, number];
  target_euler_deg?: [number, number, number];
  error_vector: [number, number, number];
}

export interface AuditEvent {
  timestamp: number;
  action: string;
  details: Record<string, any>;
}

export interface TelemetryFrame {
  timestamp_sec: number;
  sim_paused?: boolean;
  speed_multiplier?: number;
  mode?: string;
  active_estimator?: 'complementary' | 'ekf' | string;
  orbit: OrbitState;
  ground_truth_attitude: AttitudeState;
  estimated_attitude: AttitudeState;
  complementary_attitude?: AttitudeState;
  complementary_error?: EstimationError;
  ekf_attitude?: AttitudeState;
  ekf_error?: EstimationError;
  sensors: {
    imu: IMUSensorData;
    magnetometer: MagnetometerData;
    sun_sensor: SunSensorData;
    camera?: CameraData;
  };
  control: ControlState;
  estimation_error: EstimationError;
  last_audit_event?: AuditEvent | null;
}

export interface TelemetrySummary {
  sample_count: number;
  total_duration_sec: number;
  settling_time_sec: number | null;
  max_overshoot_deg: number;
  steady_state_error_deg: number;
  peak_angular_error_deg: number;
}

