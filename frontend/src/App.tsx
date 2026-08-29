import React, { useEffect, useState, useRef } from 'react';
import type { TelemetryFrame } from './types';
import { SatelliteViewport3D } from './components/SatelliteViewport3D';
import {
  LineChart,
  Line,
  XAxis,
  YAxis,
  CartesianGrid,
  Tooltip,
  Legend,
  ResponsiveContainer,
} from 'recharts';
import {
  Satellite,
  Compass,
  Activity,
  Zap,
  RotateCcw,
  Sliders,
  ShieldCheck,
  Globe,
  Target,
  Cpu,
  Play,
  Pause,
  Clock,
} from 'lucide-react';

const API_BASE = 'http://localhost:8000';
const WS_URL = 'ws://localhost:8000/ws/telemetry';

export const App: React.FC = () => {
  const [telemetry, setTelemetry] = useState<TelemetryFrame | null>(null);
  const [history, setHistory] = useState<any[]>([]);
  const [isConnected, setIsConnected] = useState<boolean>(false);

  // Control Panel Active Tab ('orbit' | 'attitude' | 'sensors' | 'sim')
  const [activeTab, setActiveTab] = useState<string>('orbit');

  // Orbit Form State
  const [altKm, setAltKm] = useState<number>(500);
  const [incDeg, setIncDeg] = useState<number>(51.6);
  const [ecc, setEcc] = useState<number>(0.001);

  // Attitude Target Form State
  const [targetRoll, setTargetRoll] = useState<number>(0);
  const [targetPitch, setTargetPitch] = useState<number>(0);
  const [targetYaw, setTargetYaw] = useState<number>(0);

  // Attitude Force Set Form State
  const [forceRoll, setForceRoll] = useState<number>(0);
  const [forcePitch, setForcePitch] = useState<number>(0);
  const [forceYaw, setForceYaw] = useState<number>(0);

  // Sensor Fault & Noise State
  const [sensorHealth, setSensorHealth] = useState({
    imu: true,
    mag: true,
    sun: true,
    camera: true,
  });

  const [sensorNoise, setSensorNoise] = useState({
    imu: 0.001,
    mag: 0.5,
    sun: 0.01,
    camera: 0.005,
  });

  // Sim State
  const [isPaused, setIsPaused] = useState<boolean>(false);
  const [speedMult, setSpeedMult] = useState<number>(1.0);
  const [activeMode, setActiveMode] = useState<string>('FINE_POINTING');
  const [activeEstimator, setActiveEstimator] = useState<string>('complementary');
  const [telemetrySummary, setTelemetrySummary] = useState<any | null>(null);
  const [selectedScenario, setSelectedScenario] = useState<string>('');

  const wsRef = useRef<WebSocket | null>(null);
  const targetRollRef = useRef<number>(targetRoll);
  const lastFrameTimestampRef = useRef<number>(0);
  const [isStalled, setIsStalled] = useState<boolean>(false);

  useEffect(() => {
    targetRollRef.current = targetRoll;
  }, [targetRoll]);

  // Telemetry stream health check interval (detect frozen loop even if socket remains open)
  useEffect(() => {
    const checkInterval = setInterval(() => {
      if (isConnected && !isPaused && lastFrameTimestampRef.current > 0) {
        const elapsed = Date.now() - lastFrameTimestampRef.current;
        setIsStalled(elapsed > 1500);
      } else {
        setIsStalled(false);
      }
    }, 500);

    return () => clearInterval(checkInterval);
  }, [isConnected, isPaused]);

  useEffect(() => {
    let reconnectTimer: ReturnType<typeof setTimeout>;

    const connect = () => {
      console.log('Connecting to ORBIT-X WebSocket...');
      const ws = new WebSocket(WS_URL);
      wsRef.current = ws;

      ws.onopen = () => {
        setIsConnected(true);
        setIsStalled(false);
        console.log('WebSocket Connected');
      };

      ws.onmessage = (event) => {
        try {
          const frame: TelemetryFrame = JSON.parse(event.data);
          lastFrameTimestampRef.current = Date.now();
          setIsStalled(false);
          setTelemetry(frame);

          if (frame.sim_paused !== undefined) {
            setIsPaused(frame.sim_paused);
          }
          if (frame.mode !== undefined) {
            setActiveMode(frame.mode);
          }
          if (frame.active_estimator !== undefined) {
            setActiveEstimator(frame.active_estimator);
          }

          setHistory((prev) => {
            const timeVal = typeof frame.timestamp_sec === 'number' ? frame.timestamp_sec.toFixed(1) : '0.0';
            const trueRoll = frame.ground_truth_attitude?.roll_deg ?? 0;
            const truePitch = frame.ground_truth_attitude?.pitch_deg ?? 0;
            const trueYaw = frame.ground_truth_attitude?.yaw_deg ?? 0;
            const estRoll = frame.estimated_attitude?.roll_deg ?? 0;
            const estPitch = frame.estimated_attitude?.pitch_deg ?? 0;
            const estYaw = frame.estimated_attitude?.yaw_deg ?? 0;
            const compRoll = frame.complementary_attitude?.roll_deg ?? estRoll;
            const ekfRoll = frame.ekf_attitude?.roll_deg ?? estRoll;
            const targetR = frame.control?.target_euler_deg ? frame.control.target_euler_deg[0] : targetRollRef.current;
            const angErr = frame.estimation_error?.angular_error_deg ?? 0;
            const maeErr = frame.estimation_error?.mae_deg ?? 0;
            const gyroX = frame.sensors?.imu?.gyroscope_rads?.[0] ?? 0;
            const gyroY = frame.sensors?.imu?.gyroscope_rads?.[1] ?? 0;
            const gyroZ = frame.sensors?.imu?.gyroscope_rads?.[2] ?? 0;

            const nextEntry = {
              time: timeVal,
              true_roll: trueRoll,
              true_pitch: truePitch,
              true_yaw: trueYaw,
              est_roll: estRoll,
              est_pitch: estPitch,
              est_yaw: estYaw,
              comp_roll: compRoll,
              ekf_roll: ekfRoll,
              target_roll: targetR,
              angular_error: angErr,
              mae: maeErr,
              gyro_x: gyroX,
              gyro_y: gyroY,
              gyro_z: gyroZ,
            };
            const updated = [...prev, nextEntry];
            return updated.slice(-60); // Keep last 60 samples
          });
        } catch (e) {
          console.error('Error parsing telemetry frame:', e);
        }
      };

      ws.onclose = () => {
        setIsConnected(false);
        setIsStalled(false);
        console.log('WebSocket Disconnected. Reconnecting in 2s...');
        reconnectTimer = setTimeout(connect, 2000);
      };

      ws.onerror = (err) => {
        console.error('WebSocket Error:', err);
        ws.close();
      };
    };

    connect();

    return () => {
      if (wsRef.current) wsRef.current.close();
      clearTimeout(reconnectTimer);
    };
  }, []);

  // --- API Handlers ---

  const postControl = async (endpoint: string, payload: any) => {
    try {
      const res = await fetch(`${API_BASE}${endpoint}`, {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(payload),
      });
      return await res.json();
    } catch (e) {
      console.error(`Error posting to ${endpoint}:`, e);
    }
  };

  const handleApplyOrbit = () => {
    postControl('/api/control/orbit', {
      altitude_km: Number(altKm),
      inclination_deg: Number(incDeg),
      eccentricity: Number(ecc),
    });
  };

  const handleTargetChange = (r: number, p: number, y: number) => {
    setTargetRoll(r);
    setTargetPitch(p);
    setTargetYaw(y);
    postControl('/api/control/attitude/target', {
      target_roll: Number(r),
      target_pitch: Number(p),
      target_yaw: Number(y),
    });
  };

  const handleForceAttitude = () => {
    postControl('/api/control/attitude/set', {
      roll: Number(forceRoll),
      pitch: Number(forcePitch),
      yaw: Number(forceYaw),
    });
  };

  const handleSensorFaultToggle = (sensor: 'imu' | 'mag' | 'sun' | 'camera') => {
    const nextVal = !sensorHealth[sensor];
    setSensorHealth((prev) => ({ ...prev, [sensor]: nextVal }));
    postControl('/api/control/sensor-fault', {
      sensor,
      enabled: nextVal,
    });
  };

  const handleSensorNoiseChange = (sensor: 'imu' | 'mag' | 'sun' | 'camera', noise: number) => {
    setSensorNoise((prev) => ({ ...prev, [sensor]: noise }));
    postControl('/api/control/sensor-noise', {
      sensor,
      noise_std: Number(noise),
    });
  };

  const handleSimAction = (action: 'start' | 'pause' | 'reset') => {
    if (action === 'pause') setIsPaused(true);
    if (action === 'start') setIsPaused(false);
    if (action === 'reset') {
      setHistory([]);
      setTargetRoll(0);
      setTargetPitch(0);
      setTargetYaw(0);
      setSensorHealth({ imu: true, mag: true, sun: true, camera: true });
    }
    postControl('/api/control/sim', { action });
  };

  const handleSpeedMultiplier = (multiplier: number) => {
    setSpeedMult(multiplier);
    postControl('/api/control/sim', { speed_multiplier: Number(multiplier) });
  };

  const handleModeChange = (mode: string) => {
    setActiveMode(mode);
    postControl('/api/control/mode', { mode });
  };

  const handleEstimatorChange = (type: string) => {
    setActiveEstimator(type);
    postControl('/api/control/estimator', { type });
  };

  const handleScenarioSelect = (scenarioKey: string) => {
    setSelectedScenario(scenarioKey);
    if (scenarioKey === 'tumble_recovery') {
      postControl('/api/control/mode', { mode: 'DETUMBLE' });
      postControl('/api/control/disturbance', { roll_err_deg: 45.0, pitch_err_deg: -30.0, yaw_err_deg: 20.0 });
    } else if (scenarioKey === 'eclipse_pass') {
      postControl('/api/control/sensor-fault', { sensor: 'sun', enabled: false });
      setTimeout(() => {
        postControl('/api/control/sensor-fault', { sensor: 'sun', enabled: true });
      }, 10000);
    } else if (scenarioKey === 'rw_saturation') {
      postControl('/api/control/mode', { mode: 'FINE_POINTING' });
      handleTargetChange(180, 0, 0);
    } else if (scenarioKey === 'estimator_comparison') {
      const nextType = activeEstimator === 'ekf' ? 'complementary' : 'ekf';
      handleEstimatorChange(nextType);
    }
  };

  const handleExportCSV = () => {
    window.open(`${API_BASE}/api/telemetry/export?format=csv`, '_blank');
  };

  const handleFetchSummary = async () => {
    try {
      const res = await fetch(`${API_BASE}/api/telemetry/summary`);
      const data = await res.json();
      setTelemetrySummary(data);
    } catch (e) {
      console.error('Error fetching summary:', e);
    }
  };

  const handleInjectDisturbance = (params: {
    type?: string;
    axis?: number[];
    magnitude?: number;
    roll_err_deg?: number;
    pitch_err_deg?: number;
    yaw_err_deg?: number;
  }) => {
    postControl('/api/control/disturbance', params);
  };


  return (
    <div className="app-container">
      {/* Header Bar */}
      <header className="header-nav">
        <div className="logo-section">
          <Satellite className="w-8 h-8 text-cyan-400" style={{ color: '#38bdf8' }} />
          <div>
            <h1>ORBIT-X ADCS</h1>
            <p style={{ fontSize: '0.75rem', color: 'var(--text-secondary)' }}>
              CubeSat Attitude Determination & Control System Simulator
            </p>
          </div>
        </div>

        <div style={{ display: 'flex', alignItems: 'center', gap: '12px' }}>
          {/* Demo Preset Scenario Dropdown */}
          <select
            className="control-input"
            style={{ width: '180px', padding: '4px 8px', fontSize: '0.8rem', background: '#0f172a', borderColor: '#334155' }}
            value={selectedScenario}
            onChange={(e) => handleScenarioSelect(e.target.value)}
          >
            <option value="">🎬 Demo Scenario...</option>
            <option value="tumble_recovery">🌀 Tumble Recovery</option>
            <option value="eclipse_pass">🌑 Eclipse Pass</option>
            <option value="rw_saturation">⚡ RW Saturation Test</option>
            <option value="estimator_comparison">⚖️ Toggle Estimator</option>
          </select>

          {/* Export Telemetry CSV Button */}
          <button className="btn btn-accent" onClick={handleExportCSV} style={{ fontSize: '0.8rem', padding: '4px 10px' }}>
            📥 Export CSV
          </button>

          <div className="status-indicator">
            <div
              className="dot-live"
              style={{
                background: !isConnected ? '#f43f5e' : isStalled ? '#f59e0b' : isPaused ? '#f59e0b' : '#10b981',
                boxShadow: isConnected && !isStalled && !isPaused ? '0 0 10px #10b981' : 'none',
              }}
            />
            <span>
              {!isConnected
                ? 'DISCONNECTED'
                : isStalled
                ? 'STREAM STALLED'
                : isPaused
                ? 'SIMULATION PAUSED'
                : `LIVE ${speedMult}x (10Hz)`}
            </span>
          </div>

          <button className="btn btn-danger" onClick={() => handleSimAction('reset')}>
            <RotateCcw size={14} /> Reset
          </button>
        </div>
      </header>

      {/* Main Grid */}
      <div className="grid-main">
        {/* Top Summary Metrics */}
        <div className="col-12" style={{ display: 'grid', gridTemplateColumns: 'repeat(5, 1fr)', gap: '16px' }}>
          <div className="glass-card">
            <div style={{ display: 'flex', justifyContent: 'space-between', alignItems: 'center', marginBottom: '8px' }}>
              <span style={{ fontSize: '0.8rem', color: 'var(--text-secondary)' }}>Orbit Altitude</span>
              <span className="badge badge-sim">SIMULATION</span>
            </div>
            <div style={{ fontSize: '1.5rem' }} className="metric-value">
              {telemetry?.orbit?.altitude_km != null ? telemetry.orbit.altitude_km.toFixed(1) : '---'} <span style={{ fontSize: '0.8rem' }}>km</span>
            </div>
          </div>

          <div className="glass-card">
            <div style={{ display: 'flex', justifyContent: 'space-between', alignItems: 'center', marginBottom: '8px' }}>
              <span style={{ fontSize: '0.8rem', color: 'var(--text-secondary)' }}>Orbital Speed</span>
              <span className="badge badge-sim">SIMULATION</span>
            </div>
            <div style={{ fontSize: '1.5rem', color: '#38bdf8' }} className="metric-value">
              {telemetry?.orbit?.orbital_speed_kms != null ? telemetry.orbit.orbital_speed_kms.toFixed(3) : '---'} <span style={{ fontSize: '0.8rem' }}>km/s</span>
            </div>
          </div>

          <div className="glass-card">
            <div style={{ display: 'flex', justifyContent: 'space-between', alignItems: 'center', marginBottom: '8px' }}>
              <span style={{ fontSize: '0.8rem', color: 'var(--text-secondary)' }}>ADCS Mode</span>
              <span className="badge badge-sim" style={{ background: telemetry?.mode === 'DETUMBLE' ? '#f43f5e' : telemetry?.mode === 'SAFE' ? '#f59e0b' : '#38bdf8' }}>
                {telemetry?.mode || 'FINE_POINTING'}
              </span>
            </div>
            <div style={{ fontSize: '1.1rem', marginTop: '4px', fontWeight: 600, color: '#f8fafc' }}>
              {telemetry?.mode === 'DETUMBLE' ? '🌀 B-DOT DETUMBLE' : telemetry?.mode === 'SAFE' ? '☀️ SUN POINTING' : '🎯 FINE POINTING'}
            </div>
          </div>

          <div className="glass-card">
            <div style={{ display: 'flex', justifyContent: 'space-between', alignItems: 'center', marginBottom: '8px' }}>
              <span style={{ fontSize: '0.8rem', color: 'var(--text-secondary)' }}>Active Estimator</span>
              <span className="badge badge-est">{telemetry?.active_estimator?.toUpperCase() || 'COMPLEMENTARY'}</span>
            </div>
            <div style={{ fontSize: '1.4rem', color: (telemetry?.estimation_error?.mae_deg ?? 0) > 5 ? '#f43f5e' : '#34d399' }} className="metric-value">
              {telemetry?.estimation_error?.mae_deg != null ? telemetry.estimation_error.mae_deg.toFixed(2) : '---'} <span style={{ fontSize: '0.8rem' }}>° MAE</span>
            </div>
          </div>

          <div className="glass-card">
            <div style={{ display: 'flex', justifyContent: 'space-between', alignItems: 'center', marginBottom: '8px' }}>
              <span style={{ fontSize: '0.8rem', color: 'var(--text-secondary)' }}>Reaction Wheels</span>
              <span className="badge" style={{ background: telemetry?.control?.is_saturated ? 'rgba(244, 63, 94, 0.2)' : 'rgba(52, 211, 153, 0.2)', color: telemetry?.control?.is_saturated ? '#f43f5e' : '#34d399' }}>
                {telemetry?.control?.is_saturated ? 'SATURATED' : 'NOMINAL'}
              </span>
            </div>
            <div style={{ fontSize: '0.8rem', marginTop: '4px', fontFamily: 'monospace' }}>
              <div>RW: {telemetry?.control?.wheel_speeds_rpm ? telemetry.control.wheel_speeds_rpm.map(w => typeof w === 'number' ? w.toFixed(0) : '0').join(', ') : '---'} RPM</div>
            </div>
          </div>
        </div>

        {/* Live Chart: Attitude True vs Estimated vs Target */}
        <div className="col-8 glass-card">
          <div style={{ display: 'flex', justifyContent: 'space-between', alignItems: 'center', marginBottom: '16px' }}>
            <div style={{ display: 'flex', alignItems: 'center', gap: '8px' }}>
              <Compass style={{ color: '#38bdf8' }} size={18} />
              <h3 style={{ fontSize: '1rem', fontWeight: 600 }}>Attitude Tracking (Target vs True vs Estimated)</h3>
            </div>
            <div style={{ display: 'flex', gap: '6px' }}>
              <span className="badge" style={{ background: 'rgba(245, 158, 11, 0.2)', color: '#f59e0b', border: '1px solid rgba(245, 158, 11, 0.4)' }}>
                TARGET {targetRoll}°
              </span>
              <span className="badge badge-sim">SIMULATION</span>
              <span className="badge badge-est">ESTIMATED</span>
            </div>
          </div>

          <div style={{ width: '100%', height: '300px' }}>
            <ResponsiveContainer>
              <LineChart data={history}>
                <CartesianGrid strokeDasharray="3 3" stroke="#1e293b" />
                <XAxis dataKey="time" stroke="#64748b" tick={{ fontSize: 11 }} />
                <YAxis stroke="#64748b" domain={[-180, 180]} tick={{ fontSize: 11 }} unit="°" />
                <Tooltip contentStyle={{ background: '#0f172a', borderColor: '#334155' }} />
                <Legend wrapperStyle={{ fontSize: '11px' }} />
                <Line type="monotone" dataKey="target_roll" name="Target Roll" stroke="#f59e0b" strokeWidth={2} strokeDasharray="4 4" dot={false} isAnimationActive={false} />
                <Line type="monotone" dataKey="true_roll" name="True Roll" stroke="#38bdf8" strokeWidth={2} dot={false} isAnimationActive={false} />
                <Line type="monotone" dataKey="est_roll" name="Est Roll" stroke="#a855f7" strokeWidth={2} strokeDasharray="3 3" dot={false} isAnimationActive={false} />
                <Line type="monotone" dataKey="true_pitch" name="True Pitch" stroke="#10b981" strokeWidth={1.5} dot={false} isAnimationActive={false} />
                <Line type="monotone" dataKey="est_pitch" name="Est Pitch" stroke="#ec4899" strokeWidth={1.5} strokeDasharray="3 3" dot={false} isAnimationActive={false} />
              </LineChart>
            </ResponsiveContainer>
          </div>
        </div>

        {/* Interactive Mission Control Panel */}
        <div className="col-4 glass-card" style={{ display: 'flex', flexDirection: 'column', justifyContent: 'space-between' }}>
          <div>
            <div style={{ display: 'flex', alignItems: 'center', gap: '8px', marginBottom: '12px' }}>
              <Sliders style={{ color: '#38bdf8' }} size={18} />
              <h3 style={{ fontSize: '1rem', fontWeight: 600 }}>Mission Control Panel</h3>
            </div>

            {/* Tab Nav Buttons */}
            <div style={{ display: 'flex', borderBottom: '1px solid var(--border-color)', marginBottom: '16px' }}>
              <button
                className={`control-tab-btn ${activeTab === 'orbit' ? 'active' : ''}`}
                onClick={() => setActiveTab('orbit')}
              >
                <Globe size={14} /> Orbit
              </button>
              <button
                className={`control-tab-btn ${activeTab === 'attitude' ? 'active' : ''}`}
                onClick={() => setActiveTab('attitude')}
              >
                <Target size={14} /> Attitude
              </button>
              <button
                className={`control-tab-btn ${activeTab === 'sensors' ? 'active' : ''}`}
                onClick={() => setActiveTab('sensors')}
              >
                <Cpu size={14} /> Sensors
              </button>
              <button
                className={`control-tab-btn ${activeTab === 'sim' ? 'active' : ''}`}
                onClick={() => setActiveTab('sim')}
              >
                <Clock size={14} /> Sim
              </button>
            </div>

            {/* Tab 1: Orbit Controls */}
            {activeTab === 'orbit' && (
              <div style={{ display: 'flex', flexDirection: 'column', gap: '12px' }}>
                <div>
                  <div className="input-label">
                    <span>Altitude (km)</span>
                    <span className="metric-value">{altKm} km</span>
                  </div>
                  <input
                    type="range"
                    min="150"
                    max="2000"
                    step="10"
                    value={altKm}
                    onChange={(e) => setAltKm(Number(e.target.value))}
                    className="control-slider"
                  />
                  <input
                    type="number"
                    value={altKm}
                    onChange={(e) => setAltKm(Number(e.target.value))}
                    className="control-input"
                    style={{ marginTop: '4px' }}
                  />
                </div>

                <div>
                  <div className="input-label">
                    <span>Inclination (°)</span>
                    <span className="metric-value">{incDeg}°</span>
                  </div>
                  <input
                    type="range"
                    min="0"
                    max="180"
                    step="0.5"
                    value={incDeg}
                    onChange={(e) => setIncDeg(Number(e.target.value))}
                    className="control-slider"
                  />
                </div>

                <div>
                  <div className="input-label">
                    <span>Eccentricity</span>
                    <span className="metric-value">{ecc}</span>
                  </div>
                  <input
                    type="range"
                    min="0"
                    max="0.5"
                    step="0.001"
                    value={ecc}
                    onChange={(e) => setEcc(Number(e.target.value))}
                    className="control-slider"
                  />
                </div>

                <button className="btn btn-accent" onClick={handleApplyOrbit} style={{ width: '100%', marginTop: '4px' }}>
                  <Globe size={14} /> Apply Orbit Parameters
                </button>
              </div>
            )}

            {/* Tab 2: Attitude Controls */}
            {activeTab === 'attitude' && (
              <div style={{ display: 'flex', flexDirection: 'column', gap: '12px' }}>
                <p style={{ fontSize: '0.75rem', color: 'var(--text-secondary)' }}>
                  Set PID pointing targets (-180° to 180°). Closed-loop control aligns spacecraft orientation.
                </p>

                <div>
                  <div className="input-label">
                    <span>Target Roll (°)</span>
                    <span className="metric-value" style={{ color: '#f59e0b' }}>{targetRoll}°</span>
                  </div>
                  <input
                    type="range"
                    min="-180"
                    max="180"
                    step="1"
                    value={targetRoll}
                    onChange={(e) => handleTargetChange(Number(e.target.value), targetPitch, targetYaw)}
                    className="control-slider"
                  />
                </div>

                <div>
                  <div className="input-label">
                    <span>Target Pitch (°)</span>
                    <span className="metric-value" style={{ color: '#f59e0b' }}>{targetPitch}°</span>
                  </div>
                  <input
                    type="range"
                    min="-180"
                    max="180"
                    step="1"
                    value={targetPitch}
                    onChange={(e) => handleTargetChange(targetRoll, Number(e.target.value), targetYaw)}
                    className="control-slider"
                  />
                </div>

                <div>
                  <div className="input-label">
                    <span>Target Yaw (°)</span>
                    <span className="metric-value" style={{ color: '#f59e0b' }}>{targetYaw}°</span>
                  </div>
                  <input
                    type="range"
                    min="-180"
                    max="180"
                    step="1"
                    value={targetYaw}
                    onChange={(e) => handleTargetChange(targetRoll, targetPitch, Number(e.target.value))}
                    className="control-slider"
                  />
                </div>

                <div style={{ borderTop: '1px solid var(--border-color)', paddingTop: '8px', marginTop: '4px' }}>
                  <span style={{ fontSize: '0.75rem', color: 'var(--text-secondary)' }}>Force Orientation (Impulse Test):</span>
                  <div style={{ display: 'flex', gap: '6px', marginTop: '6px' }}>
                    <input
                      type="number"
                      placeholder="Roll"
                      value={forceRoll}
                      onChange={(e) => setForceRoll(Number(e.target.value))}
                      className="control-input"
                    />
                    <input
                      type="number"
                      placeholder="Pitch"
                      value={forcePitch}
                      onChange={(e) => setForcePitch(Number(e.target.value))}
                      className="control-input"
                    />
                    <input
                      type="number"
                      placeholder="Yaw"
                      value={forceYaw}
                      onChange={(e) => setForceYaw(Number(e.target.value))}
                      className="control-input"
                    />
                  </div>
                  <button className="btn" onClick={handleForceAttitude} style={{ width: '100%', marginTop: '6px' }}>
                    Force Current Attitude
                  </button>
                </div>
              </div>
            )}

            {/* Tab 3: Sensor Faults & Noise */}
            {activeTab === 'sensors' && (
              <div style={{ display: 'flex', flexDirection: 'column', gap: '12px' }}>
                {(['imu', 'mag', 'sun', 'camera'] as const).map((s) => (
                  <div key={s} style={{ background: 'rgba(15, 23, 42, 0.5)', padding: '8px', borderRadius: '6px', border: '1px solid var(--border-color)' }}>
                    <div style={{ display: 'flex', justifyContent: 'space-between', alignItems: 'center' }}>
                      <span style={{ fontSize: '0.8rem', fontWeight: 600, textTransform: 'uppercase' }}>{s} Sensor</span>
                      <div style={{ display: 'flex', alignItems: 'center', gap: '8px' }}>
                        <span className={`badge ${sensorHealth[s] ? 'badge-hw' : 'badge-sim'}`} style={{ color: sensorHealth[s] ? '#34d399' : '#f43f5e' }}>
                          {sensorHealth[s] ? 'HEALTHY' : 'FAULT / OFFLINE'}
                        </span>
                        <label className="toggle-switch">
                          <input
                            type="checkbox"
                            checked={sensorHealth[s]}
                            onChange={() => handleSensorFaultToggle(s)}
                          />
                          <span className="toggle-slider" />
                        </label>
                      </div>
                    </div>

                    <div style={{ marginTop: '6px' }}>
                      <div className="input-label" style={{ fontSize: '0.75rem' }}>
                        <span>Noise Std Dev</span>
                        <span>{sensorNoise[s]}</span>
                      </div>
                      <input
                        type="range"
                        min="0"
                        max={s === 'mag' ? '5.0' : '0.1'}
                        step={s === 'mag' ? '0.1' : '0.001'}
                        value={sensorNoise[s]}
                        onChange={(e) => handleSensorNoiseChange(s, Number(e.target.value))}
                        className="control-slider"
                      />
                    </div>
                  </div>
                ))}
              </div>
            )}

            {/* Tab 4: Simulation Execution & ADCS Modes */}
            {activeTab === 'sim' && (
              <div style={{ display: 'flex', flexDirection: 'column', gap: '12px' }}>
                <div style={{ display: 'flex', gap: '8px' }}>
                  {!isPaused ? (
                    <button className="btn btn-accent" onClick={() => handleSimAction('pause')} style={{ flex: 1 }}>
                      <Pause size={14} /> Pause
                    </button>
                  ) : (
                    <button className="btn btn-accent" onClick={() => handleSimAction('start')} style={{ flex: 1 }}>
                      <Play size={14} /> Start
                    </button>
                  )}
                  <button className="btn btn-danger" onClick={() => handleSimAction('reset')} style={{ flex: 1 }}>
                    <RotateCcw size={14} /> Reset
                  </button>
                </div>

                {/* Mode Selector */}
                <div style={{ background: 'rgba(15, 23, 42, 0.5)', padding: '8px', borderRadius: '6px', border: '1px solid var(--border-color)' }}>
                  <span style={{ fontSize: '0.75rem', color: 'var(--text-secondary)', display: 'block', marginBottom: '6px' }}>Control Mode State:</span>
                  <div style={{ display: 'flex', gap: '4px' }}>
                    <button
                      className={`btn ${activeMode === 'DETUMBLE' ? 'btn-danger' : ''}`}
                      style={{ flex: 1, padding: '4px', fontSize: '0.7rem' }}
                      onClick={() => handleModeChange('DETUMBLE')}
                    >
                      DETUMBLE
                    </button>
                    <button
                      className={`btn ${activeMode === 'SAFE' ? 'btn-accent' : ''}`}
                      style={{ flex: 1, padding: '4px', fontSize: '0.7rem' }}
                      onClick={() => handleModeChange('SAFE')}
                    >
                      SAFE
                    </button>
                    <button
                      className={`btn ${activeMode === 'FINE_POINTING' ? 'btn-accent' : ''}`}
                      style={{ flex: 1, padding: '4px', fontSize: '0.7rem' }}
                      onClick={() => handleModeChange('FINE_POINTING')}
                    >
                      FINE POINT
                    </button>
                  </div>
                </div>

                {/* Estimator Selector */}
                <div style={{ background: 'rgba(15, 23, 42, 0.5)', padding: '8px', borderRadius: '6px', border: '1px solid var(--border-color)' }}>
                  <span style={{ fontSize: '0.75rem', color: 'var(--text-secondary)', display: 'block', marginBottom: '6px' }}>Active Estimator:</span>
                  <div style={{ display: 'flex', gap: '4px' }}>
                    <button
                      className={`btn ${activeEstimator === 'complementary' ? 'btn-accent' : ''}`}
                      style={{ flex: 1, padding: '4px', fontSize: '0.75rem' }}
                      onClick={() => handleEstimatorChange('complementary')}
                    >
                      Complementary
                    </button>
                    <button
                      className={`btn ${activeEstimator === 'ekf' ? 'btn-accent' : ''}`}
                      style={{ flex: 1, padding: '4px', fontSize: '0.75rem' }}
                      onClick={() => handleEstimatorChange('ekf')}
                    >
                      Extended Kalman Filter
                    </button>
                  </div>
                </div>

                {/* Performance Metrics Trigger */}
                <div style={{ background: 'rgba(15, 23, 42, 0.5)', padding: '8px', borderRadius: '6px', border: '1px solid var(--border-color)' }}>
                  <div style={{ display: 'flex', justifyContent: 'space-between', alignItems: 'center' }}>
                    <span style={{ fontSize: '0.75rem', fontWeight: 600 }}>Control System Performance</span>
                    <button className="btn" style={{ padding: '2px 8px', fontSize: '0.7rem' }} onClick={handleFetchSummary}>
                      📊 Calculate
                    </button>
                  </div>
                  {telemetrySummary && (
                    <div style={{ fontSize: '0.75rem', marginTop: '6px', color: '#94a3b8', display: 'flex', flexDirection: 'column', gap: '2px' }}>
                      <div>Settling Time: <strong style={{ color: '#38bdf8' }}>{telemetrySummary.settling_time_sec !== null ? `${telemetrySummary.settling_time_sec} s` : 'Not Settled'}</strong></div>
                      <div>Max Overshoot: <strong style={{ color: '#f59e0b' }}>{telemetrySummary.max_overshoot_deg}°</strong></div>
                      <div>Steady-State Error: <strong style={{ color: '#34d399' }}>{telemetrySummary.steady_state_error_deg}°</strong></div>
                    </div>
                  )}
                </div>

                <div>
                  <div className="input-label">
                    <span>Speed Multiplier</span>
                    <span className="metric-value">{speedMult}x</span>
                  </div>
                  <input
                    type="range"
                    min="0.5"
                    max="5.0"
                    step="0.5"
                    value={speedMult}
                    onChange={(e) => handleSpeedMultiplier(Number(e.target.value))}
                    className="control-slider"
                  />
                </div>

                <div style={{ borderTop: '1px solid var(--border-color)', paddingTop: '8px' }}>
                  <span style={{ fontSize: '0.75rem', color: 'var(--text-secondary)', marginBottom: '6px', display: 'block' }}>Quick Disturbance Shortcuts:</span>
                  <div style={{ display: 'flex', flexDirection: 'column', gap: '6px' }}>
                    <button className="btn" onClick={() => handleInjectDisturbance({ roll_err_deg: 25.0, pitch_err_deg: -15.0 })}>
                      💥 Inject +25° Roll Impulse
                    </button>
                    <button className="btn" onClick={() => handleInjectDisturbance({ type: 'torque', axis: [1, 0, 0], magnitude: 0.015 })}>
                      <Zap size={14} /> Inject +0.015 N·m Torque
                    </button>
                  </div>
                </div>
              </div>
            )}
          </div>

          {/* Audit Event Banner */}
          <div className="audit-banner" style={{ marginTop: '16px' }}>
            <ShieldCheck size={14} className="text-cyan-400" />
            <div style={{ flex: 1, overflow: 'hidden', textOverflow: 'ellipsis', whiteSpace: 'nowrap' }}>
              {telemetry?.last_audit_event ? (
                <span>
                  [{typeof telemetry.last_audit_event.timestamp === 'number' ? telemetry.last_audit_event.timestamp.toFixed(1) : '0.0'}s] {telemetry.last_audit_event.action}
                </span>
              ) : (
                <span>Auditable Telemetry Stream Active</span>
              )}
            </div>
          </div>
        </div>

        {/* 3D Telemetry Viewport: 3D Earth Orbit + Live Rotating CubeSat */}
        <div className="col-12 glass-card">
          <div style={{ display: 'flex', justifyContent: 'space-between', alignItems: 'center', marginBottom: '12px' }}>
            <div style={{ display: 'flex', alignItems: 'center', gap: '8px' }}>
              <Globe style={{ color: '#38bdf8' }} size={18} />
              <h3 style={{ fontSize: '1rem', fontWeight: 600 }}>Real-Time 3D Telemetry Viewport (Earth Orbit & Quaternion Rotation)</h3>
            </div>
            <div style={{ display: 'flex', gap: '6px' }}>
              <span className="badge badge-sim">POSITION TELEMETRY</span>
              <span className="badge badge-est">QUATERNION [x,y,z,w]</span>
            </div>
          </div>
          <SatelliteViewport3D telemetry={telemetry} />
        </div>

        {/* Live Chart: Estimation Error over time */}
        <div className="col-6 glass-card">
          <div style={{ display: 'flex', justifyContent: 'space-between', alignItems: 'center', marginBottom: '16px' }}>
            <div style={{ display: 'flex', alignItems: 'center', gap: '8px' }}>
              <Activity style={{ color: '#a855f7' }} size={18} />
              <h3 style={{ fontSize: '1rem', fontWeight: 600 }}>Estimation Error (TRUE − ESTIMATED)</h3>
            </div>
            <span className="badge badge-est">ESTIMATED</span>
          </div>

          <div style={{ width: '100%', height: '220px' }}>
            <ResponsiveContainer>
              <LineChart data={history}>
                <CartesianGrid strokeDasharray="3 3" stroke="#1e293b" />
                <XAxis dataKey="time" stroke="#64748b" tick={{ fontSize: 11 }} />
                <YAxis stroke="#64748b" tick={{ fontSize: 11 }} unit="°" />
                <Tooltip contentStyle={{ background: '#0f172a', borderColor: '#334155' }} />
                <Line type="monotone" dataKey="angular_error" name="Angular Error" stroke="#f43f5e" strokeWidth={2} dot={false} isAnimationActive={false} />
                <Line type="monotone" dataKey="mae" name="MAE" stroke="#a855f7" strokeWidth={2} dot={false} isAnimationActive={false} />
              </LineChart>
            </ResponsiveContainer>
          </div>
        </div>

        {/* Live Chart: Angular Velocity / Gyro Rates */}
        <div className="col-6 glass-card">
          <div style={{ display: 'flex', justifyContent: 'space-between', alignItems: 'center', marginBottom: '16px' }}>
            <div style={{ display: 'flex', alignItems: 'center', gap: '8px' }}>
              <Zap style={{ color: '#10b981' }} size={18} />
              <h3 style={{ fontSize: '1rem', fontWeight: 600 }}>Gyroscope Rates (Hardware IMU)</h3>
            </div>
            <span className="badge badge-hw">HARDWARE</span>
          </div>

          <div style={{ width: '100%', height: '220px' }}>
            <ResponsiveContainer>
              <LineChart data={history}>
                <CartesianGrid strokeDasharray="3 3" stroke="#1e293b" />
                <XAxis dataKey="time" stroke="#64748b" tick={{ fontSize: 11 }} />
                <YAxis stroke="#64748b" tick={{ fontSize: 11 }} unit=" rad/s" />
                <Tooltip contentStyle={{ background: '#0f172a', borderColor: '#334155' }} />
                <Legend wrapperStyle={{ fontSize: '11px' }} />
                <Line type="monotone" dataKey="gyro_x" name="Gyro X" stroke="#38bdf8" strokeWidth={1.5} dot={false} isAnimationActive={false} />
                <Line type="monotone" dataKey="gyro_y" name="Gyro Y" stroke="#10b981" strokeWidth={1.5} dot={false} isAnimationActive={false} />
                <Line type="monotone" dataKey="gyro_z" name="Gyro Z" stroke="#a855f7" strokeWidth={1.5} dot={false} isAnimationActive={false} />
              </LineChart>
            </ResponsiveContainer>
          </div>
        </div>
      </div>
    </div>
  );
};

export default App;
