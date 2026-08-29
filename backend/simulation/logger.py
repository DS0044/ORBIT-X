"""Telemetry Logger & Persistence Store for ORBIT-X.

Provides SQLite persistence for simulation tick history, CSV export,
and control-systems performance metrics (settling time, overshoot, steady-state error).
"""

import sqlite3
import csv
import io
import json
import logging
from typing import Dict, Any
import numpy as np

logger = logging.getLogger("ORBIT-X.logger")


class TelemetryLogger:
    """SQLite-backed time-series persistence store for ADCS telemetry."""

    def __init__(self, db_path: str = "telemetry.db"):
        self.db_path = db_path
        self._init_db()

    def _get_connection(self) -> sqlite3.Connection:
        conn = sqlite3.connect(self.db_path)
        conn.row_factory = sqlite3.Row
        return conn

    def _init_db(self) -> None:
        with self._get_connection() as conn:
            conn.execute("""
                CREATE TABLE IF NOT EXISTS telemetry_records (
                    id INTEGER PRIMARY KEY AUTOINCREMENT,
                    timestamp_sec REAL,
                    mode TEXT,
                    active_estimator TEXT,
                    true_roll REAL,
                    true_pitch REAL,
                    true_yaw REAL,
                    est_roll REAL,
                    est_pitch REAL,
                    est_yaw REAL,
                    angular_error_deg REAL,
                    mae_deg REAL,
                    cmd_tx REAL,
                    cmd_ty REAL,
                    cmd_tz REAL,
                    app_tx REAL,
                    app_ty REAL,
                    app_tz REAL,
                    raw_json TEXT
                );
            """)

    def clear(self) -> None:
        """Clear all stored telemetry records."""
        with self._get_connection() as conn:
            conn.execute("DELETE FROM telemetry_records;")

    def log_tick(self, snapshot: Dict[str, Any]) -> None:
        """Log one simulation tick snapshot into SQLite database."""
        try:
            t = snapshot.get("timestamp_sec", 0.0)
            mode = snapshot.get("mode", "UNKNOWN")
            est = snapshot.get("active_estimator", "UNKNOWN")
            gt = snapshot.get("ground_truth_attitude", {})
            est_att = snapshot.get("estimated_attitude", {})
            err = snapshot.get("estimation_error", {})
            ctrl = snapshot.get("control", {})

            cmd_t = ctrl.get("commanded_torque_nm", [0.0, 0.0, 0.0])
            app_t = ctrl.get("applied_torque_nm", [0.0, 0.0, 0.0])

            with self._get_connection() as conn:
                conn.execute(
                    """
                    INSERT INTO telemetry_records (
                        timestamp_sec, mode, active_estimator,
                        true_roll, true_pitch, true_yaw,
                        est_roll, est_pitch, est_yaw,
                        angular_error_deg, mae_deg,
                        cmd_tx, cmd_ty, cmd_tz,
                        app_tx, app_ty, app_tz,
                        raw_json
                    ) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?);
                    """,
                    (
                        t, mode, est,
                        gt.get("roll_deg", 0.0), gt.get("pitch_deg", 0.0), gt.get("yaw_deg", 0.0),
                        est_att.get("roll_deg", 0.0), est_att.get("pitch_deg", 0.0), est_att.get("yaw_deg", 0.0),
                        err.get("angular_error_deg", 0.0), err.get("mae_deg", 0.0),
                        cmd_t[0], cmd_t[1], cmd_t[2],
                        app_t[0], app_t[1], app_t[2],
                        json.dumps(snapshot),
                    ),
                )
        except Exception as e:
            logger.error(f"Failed to log telemetry tick: {e}")

    def export_csv(self) -> str:
        """Export all recorded telemetry records as a formatted CSV string."""
        output = io.StringIO()
        writer = csv.writer(output)
        writer.writerow([
            "timestamp_sec", "mode", "active_estimator",
            "true_roll_deg", "true_pitch_deg", "true_yaw_deg",
            "est_roll_deg", "est_pitch_deg", "est_yaw_deg",
            "angular_error_deg", "mae_deg",
            "cmd_torque_x_nm", "cmd_torque_y_nm", "cmd_torque_z_nm",
            "app_torque_x_nm", "app_torque_y_nm", "app_torque_z_nm",
        ])
        with self._get_connection() as conn:
            cursor = conn.execute("""
                SELECT timestamp_sec, mode, active_estimator,
                       true_roll, true_pitch, true_yaw,
                       est_roll, est_pitch, est_yaw,
                       angular_error_deg, mae_deg,
                       cmd_tx, cmd_ty, cmd_tz,
                       app_tx, app_ty, app_tz
                FROM telemetry_records
                ORDER BY id ASC;
            """)
            for row in cursor.fetchall():
                writer.writerow(list(row))
        return output.getvalue()

    def get_summary_metrics(self) -> Dict[str, Any]:
        """Compute control system performance metrics (settling time, overshoot, steady state error)."""
        with self._get_connection() as conn:
            cursor = conn.execute("""
                SELECT timestamp_sec, angular_error_deg
                FROM telemetry_records
                ORDER BY id ASC;
            """)
            rows = cursor.fetchall()

        if not rows:
            return {
                "sample_count": 0,
                "total_duration_sec": 0.0,
                "settling_time_sec": None,
                "max_overshoot_deg": 0.0,
                "steady_state_error_deg": 0.0,
                "peak_angular_error_deg": 0.0,
            }

        times = np.array([r["timestamp_sec"] for r in rows])
        errors = np.array([r["angular_error_deg"] for r in rows])

        t_start = times[0]
        num_tail = max(5, int(len(errors) * 0.1))
        steady_state_err = float(np.mean(errors[-num_tail:]))

        tolerance = max(2.0, steady_state_err + 1.0)
        exceeded_indices = np.where(errors > tolerance)[0]
        if len(exceeded_indices) > 0:
            last_exceeded_idx = exceeded_indices[-1]
            if last_exceeded_idx < len(times) - 1:
                settling_time = round(float(times[last_exceeded_idx + 1] - t_start), 3)
            else:
                settling_time = None
        else:
            settling_time = 0.0

        max_err = float(np.max(errors))
        max_overshoot = round(max(0.0, max_err - steady_state_err), 4)

        return {
            "sample_count": len(rows),
            "total_duration_sec": round(float(times[-1] - t_start), 3),
            "settling_time_sec": settling_time,
            "max_overshoot_deg": max_overshoot,
            "steady_state_error_deg": round(steady_state_err, 4),
            "peak_angular_error_deg": round(max_err, 4),
        }
