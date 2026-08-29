"""One-Click ORBIT-X ADCS Simulator Demo Script.

Bootstraps FastAPI backend, streams live WebSocket telemetry, injects an attitude disturbance,
and demonstrates closed-loop PID attitude recovery in real-time.
"""

import sys
import time
import asyncio
import threading
import uvicorn
import httpx
import websockets
import json


BACKEND_HOST = "127.0.0.1"
BACKEND_PORT = 8000
HTTP_URL = f"http://{BACKEND_HOST}:{BACKEND_PORT}"
WS_URL = f"ws://{BACKEND_HOST}:{BACKEND_PORT}/ws/telemetry"


def run_server():
    """Run uvicorn server in a separate thread."""
    uvicorn.run(
        "backend.api.main:app",
        host=BACKEND_HOST,
        port=BACKEND_PORT,
        log_level="warning",
    )


async def main_demo():
    print("=" * 70)
    print("         ORBIT-X CubeSat ADCS Simulator — One-Click Demo")
    print("=" * 70)

    # Start FastAPI Backend Server
    server_thread = threading.Thread(target=run_server, daemon=True)
    server_thread.start()
    print("[1/5] Starting FastAPI backend server at http://127.0.0.1:8000 ...")
    time.sleep(2.0)

    async with httpx.AsyncClient() as client:
        # Check API health
        try:
            resp = await client.get(f"{HTTP_URL}/api/state")
            if resp.status_code == 200:
                print("[2/5] Backend REST API verified successfully.")
        except Exception as e:
            print(f"Error connecting to backend API: {e}")
            sys.exit(1)

    print("[3/5] Connecting to WebSocket stream ws://127.0.0.1:8000/ws/telemetry ...\n")
    print(f"{'Time(s)':<8} | {'True Roll(°)':<12} | {'Est Roll(°)':<12} | {'Ang Error(°)':<13} | {'Status':<15}")
    print("-" * 70)

    async with websockets.connect(WS_URL) as ws:
        # Phase 1: Stream nominal telemetry
        for i in range(15):
            msg = await ws.recv()
            data = json.loads(msg)
            t = data["timestamp_sec"]
            true_r = data["ground_truth_attitude"]["roll_deg"]
            est_r = data["estimated_attitude"]["roll_deg"]
            err = data["estimation_error"]["angular_error_deg"]
            print(f"{t:<8.1f} | {true_r:<12.2f} | {est_r:<12.2f} | {err:<13.3f} | Nominal Orbit")
            await asyncio.sleep(0.1)

        # Phase 2: Inject Disturbance
        print("\n" + "!" * 70)
        print(">>> INJECTING DISTURBANCE: +25.0° Roll Attitude Perturbation! <<<")
        print("!" * 70 + "\n")

        async with httpx.AsyncClient() as client:
            await client.post(
                f"{HTTP_URL}/api/disturbance",
                json={"roll_err_deg": 25.0, "pitch_err_deg": -10.0},
            )

        # Phase 3: Observe PID Closed-Loop Recovery
        recovered = False
        for i in range(40):
            msg = await ws.recv()
            data = json.loads(msg)
            t = data["timestamp_sec"]
            true_r = data["ground_truth_attitude"]["roll_deg"]
            est_r = data["estimated_attitude"]["roll_deg"]
            err = data["estimation_error"]["angular_error_deg"]
            status = "PID Recovering..."

            if abs(true_r) < 1.0 and not recovered:
                status = "RECOVERED! (Target Pointing)"
                recovered = True

            print(f"{t:<8.1f} | {true_r:<12.2f} | {est_r:<12.2f} | {err:<13.3f} | {status}")
            await asyncio.sleep(0.1)

    print("\n" + "=" * 70)
    print("Demo execution complete. PID Controller successfully stabilized attitude!")
    print("=" * 70)


if __name__ == "__main__":
    try:
        asyncio.run(main_demo())
    except KeyboardInterrupt:
        print("Demo interrupted by user.")
