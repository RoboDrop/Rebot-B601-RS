import argparse
import json
import signal
import threading
from functools import lru_cache
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from .hardware import Hardware
from .model import HOME, LOWER, ROOT, UPPER, VELOCITY, RobotModel, vector
from .planning import plan_sequence
from .motion import MAX_SPEED, MAX_VELOCITY, JERK


class Application:
    def __init__(self, hardware):
        self.hardware = hardware
        self.plans = {}
        self.planning_lock = threading.Lock()

    @lru_cache(maxsize=3)
    def model(self, obstacles_json):
        return RobotModel(json.loads(obstacles_json))

    def post(self, path, data):
        if path == "/api/heartbeat":
            return self.hardware.heartbeat(data.get("lease"))
        if path == "/api/stop":
            return self.hardware.stop()
        if path == "/api/connect":
            return self.hardware.connect()
        if path == "/api/read":
            return self.hardware.read()
        if path == "/api/disconnect":
            return self.hardware.disconnect()
        if path == "/api/execute":
            if data.get("confirm") != "EXECUTE ON REBOT":
                raise ValueError("Confirm the physical run in the app")
            plan = self.plans.get(data.get("plan_id"))
            if not plan:
                raise ValueError("Plan expired. Plan the sequence again.")
            return self.hardware.execute(plan)
        if path not in ("/api/plan", "/api/pose", "/api/ik"):
            raise ValueError("Unknown API endpoint")
        if not self.planning_lock.acquire(blocking=False):
            raise ValueError(
                "Planner is busy; try again when the current request completes"
            )
        try:
            model = self.model(
                json.dumps(data.get("obstacles", []), sort_keys=True, allow_nan=False)
            )
            if path == "/api/pose":
                q = vector(data.get("q"))
                return {"tcp": model.tcp(q), "collision": model.collision(q)}
            if path == "/api/ik":
                return {"q": model.ik(data.get("target"), data.get("seed"))}
            source = data.get("start_source", "editor")
            if source not in ("editor", "live"):
                raise ValueError("Unknown plan start source")
            if source == "live":
                state = self.hardware.read()
                if not state["calibrated"] or state["actual"] is None:
                    raise ValueError(
                        "Verify the hardware profile before planning from the robot"
                    )
                if state["phase"] != "ready" or any(state["motor_states"]):
                    raise ValueError(
                        "Stop the active robot run before planning a new sequence"
                    )
                # Saved poses are targets, not the robot's starting position.
                # Read the start here so stale browser telemetry cannot choose it.
                data = {**data, "start": list(state["actual"])}
            plan = plan_sequence(data, model)
            plan["start_source"] = source
            if len(self.plans) >= 8:
                self.plans.pop(next(iter(self.plans)))
            self.plans[plan["id"]] = plan
            return plan
        finally:
            self.planning_lock.release()


def handler(application):
    class Handler(SimpleHTTPRequestHandler):
        def __init__(self, *args, **kwargs):
            super().__init__(*args, directory=str(ROOT / "dist"), **kwargs)

        def json(self, status, payload):
            raw = json.dumps(payload, allow_nan=False).encode()
            self.send_response(status)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(raw)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(raw)

        def do_GET(self):
            if self.path == "/api/config":
                return self.json(
                    200,
                    {
                        "home": HOME,
                        "lower": LOWER.tolist(),
                        "upper": UPPER.tolist(),
                        "velocity": VELOCITY.tolist(),
                        "max_speed": MAX_SPEED,
                        "max_velocity": MAX_VELOCITY.tolist(),
                        "jerk": JERK.tolist(),
                        "hardware": application.hardware.status(),
                        "model": "B601-RS",
                        "units": "rad / m",
                    },
                )
            if self.path == "/api/status":
                return self.json(200, application.hardware.refresh())
            if self.path == "/api/trace":
                return self.json(200, application.hardware.motion_trace())
            if not (ROOT / "dist/index.html").exists():
                return self.json(
                    503,
                    {
                        "error": "Build the interface with npm run build, or use npm run dev"
                    },
                )
            super().do_GET()

        def do_POST(self):
            # Same-origin only: do not allow arbitrary websites to operate local hardware.
            origin = self.headers.get("Origin")
            if origin and origin not in (
                "http://127.0.0.1:8776",
                "http://localhost:8776",
                "http://127.0.0.1:5178",
                "http://localhost:5178",
            ):
                return self.json(403, {"error": "Origin is not allowed"})
            if self.headers.get("Host") not in (
                "127.0.0.1:8776",
                "localhost:8776",
                "127.0.0.1:5178",
                "localhost:5178",
            ):
                return self.json(403, {"error": "Host is not allowed"})
            if self.headers.get("Content-Type", "").split(";")[0] != "application/json":
                return self.json(415, {"error": "JSON required"})
            try:
                length = int(self.headers.get("Content-Length", "0"))
                if not 0 < length <= 1_000_000:
                    raise ValueError("Request size is invalid")
                data = json.loads(self.rfile.read(length))
                if not isinstance(data, dict):
                    raise ValueError("Expected a JSON object")
                result = application.post(self.path, data)
                self.json(200, result)
            except (ValueError, TypeError, KeyError) as exc:
                self.log_message("Rejected %s: %s", self.path, str(exc))
                self.json(400, {"error": str(exc)})
            except Exception as exc:
                self.json(500, {"error": str(exc)})

    return Handler


def main():
    parser = argparse.ArgumentParser(description="Rebot local sequence planner")
    parser.add_argument(
        "--hardware",
        type=Path,
        help="Hardware configuration file; connection remains explicit in the UI",
    )
    parser.add_argument("--allow-physical-execution", action="store_true")
    args = parser.parse_args()
    if args.allow_physical_execution and not args.hardware:
        parser.error("--hardware is required for execution")
    hw = Hardware(args.hardware, args.allow_physical_execution)
    app = Application(hw)
    server = ThreadingHTTPServer(("127.0.0.1", 8776), handler(app))

    def stop(*_):
        hw.stop()
        threading.Thread(target=server.shutdown, daemon=True).start()

    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    print("Rebot Motion Studio: http://127.0.0.1:8776", flush=True)
    print(
        "Physical execution "
        + (
            "enabled by launch flag; requires verified calibration and UI confirmation"
            if args.allow_physical_execution
            else "disabled"
        ),
        flush=True,
    )
    try:
        server.serve_forever()
    finally:
        hw.shutdown()
        server.server_close()


if __name__ == "__main__":
    main()
