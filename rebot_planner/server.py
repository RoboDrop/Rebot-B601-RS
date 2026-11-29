import argparse
import json
import signal
import secrets
import time
import threading
import xml.etree.ElementTree as ET
from functools import lru_cache
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from .hardware import Hardware
from .model import HOME, PROFILE, LOWER, ROOT, UPPER, VELOCITY, RobotModel, vector, configure_limits, tool_pose, robot_root
from .planning import plan_sequence
from .planning_worker import PlanningWorker
from .switch_controller import SwitchController
from .jog_stream import JogStream
from .jog import prepare_jog
from .motion import MAX_SPEED, MAX_VELOCITY, JERK, motion_limits


class Application:
    def __init__(self, hardware):
        self.hardware = hardware
        configure_limits((getattr(hardware, "config", None) or {}).get("joint_limits"))
        self.plans = {}
        self.planning_lock = threading.Lock()
        self.held_planner = PlanningWorker()
        self.switch_controller = SwitchController()
        self.jog_preview = None
        self.preview_token = None
        self.preview_lock = threading.Lock()

    @lru_cache(maxsize=3)
    def model(self, obstacles_json):
        return RobotModel(json.loads(obstacles_json), tool=getattr(self.hardware, "tool", "gripper"))

    def retain_plan(self, plan):
        if len(self.plans) >= 8:
            self.plans.pop(next(iter(self.plans)))
        self.plans[plan["id"]] = plan
        return plan

    def post(self, path, data):
        if path == '/api/controller/connect':
            if data:
                raise ValueError('Controller connect takes no options')
            return self.switch_controller.connect()
        if path in ('/api/controller/read', '/api/controller/close'):
            if set(data) != {'token'}:
                raise ValueError('Controller token required')
            return (self.switch_controller.snapshot(data['token']) if path.endswith('/read')
                    else self.switch_controller.close(data['token']))
        if path == '/api/jog/input':
            if set(data) != {'lease', 'direction', 'jog_speed', 'sequence'}:
                raise ValueError('Specify jog lease, direction, speed and input sequence')
            return self.hardware.jog_input(data['lease'], data['direction'], data['jog_speed'], data['sequence'])
        if path == '/api/jog/cancel':
            if set(data) != {'lease', 'sequence'}:
                raise ValueError('Specify jog lease and input sequence')
            return self.hardware.cancel_jog(data['lease'], data['sequence'])
        if path.startswith('/api/jog/preview/'):
            return self.preview_jog(path, data)
        if path == '/api/jog/prepare':
            return self.jog_plan(data)
        if path == "/api/tool":
            if set(data) != {"tool"}:
                raise ValueError("Specify only the installed tool")
            if not self.planning_lock.acquire(blocking=False):
                raise ValueError("Wait for planning to finish before changing tools")
            try:
                state = self.hardware.set_tool(data["tool"])
                self.plans.clear()
                self.model.cache_clear()
                self.held_planner.close()
                return state
            finally:
                self.planning_lock.release()
        if path == "/api/heartbeat":
            return self.hardware.heartbeat(data.get("lease"))
        if path == "/api/stop":
            return self.hardware.stop()
        if path == '/api/release':
            if data != {'confirm': 'RELEASE SUPPORTED ARM'}:
                raise ValueError('Support the arm and explicitly confirm torque release')
            return self.hardware.release()
        if path == '/api/teach/resume':
            if (set(data) != {'confirm', 'lease', 'hold_generation'}
                    or data.get('confirm') != 'RESUME GRAVITY MODE'):
                raise ValueError('Explicitly confirm returning to hand guidance')
            return self.hardware.resume_teaching(data['lease'], data['hold_generation'])
        if path == '/api/teach':
            if data.get('confirm') != 'TEACH ON REBOT' or set(data) != {'confirm', 'obstacles'}:
                raise ValueError('Explicitly confirm motor enable to start gravity teaching')
            if not self.planning_lock.acquire(blocking=False):
                raise ValueError('Wait for planning to finish before teaching')
            try:
                self.plans.clear()
                return self.hardware.teach(data['obstacles'])
            finally:
                self.planning_lock.release()
        if path == "/api/connect":
            return self.hardware.connect()
        if path == "/api/read":
            return self.hardware.read()
        if path == "/api/control-rate":
            if set(data) != {"control_hz"}:
                raise ValueError("Specify only control_hz")
            return self.hardware.set_control_rate(data["control_hz"])
        if path in ("/api/recording/review", "/api/recording/apply",
                    "/api/recording/review-zero", "/api/recording/zero"):
            preparing = path in ("/api/recording/review", "/api/recording/review-zero")
            zero = path in ("/api/recording/review-zero", "/api/recording/zero")
            allowed = ({"joints", "obstacles"} if zero else {"obstacles"}) if preparing else {"id", "confirm"}
            if set(data) - allowed:
                raise ValueError("Unsupported recording setup options")
            confirmation = "ZERO SELECTED MOTORS" if zero else "APPLY RECORDED FULL TRAVEL"
            if not preparing and data.get("confirm") != confirmation:
                raise ValueError("Confirm the recording and physical pose in the dialog before applying")
            if not self.planning_lock.acquire(blocking=False):
                raise ValueError("Wait for planning to finish before applying recorded setup")
            before_config = self.hardware.config
            try:
                self.plans.clear()
                def check_pose(measured, bounded_q, obstacles):
                    model = self.model(json.dumps(obstacles, sort_keys=True, allow_nan=False))
                    for q in (measured, bounded_q):
                        collision = model.collision(q)
                        if collision:
                            raise ValueError("Current pose collides: " + collision +
                                ". Setup can be saved; move the supported arm clear before planning.")
                if preparing:
                    obstacles = data.get("obstacles", [])
                    if zero and "joints" not in data:
                        raise ValueError("Choose joints to zero")
                    return self.hardware.prepare_recorded_setup(
                        lambda measured, bounded_q: check_pose(measured, bounded_q, obstacles),
                        obstacles, data["joints"] if zero else None)
                return self.hardware.apply_recorded_setup(data.get("id"), "zero" if zero else "limits", check_pose)
            finally:
                try:
                    # Rejected requests during execution must not destroy
                    # native geometry or disturb the live planning worker.
                    if self.hardware.config is not before_config:
                        configure_limits((self.hardware.config or {}).get("joint_limits"))
                        if hasattr(self.model, "cache_clear"):
                            self.model.cache_clear()
                        self.held_planner.close()
                finally:
                    self.planning_lock.release()
        if path == "/api/disconnect":
            return self.hardware.disconnect()
        if path == "/api/recording/start":
            if not self.planning_lock.acquire(blocking=False):
                raise ValueError("Wait for planning to finish before recording")
            try:
                self.plans.clear()
                return self.hardware.start_recording()
            finally:
                self.planning_lock.release()
        if path == "/api/recording/stop":
            return self.hardware.stop_recording()
        if path == "/api/recording/mark":
            return self.hardware.mark_recording(data.get("joint"), data.get("endpoint"))
        if path in ("/api/execute", "/api/continue"):
            if data.get("confirm") != "EXECUTE ON REBOT":
                raise ValueError("Confirm the physical run in the app")
            plan = self.plans.get(data.get("plan_id"))
            if not plan:
                raise ValueError("Plan expired. Plan the sequence again.")
            allowed = {"plan_id", "confirm", "lease"} if path == "/api/continue" else {
                "plan_id", "confirm", "max_run_seconds"}
            if set(data) - allowed:
                raise ValueError("Unsupported execution options")
            if plan.get("simulation_only"):
                raise ValueError("Simulation-only plans cannot execute on physical hardware")
            if not self.planning_lock.acquire(blocking=False):
                raise ValueError("Wait for planning to finish before physical execution")
            try:
                if path == "/api/continue":
                    return self.hardware.continue_plan(plan, data.get("lease"))
                if "max_run_seconds" in data:
                    return self.hardware.execute(plan, max_run_seconds=data["max_run_seconds"])
                return self.hardware.execute(plan)
            finally:
                self.planning_lock.release()
        if path not in ("/api/plan", "/api/pose", "/api/ik", "/api/ik-pose"):
            raise ValueError("Unknown API endpoint")
        held_planning = path == "/api/plan" and data.get("start_source") == "held"
        if held_planning and self.hardware.jog_session:
            raise ValueError('Use the controller jog planner during jogging')
        if (getattr(self.hardware, "phase", None) in ("preparing", "running", "holding", "stopping", "recording", 'teaching', 'teaching_transition', 'support_hold')
                and not (held_planning and self.hardware.phase == "holding")):
            raise ValueError("Pause planning while hardware is active")
        if not self.planning_lock.acquire(blocking=False):
            raise ValueError(
                "Planner is busy; try again when the current request completes"
            )
        try:
            tool = getattr(self.hardware, "tool", "gripper")
            if data.get("tool", tool) != tool:
                raise ValueError("Project tool differs from the installed tool. Select the matching tool in Settings while disconnected.")
            data = {**data, "tool": tool}
            if held_planning:
                # Branch before creating/accessing ANY parent-process geometry.
                # Tesseract native calls can hold the GIL and starve CAN output.
                state = self.hardware.held_state(data.get("lease"))
                generation = state["hold_generation"]
                start = list(state["hold_target"])

                def check_held_session():
                    current = self.hardware.held_state(data.get("lease"))
                    if current["hold_generation"] != generation or current["hold_target"] != start:
                        raise ValueError("Held execution changed during planning; capture again")

                payload = {key: value for key, value in data.items() if key != "lease"}
                payload.update(start=start)
                plan = self.held_planner.plan(payload, list(state["measured"]),
                                              timeout=45, check_state=check_held_session)
                check_held_session()
                plan.update(start_source="held", hold_generation=generation,
                            measured_start=list(state["measured"]))
                return self.retain_plan(plan)
            model = self.model(
                json.dumps(data.get("obstacles", []), sort_keys=True, allow_nan=False)
            )
            if path == "/api/pose":
                q = tool_pose(data.get("q"), tool)
                return {"tcp": model.tcp(q), "pose": model.tcp_pose(q, data.get("tool_offset")), "collision": model.collision(q)}
            if path == "/api/ik":
                return {"q": model.ik(data.get("target"), tool_pose(data.get("seed"), tool))}
            if path == "/api/ik-pose":
                return {"q": model.ik_pose(data.get("target"), tool_pose(data.get("seed"), tool), data.get("tool_offset"))}
            source = data.get("start_source", "editor")
            if source not in ("editor", "live"):
                raise ValueError("Unknown plan start source")
            if source == "live":
                state = self.hardware.read()
                if state.get("pose_warning"):
                    raise ValueError(state["pose_warning"])
                if not state["calibrated"] or state["actual"] is None:
                    raise ValueError(
                        "Verify the hardware profile before planning from the robot"
                    )
                if state["phase"] != "ready" or any(state["motor_states"]):
                    raise ValueError(
                        "Stop the active robot run before planning a new sequence"
                    )
                # Boundary projection is for planning only. Check the original
                # measured geometry too; a tolerated overrun is no collision waiver.
                measured = state.get("measured")
                if measured is not None:
                    collision = model.collision(measured)
                    if collision:
                        raise ValueError("Live pose collision: " + collision)
                # Saved poses are targets, not the robot's starting position.
                # Read the start here so stale browser telemetry cannot choose it.
                data = {**data, "start": list(state["actual"])}
            plan = plan_sequence(data, model)
            plan["start_source"] = source
            return self.retain_plan(plan)
        finally:
            self.planning_lock.release()

    def jog_plan(self, data):
        if set(data) != {'tool', 'obstacles'}:
            raise ValueError('Invalid controller jog options')
        if data['tool'] != self.hardware.tool:
            raise ValueError('Match the project and installed tool before jogging')
        if not self.planning_lock.acquire(blocking=False):
            raise ValueError('Planner is busy; wait before jogging')
        try:
            if self.hardware.phase != 'ready':
                raise ValueError('Finish the active robot session before jogging')
            state = self.hardware.read()
            generation = self.hardware.setup_generation
            if (not state['calibrated'] or not state['allowed'] or state['pose_warning']
                    or any(state['motor_states'])):
                raise ValueError('Jogging requires a ready, calibrated robot with physical execution enabled')
            plan = prepare_jog(state['actual'], data['tool'], data['obstacles'])
            if self.hardware.setup_generation != generation or self.hardware.phase != 'ready':
                raise ValueError('Robot session changed during jog preparation')
            plan.update(jog=True, start_source='live', jog_setup_generation=generation)
            return self.retain_plan(plan)
        finally:
            self.planning_lock.release()

    def preview_jog(self, path, data):
        with self.preview_lock:
            return self._preview_jog(path, data)

    def _preview_jog(self, path, data):
        if path == '/api/jog/preview/start':
            if set(data) != {'tool', 'start', 'obstacles'}:
                raise ValueError('Specify preview tool, start pose and obstacles')
            if data['tool'] != self.hardware.tool or self.hardware.phase not in ('ready', 'disconnected'):
                raise ValueError('Match the installed tool and finish active robot control before previewing')
            if not self.planning_lock.acquire(blocking=False):
                raise ValueError('Planner is busy')
            try:
                if self.jog_preview:
                    self.jog_preview.close()
                start = tool_pose(data['start'], data['tool'])
                self.jog_preview = JogStream(start, data['tool'], data['obstacles'], idle_timeout=5)
                self.preview_token = secrets.token_urlsafe(24)
                return {'token': self.preview_token, 'simulation_only': True,
                        'q': start.tolist(), **self.jog_preview.status()}
            finally:
                self.planning_lock.release()
        expected = {'token', 'direction', 'jog_speed', 'sequence'} if path.endswith('/input') else {'token'}
        if set(data) != expected or not self.preview_token or not secrets.compare_digest(data.get('token') or '', self.preview_token):
            raise ValueError('Preview belongs to a different controller dialog')
        if path == '/api/jog/preview/close':
            self.jog_preview.close()
            self.jog_preview = self.preview_token = None
            return {'closed': True}
        if path == '/api/jog/preview/input':
            self.jog_preview.update(data['direction'], data['jog_speed'], data['sequence'])
        elif path != '/api/jog/preview/read':
            raise ValueError('Unknown preview endpoint')
        state, _ = self.jog_preview.sample(time.monotonic())
        return {'q': state[0].tolist(), 'simulation_only': True, **self.jog_preview.status()}


def handler(application):
    class Handler(SimpleHTTPRequestHandler):
        def __init__(self, *args, **kwargs):
            super().__init__(*args, directory=str(ROOT / "dist"), **kwargs)

        def log_request(self, code="-", size="-"):
            # Routine polling must not grow the server log indefinitely.
            if str(code) == "200" and self.path in ("/api/status", "/api/heartbeat", "/api/controller/read", "/api/jog/input", "/api/jog/preview/input", "/api/jog/preview/read"):
                return
            super().log_request(code, size)

        def json(self, status, payload):
            raw = json.dumps(payload, allow_nan=False).encode()
            self.send_response(status)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(raw)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(raw)

        def allowed_hosts(self):
            return {f"{host}:{port}" for host in ("127.0.0.1", "localhost")
                             for port in (8776, 5178, self.server.server_port)}

        def do_GET(self):
            if self.headers.get("Host") not in self.allowed_hosts():
                return self.json(403, {"error": "Host is not allowed"})
            if self.path == "/api/robot/wingman.urdf":
                raw = ET.tostring(robot_root("wingman"), encoding="utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "application/xml")
                self.send_header("Content-Length", str(len(raw)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(raw)
                return
            if self.path == "/api/config":
                return self.json(
                    200,
                    {
                        "home": (PROFILE["home_reference"]["q"]
                                 if getattr(application.hardware, "tool", "gripper") == PROFILE.get("home_reference", {}).get("tool") else HOME),
                        "home_reference": PROFILE.get("home_reference"),
                        "lower": LOWER.tolist(),
                        "upper": UPPER.tolist(),
                        "velocity": VELOCITY.tolist(),
                        "max_speed": MAX_SPEED,
                        "max_velocity": MAX_VELOCITY.tolist(),
                        "max_acceleration": motion_limits(MAX_SPEED)[1].tolist(),
                        "max_jerk": motion_limits(MAX_SPEED)[2].tolist(),
                        "jerk": JERK.tolist(),
                        "hardware": application.hardware.status(),
                        "model": "B601-RS",
                        "units": "rad / m",
                    },
                )
            if self.path == "/api/status":
                return self.json(200, application.hardware.refresh())
            if self.path == "/api/hardware/diagnostics":
                try:
                    return self.json(200, application.hardware.diagnostics())
                except (ValueError, RuntimeError) as exc:
                    return self.json(400, {"error": str(exc)})
            if self.path == "/api/trace":
                return self.json(200, application.hardware.motion_trace())
            if self.path == "/api/recording/summary":
                try:
                    return self.json(200, application.hardware.survey_snapshot())
                except ValueError as exc:
                    return self.json(400, {"error": str(exc)})
            if self.path == "/api/recording/download":
                if not application.hardware.survey:
                    return self.json(404, {"error": "No joint recording available"})
                survey = application.hardware.survey
                path = survey.path
                # Stream a fixed-length snapshot of the append-only file.
                with path.open("rb") as recording:
                    with survey.lock:
                        size = path.stat().st_size
                    self.send_response(200)
                    self.send_header("Content-Type", "application/x-ndjson")
                    self.send_header("Content-Disposition", f'attachment; filename="{path.name}"')
                    self.send_header("Content-Length", str(size))
                    self.end_headers()
                    remaining = size
                    while remaining:
                        chunk = recording.read(min(65536, remaining))
                        if not chunk:
                            break
                        self.wfile.write(chunk)
                        remaining -= len(chunk)
                return
            if self.path.startswith("/api/"):
                return self.json(404, {"error": "Unknown API endpoint"})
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
            hosts = self.allowed_hosts()
            if origin and origin not in {"http://" + host for host in hosts}:
                return self.json(403, {"error": "Origin is not allowed"})
            if self.headers.get("Host") not in hosts:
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
    parser.add_argument('--gravity-profile', type=Path,
                        help='Optional installed-load override; defaults to the estimated bare-Wingman model. Never enables motors on launch')
    parser.add_argument("--port", type=int, default=8776, help="Loopback HTTP port (default 8776)")
    args = parser.parse_args()
    if args.allow_physical_execution and not args.hardware:
        parser.error("--hardware is required for execution")
    hw = Hardware(args.hardware, args.allow_physical_execution, gravity_profile_path=args.gravity_profile or 'auto')
    app = Application(hw)
    server = ThreadingHTTPServer(("127.0.0.1", args.port), handler(app))

    def stop(*_):
        hw.stop()
        threading.Thread(target=server.shutdown, daemon=True).start()

    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    print(f"Rebot Motion Studio: http://127.0.0.1:{server.server_port}", flush=True)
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
        app.held_planner.close()
        app.switch_controller.close()
        if app.jog_preview:
            app.jog_preview.close()
        server.server_close()


if __name__ == "__main__":
    main()
