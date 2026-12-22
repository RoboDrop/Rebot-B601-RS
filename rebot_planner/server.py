import argparse
import json
import signal
import threading
import xml.etree.ElementTree as ET
from functools import lru_cache
from http.server import SimpleHTTPRequestHandler
from pathlib import Path

from .hardware import ADAPTER_CHECK_S, Hardware, geometry_pose, LIVE_SUPPORT_REQUIRED
from .model import HOME, PROFILE, LOWER, ROOT, UPPER, VELOCITY, RobotModel, vector, configure_limits, tool_pose, robot_root
from .planning import plan_sequence
from .request_pool import RequestPool, READ_TIMEOUT_S, SEND_TIMEOUT_S
from .force_guard import RATED_NM
from .planning_worker import PlanningWorker, shared_collision_pool
from .switch_controller import SwitchController
from .jog import prepare_jog
from .motion import MAX_SPEED, MAX_VELOCITY, JERK, motion_limits
from .tool_loads import tool_scene, tool_context, validate_context, same_installed_tool, require_carried_load
from .model import coupling_transform, tool_preview
import numpy as np


POWERED_PHASES = ("preparing", "running", "holding", "stopping", "recording",
                  "teaching", "teaching_transition", "support_hold")

class Application:
    def __init__(self, hardware):
        self.hardware = hardware
        configure_limits((getattr(hardware, "config", None) or {}).get("joint_limits"))
        self.plans = {}
        self.planning_lock = threading.Lock()
        self.held_planner = PlanningWorker()
        self.switch_controller = SwitchController()

    @lru_cache(maxsize=3)
    def model(self, scene_json):
        return RobotModel(tool=getattr(self.hardware, "tool", "gripper"), tool_scene=json.loads(scene_json))

    def clear_geometry(self):
        # Rendering uses the isolated worker even while the planner is locked.
        # Let an in-flight model read finish before closing its reply pipe.
        if hasattr(self.model, "cache_clear"):
            self.model.cache_clear()
        with self.held_planner.lock:
            self.held_planner.close()

    def retain_plan(self, plan):
        if len(self.plans) >= 8:
            self.plans.pop(next(iter(self.plans)))
        self.plans[plan["id"]] = plan
        return plan

    def bind_tool_plan(self, plan):
        """Bind a checked scene to its wrist load without replacing geometry."""
        scene = plan.get('tool_scene')
        context = tool_context(plan['tool'], scene)
        if not plan.get('pose_tools') and not same_installed_tool(context, tool_context(self.hardware.tool, self.hardware.tool_scene)):
            return
        if scene is not None or plan.get("dock_protocol"):
            require_carried_load(scene)
            if not plan.get('load_analysis', {}).get('ready'):
                raise ValueError('Install the isolated physics environment before planning loaded playback')
            profile = self.hardware.gravity_profile
            if profile:
                peaks = plan['load_analysis']['report']['sampled_peak_effort'][:6]
                static = plan['load_analysis']['report']['sampled_peak_gravity_nm']
                if np.any(np.abs(static) > profile['max_effort_nm']):
                    raise ValueError('Static gravity exceeds the existing support envelope; slowing cannot resolve this load and pose')
                if np.any(np.abs(peaks) > RATED_NM):
                    raise ValueError('Estimated trajectory effort exceeds rated motor torque. Reduce motion speed; static overload requires a lighter load or another pose.')
        self.hardware.bind_tool_plan(plan)
        plan['simulation_only'] = False

    def post(self, path, data):
        if path in ('/api/tool-scene/model', '/api/tool-scene/transition'):
            if path.endswith('/transition') and self.hardware.phase not in ('disconnected', 'ready'):
                raise ValueError('Finish the active robot session before editing the tool model')
            scene = tool_scene(data.get('tool_scene'), data.get('tool'))
            if scene is None:
                raise ValueError('Specify a removable-tool scene')
            if path.endswith('/model'):
                # A read-only rendering query, including while a retained run
                # changes tools. Native geometry remains outside the CAN process.
                return self.held_planner.plan({'_query': 'tool-model', 'tool': data['tool'],
                    'tool_scene': scene, 'q': scene['dock']['q']}, scene['dock']['q'])
            if path.endswith('/transition'):
                if self.hardware.phase != 'disconnected':
                    raise ValueError('Preview tool transfer requires a disconnected simulation session')
                if data.get('confirm') != 'TRANSFER IN PREVIEW' or data.get('attachment') not in ('docked', 'attached'):
                    raise ValueError('Explicit preview transfer confirmation required')
                if not self.planning_lock.acquire(blocking=False):
                    raise ValueError('Wait for planning before transferring the tool')
                try:
                    actual = coupling_transform(tool_pose(data.get('q'), 'wingman'))
                    dock = coupling_transform(scene['dock']['q'])
                    if not np.allclose(actual, dock, rtol=0, atol=1e-7):
                        raise ValueError('Load the saved docking pose before transferring; the model must not jump')
                    scene['attachment'] = data['attachment']
                    self.plans.clear()
                    self.clear_geometry()
                finally:
                    self.planning_lock.release()
            return tool_preview(scene)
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
        if path == '/api/jog/history':
            if set(data) != {'lease', 'action', 'jog_speed', 'sequence'}:
                raise ValueError('Specify jog lease, history action, speed and input sequence')
            return self.hardware.jog_history(data['lease'], data['action'], data['jog_speed'], data['sequence'])
        if path == '/api/jog/prepare':
            return self.jog_plan(data)
        # Live sessions: no planning_lock (halt, guide and keepalives must never wait
        # for the planner); live moves are planned in the session's own jog worker.
        if path == '/api/live/run':
            if set(data) not in ({'lease', 'sequence', 'items', 'jog_speed'},
                                 {'lease', 'sequence', 'items', 'jog_speed', 'backoff_mm'}):
                raise ValueError('Specify live lease, input sequence, items and speed')
            return self.hardware.live_run(data['lease'], data['sequence'], data['items'], data['jog_speed'],
                                          data.get('backoff_mm'))
        if path == '/api/live/halt':
            if set(data) != {'lease', 'sequence'}:
                raise ValueError('Specify live lease and input sequence')
            return self.hardware.live_halt(data['lease'], data['sequence'])
        if path == '/api/live/guide':
            if set(data) != {'lease', 'sequence', 'on'}:
                raise ValueError('Specify live lease, input sequence and on')
            return self.hardware.live_guide_request(data['lease'], data['sequence'], data['on'])
        if path == '/api/live/recording':
            if set(data) != {'lease', 'id'}:
                raise ValueError('Specify live lease and step id')
            return self.hardware.live_recording(data['lease'], data['id'])
        if path == '/api/jog/home/plan':
            return self.jog_home_plan(data)
        if path == "/api/tool":
            if set(data) != {"tool"}:
                raise ValueError("Specify only the installed tool")
            if not self.planning_lock.acquire(blocking=False):
                raise ValueError("Wait for planning to finish before changing tools")
            try:
                state = self.hardware.set_tool(data["tool"])
                self.plans.clear()
                self.clear_geometry()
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
            if data.get('confirm') != 'TEACH ON REBOT' or set(data) not in ({'confirm', 'obstacles'}, {'confirm', 'obstacles', 'tool_context'}):
                raise ValueError('Explicitly confirm motor enable to start gravity teaching')
            if not self.planning_lock.acquire(blocking=False):
                raise ValueError('Wait for planning to finish before teaching')
            try:
                self.plans.clear()
                if 'tool_context' in data:
                    return self.hardware.teach(data['obstacles'], data['tool_context'])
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
                    model = self.model(json.dumps(getattr(self.hardware, 'tool_scene', None), sort_keys=True, allow_nan=False))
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
                        self.clear_geometry()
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
            if path == '/api/plan':
                # The isolated geometry worker must use the installed profile,
                # including bias corrections, never a browser-supplied profile.
                data['_gravity_profile'] = getattr(self.hardware, 'gravity_profile', None)
            scene = tool_scene(data.get('tool_scene'), tool)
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
                plan = self.held_planner.plan(payload, geometry_pose(state["measured"], state.get("joint_limits")),
                                              check_state=check_held_session)
                check_held_session()
                plan.update(start_source="held", hold_generation=generation,
                            measured_start=list(state["measured"]))
                return self.retain_plan(plan)
            if scene:
                payload = {**data, 'tool_scene': scene}
                if path != '/api/plan':
                    payload['_query'] = path.removeprefix('/api/')
                    return self.held_planner.plan(payload, data.get('q', data.get('seed')))
                source = data.get('start_source', 'editor')
                if source not in ('editor', 'live'):
                    raise ValueError('Unknown plan start source')
                measured = data.get('start')
                if source == 'live':
                    state = self.hardware.read()
                    if state.get('pose_warning'):
                        raise ValueError(state['pose_warning'])
                    if not state['calibrated'] or state['actual'] is None:
                        raise ValueError('Verify the hardware profile before planning from the robot')
                    if state['phase'] != 'ready' or any(state['motor_states']):
                        raise ValueError('Stop the active robot run before planning a new sequence')
                    payload['start'] = list(state['actual'])
                    measured = geometry_pose(state['measured'], state.get('joint_limits'))
                plan = self.held_planner.plan(payload, measured)
                plan['start_source'] = source
                self.bind_tool_plan(plan)
                return self.retain_plan(plan)
            model = self.model(json.dumps(scene, sort_keys=True, allow_nan=False))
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
                # Check measured geometry, with overruns inside the limit noise
                # band (e.g. J3 compressing the folded-Home bumper ~0.03°)
                # projected onto the stop; larger overruns are still checked raw.
                measured = state.get("measured")
                if measured is not None:
                    collision = model.collision(geometry_pose(measured, state.get("joint_limits")))
                    if collision:
                        raise ValueError("Live pose collision: " + collision)
                # Saved poses are targets, not the robot's starting position.
                # Read the start here so stale browser telemetry cannot choose it.
                data = {**data, "start": list(state["actual"])}
            plan = plan_sequence(data, model, collision_pool=shared_collision_pool(),
                                 gravity_profile=getattr(self.hardware, 'gravity_profile', None))
            plan["start_source"] = source
            if hasattr(self.hardware, "bind_tool_plan"):
                self.bind_tool_plan(plan)
            return self.retain_plan(plan)
        finally:
            self.planning_lock.release()

    def jog_home_plan(self, data):
        if set(data) not in ({'lease', 'tool', 'target', 'speed', 'ramp'},
                             {'lease', 'tool', 'target', 'speed', 'ramp', 'tool_context'}):
            raise ValueError('Specify the Home target, tool, speed, ramps and jogging lease')
        if data['tool'] != self.hardware.tool:
            raise ValueError('Match the project and installed tool before returning Home')
        context = validate_context(data.get('tool_context', tool_context(self.hardware.tool, self.hardware.tool_scene)))
        self.hardware.check_tool_context(context)
        if not self.planning_lock.acquire(blocking=False):
            raise ValueError('Planner is busy; wait before returning Home')
        try:
            state = self.hardware.home_state(data['lease'])
            generation = state['jog_generation']
            start = list(state['hold_target'])

            def check_state():
                current = self.hardware.home_state(data['lease'])
                if (current['jog_generation'] != generation or current['hold_target'] != start
                        or current['hold_generation'] != state['hold_generation']):
                    raise ValueError('Jogging changed during Home planning; try again')

            # Ordinary collision-checked planning, entirely in the isolated worker.
            payload = {'tool': data['tool'], 'start': start, 'tool_scene': context['tool_scene'],
                       'steps': [{'kind': 'move', 'name': 'Return to Home', 'q': data['target'], 'tool_context': context}],
                       'speed': data['speed'], 'ramp': data['ramp']}
            plan = self.held_planner.plan(payload, geometry_pose(state['measured'], state.get('joint_limits')),
                                          timeout=45, check_state=check_state)
            check_state()
            plan.update(return_home=True, start_source='held', jog_generation=generation,
                        hold_generation=state['hold_generation'], measured_start=state['measured'])
            self.bind_tool_plan(plan)
            return self.retain_plan(plan)
        finally:
            self.planning_lock.release()

    def jog_plan(self, data):
        if set(data) - {'live'} not in ({'tool', 'obstacles'}, {'tool', 'obstacles', 'tool_context'}):
            raise ValueError('Invalid controller jog options')
        if 'live' in data and data['live'] is not True:
            raise ValueError('live must be true when given')
        if data['tool'] != self.hardware.tool:
            raise ValueError('Match the project and installed tool before jogging')
        if data.get('live') and (self.hardware.tool != 'wingman' or not self.hardware.gravity_status['ready']):
            # Refused before the planner lock: no plan is retained (execute() checks again).
            raise ValueError(LIVE_SUPPORT_REQUIRED)
        context = validate_context(data.get('tool_context',
            tool_context(self.hardware.tool, self.hardware.tool_scene)))
        if context['tool'] != data['tool']:
            raise ValueError('Jog tool selection differs from the installed motor assembly')
        require_carried_load(context['tool_scene'])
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
            plan.update(tool_scene=context['tool_scene'], pose_tools=True)
            # Jogging has no fixed trajectory for offline dynamics. Its selected
            # load is checked by the gravity worker before enable and while moving.
            self.hardware.bind_tool_plan(plan)
            self.hardware._check_plan_tool(plan)
            if self.hardware.setup_generation != generation or self.hardware.phase != 'ready':
                raise ValueError('Robot session changed during jog preparation')
            plan.update(jog=True, start_source='live', jog_setup_generation=generation)
            if data.get('live'):
                # A live session is a controller-jog session; operator decision 2026-12-03:
                # no collision checking, force-guarded live steps instead.
                plan['live'] = True
            return self.retain_plan(plan)
        finally:
            self.planning_lock.release()


def handler(application):
    class Handler(SimpleHTTPRequestHandler):
        timeout = READ_TIMEOUT_S

        def __init__(self, *args, **kwargs):
            super().__init__(*args, directory=str(ROOT / "dist"), **kwargs)

        def translate_path(self, path):
            # Robot meshes are served in place from public/ (not copied by builds),
            # so their modification times and browser caches survive rebuilds.
            if path.split("?", 1)[0].split("#", 1)[0].startswith("/robot/"):
                built, self.directory = self.directory, str(ROOT / "public")
                try:
                    return super().translate_path(path)
                finally:
                    self.directory = built
            return super().translate_path(path)

        def log_request(self, code="-", size="-"):
            # Routine polling must not grow the server log indefinitely.
            if str(code) == "200" and self.path in ("/api/status", "/api/heartbeat", "/api/controller/read", "/api/jog/input"):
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

        def end_headers(self):
            # The page names the hashed assets. A cached copy would keep loading an old build.
            if getattr(self, "path", "").split("?", 1)[0] in ("/", "/index.html"):
                self.send_header("Cache-Control", "no-cache")
            super().end_headers()

        def do_GET(self):
            self.connection.settimeout(SEND_TIMEOUT_S)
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
                # Building and serializing a large trace holds the GIL for
                # hundreds of milliseconds, longer than the motor watchdog.
                # Never do it while any motor may be powered or a session runs.
                hardware = application.hardware
                if (getattr(hardware, "phase", "disconnected") in POWERED_PHASES
                        or any(getattr(hardware, "motor_states", None) or [])):
                    return self.json(409, {"error": "Export the motion trace after Release, when every motor is off"})
                return self.json(200, hardware.motion_trace())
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
            if not self.path.startswith("/robot/") and not (ROOT / "dist/index.html").exists():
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
                self.connection.settimeout(SEND_TIMEOUT_S)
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
    server = RequestPool(("127.0.0.1", args.port), handler(app))
    stopping = threading.Event()

    def close():
        stopping.wait()
        server.shutdown()

    def watch_adapter():
        while not stopping.wait(ADAPTER_CHECK_S):
            try:
                if hw.release_lost_adapter():
                    print("CAN adapter unplugged; idle connection closed", flush=True)
            except Exception as exc:
                print(f"Adapter check failed: {exc}", flush=True)

    # Started now: a signal must not depend on creating a thread.
    threading.Thread(target=close, daemon=True, name="server-shutdown").start()
    threading.Thread(target=watch_adapter, daemon=True, name="adapter-watch").start()

    def stop(*_):
        try:
            hw.stop()
        finally:
            stopping.set()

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
        server.server_close()


if __name__ == "__main__":
    main()
