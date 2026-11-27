# Rebot Motion Studio

A local workspace for posing, planning, previewing, and controlling the Seeed
Rebot B601-RS. Its focus is straightforward robot control, collision-checked
motion, and offline physics calculations for understanding motion quality.

Motion Studio is the only workspace. Bottle pickup/placement, Mission Studio,
camera/vision services, automated grasp policies, and damping/controller-tuning
experiments have been removed. Ordinary gripper position control remains.

## Start the studio

Requires Python 3.11, Node 22.12+, and uv. On a fresh checkout:

```sh
uv sync --locked
npm ci
./start.sh
```

Open <http://127.0.0.1:8776>. This launch is simulation only: it does not open CAN
or enable physical execution. `start.sh` builds the interface before starting
the Python server. Dependencies are pinned in `uv.lock` and `package-lock.json`.

For development, run `npm start` for the API and `npm run dev` for the Vite UI at
<http://127.0.0.1:5178>. To test separately from an existing robot session:

```sh
npm run build
./scripts/python.sh -m rebot_planner.server --port 8877
```

The alternate server is simulation only unless explicitly given a hardware
profile and execution flag. The Vite proxy still targets the normal port 8776.

## Use Motion Studio

1. Adjust joint angles and modeled finger travel, or drag joints in the 3D view.
   Save named poses in the left panel. The **Edit / Hide** button toggles numeric
   joint controls; **Position target / inverse kinematics** solves an XYZ
   endpoint with free orientation.
2. Add saved poses to **Sequence**. Add waits, gripper actions, or **Linear XY**
   steps; reorder or remove steps as needed. A move stores a snapshot of its pose.
3. Add measured workcell boxes in **Scene**. The visual grid is not a floor
   obstacle. Collision checks cover the modeled arm and enabled boxes.
4. Choose **Motion speed** and **Motion ramps**, then **Plan sequence**. When
   connected, the server reads a fresh robot start pose. Otherwise it uses the
   editor pose. Changing the editor does not move the physical robot.
   For a joint or Linear XY move, check **Step speed** to override only that
   arm movement. Uncheck it to inherit the global speed; ramps remain global.
5. Play, pause, or scrub the preview. Export the project to retain poses, steps,
   and obstacles; export the trajectory for calculations. Editing or importing
   a project invalidates its plan and requires replanning.

Projects autosave under `rebot-project-v1` in this browser's local storage.
Existing project exports in `projects/` are retained; they are never loaded
or executed automatically. `linear-xy-example.json` demonstrates a relative XY
out-and-back move. Earlier exports are recovery snapshots of user work.

**Linear XY** moves both horizontal axes together while preserving height,
full wrist orientation, and finger travel. Enter signed millimeter deltas.
The planner solves a nearby continuous joint path and checks the interpolated
motion; it rejects unreachable, colliding, or over-budget paths.

Useful shortcuts: **⌘Z / Ctrl+Z** undo; **⇧⌘Z / Ctrl+Shift+Z** redo; **C** camera
lock; **L** selected joint orientation lock; **E** numeric editor; **1/2/3**
camera views; **?** shortcut list. **Escape** pauses preview and requests Stop
if physical control is active. Joint locks clear when loading a pose or preview.

## Connect and control this robot

`config/hardware.rebot.json` is the commissioned profile for this specific arm
and dedicated UTC-T01 / XCAN-USB adapter. The active local copy is ignored by Git:

```sh
# Only for this same robot and adapter; preserve an existing local calibration.
cp config/hardware.rebot.json config/hardware.local.json
./start-motion-studio.command
```

For different hardware, begin with `config/hardware.example.json` and verify
its adapter identity, joint mapping, and control profile before enabling motion.
The driver checks adapter USB identity and claims exclusive CAN ownership.
Never run another CAN controller or MotorBridge gateway alongside it.

Daily launch options:

| Command | Purpose |
| --- | --- |
| `./start.sh` | Build and launch simulation only |
| `./start-motion-studio.command` | Open/start the studio with the local hardware profile; connection stays explicit |
| `./start-rebot.command` | Start/open the studio and connect telemetry; does not enable torque or move |
| `./stop-rebot.command` | Disable torque, disconnect, and stop the launcher-owned server; support the arm first |

In **Hardware**, **Connect / read positions** starts telemetry without enabling
motors. **Capture live pose as start** copies the measurement to the editor.
Plan and preview, then double-click **Execute on Rebot**. Execution requires the
launch flag, verified configuration, a matching fresh start, and a valid server
plan. A single click does not execute. Keep the controlling page open.

The arm holds its final pose until **Stop & disable torque**. Disconnect also
releases the adapter. Stop, heartbeat loss, feedback faults, temperature,
tracking error, and collision faults disable torque; support the arm if it could
fall. Connecting at an out-of-range pose is allowed for observation, but planning
and execution remain blocked. Do not widen limits to silence a pose warning.

A launcher opens an already-running server without replacing it. After code
changes, use the normal supported Stop/disconnect/shutdown procedure, restart,
and reload the page to use the new backend and interface.
Before an ordinary restart, verify fresh off states for all seven motors, or
obtain current operator confirmation that Stop can safely release the arm.
Then Stop, verify fresh off states, disconnect, shut down the launcher-owned
server, and launch again. Startup never enables torque. `/api/status` reports
loaded source/profile hashes, gains, mapping, adapter identity, and command rate;
compare these with the intended files before physical execution.

**Settings → Command updates** selects 50 or 100 Hz for this server session.
It changes command spacing, independently of motion timing and preview speed.
The displayed applied rate comes from the server. Changing it requires a
connected, idle controller and fresh feedback showing all seven motors off;
running, holding, preparing, recording, stopping, and fault states reject changes.
The next execution worker uses that rate through the same CAN owner. No motor
parameters or local profile are written. Restart restores the configured rate
(50 Hz by default); project imports never change hardware settings. The 100 Hz
option is available for evaluation, not a validated vibration improvement.
The November 27 timing campaign stopped after a second missed tick at 50 Hz,
before 100 Hz qualification or final paired validation. A single J3 timing
pair is insufficient to save a new timing/rate default. The validated gains
and 50 Hz baseline remain in use; neither option promises reduced visible
vibration.

The driver uses MotorBridge 0.6.0, 1 Mbps CAN, IDs 1–7, host `0xFD`, and MIT
position/velocity commands at 50 Hz by default (100 Hz is an explicit session
option). It verifies the 300 ms motor watchdog before
enable. Startup holds the fresh live pose with the verified profile gains, then
smoothly aligns the target to the plan's start over at least one second. This
short alignment is checked for bounds, speed, acceleration, jerk, and collisions
before enable; it does not release holding stiffness while the arm is loaded.
J1–J3 use RS06 motors; J4–J7 use RS00.
`scripts/python.sh` loads the bundled macOS PCBUSB library for this process;
it does not configure host networking or install a system driver.

**Record joint limits** passively logs encoders while the operator moves the
supported arm by hand. It sends no motion or torque commands and provides no
powered support. Samples save to `.runtime/joint-surveys/`; export the full
recording or endpoint summary from the panel. Recording does not change limits.

## Motion and physics

The planner uses a direct route where possible and collision-checked RRT detours
where needed. Motion has continuous velocity, acceleration, and jerk at stops.
The preview and hardware driver evaluate the same trajectory; the driver sends
the matching velocity and skips missed deadlines instead of sending catch-up
bursts. Cartesian paths use continuous joint splines. Ordinary arm moves keep
finger travel fixed, then apply any requested finger change separately.

**Motion ramps** offers Standard, Gentle, and Extra gentle. Speed is displayed
as 0.08–100%; 100% runs moving segments three times faster than the previous
maximum (now 33.33%). Existing saved values retain their physical timing; waits
retain their duration. Maximum application limits are 15 rad/s arm velocity
and 0.06 m/s finger velocity; speed and ramp
settings also constrain acceleration and jerk. These are software limits, not
validated load ratings. Smooth commanded motion does not establish smooth
physical motion.

The optional numeric `speed` on a joint/Cartesian step uses the same 0.05–60
internal range (0.0833–100% in the UI) and existing velocity, acceleration and
jerk bounds. Missing overrides preserve existing project timing exactly.
When both settings are above 10, halving speed doubles that arm step's duration
and halves velocity, quarters acceleration, and reduces jerk to one eighth.
Below 10, existing constraint-based timing applies; duration is not generally
inversely proportional to the setting. Explicit waits, standalone gripper
actions, and a finger change appended to a pose retain global timing.
Retiming preserves the synchronized joint route and Cartesian spline, checks
the final timed path, and supplies identical pieces to preview and execution.
Plan segments record overrides and their derivative limits; plan-level limits
are the envelope of global and overridden limits. Software timing alone does
not establish a physical improvement.

**Export last motion trace** retains commanded/measured positions and velocities,
tracking error, raw encoder positions, temperatures, motor states, feedback ages,
and command timing for startup, trajectory, and five seconds of settling.
Fault diagnostics are retained with the trace. Export after stopping, before
another run replaces it.
Trace capacity covers the five-minute maximum trajectory, the permitted startup
alignment, and five seconds settling at either rate. Numeric columns are
preallocated; row reconstruction and serialization happen on export outside
the motor loop. Per-motor host send times, feedback sequence IDs and receipt
timestamps remain available. Missed deadlines are recorded and skipped, without
catch-up bursts; the existing overrun, lease and watchdog limits are unchanged.
Feedback is asynchronous; encoder tracking is not a direct vibration measurement.

The optional physics environment is separate from the live controller:

```sh
./scripts/physics.sh --install
# Gravity, inertia, TCP, and inverse dynamics at the default ready pose:
./scripts/physics.sh scripts/calculate_physics.py
# Calculate at an exported project's editor pose, with a specified payload:
./scripts/physics.sh scripts/calculate_physics.py --project /path/to/rebot-project.json \
  --payload-kg 0.2 --payload-com 0 0 0.03 --output .runtime/analysis/pose.json
# Sample effort, velocity, acceleration, and jerk along an exported trajectory:
./scripts/physics.sh scripts/calculate_physics.py --trajectory /path/to/rebot-trajectory.json \
  --output .runtime/analysis/trajectory.json
```

Use `--q`, `--velocity`, and `--acceleration` with seven numbers for explicit
state calculations. J1–J6 use radians and N·m; J7 uses equal finger travel in
meters and combined finger force in newtons. Payload COM is in meters in the
tool frame. The calculator uses nominal URDF inertials and declared armature
assumptions; it does not predict flex, backlash, contact, or real servo tracking.
It never imports the hardware driver or sends commands.

For a CAD-checked software comparison across speed/ramp settings:

```sh
./scripts/python.sh -m rebot_planner.benchmark --project /path/to/rebot-project.json \
  --ramp 0.5 --output .runtime/analysis/speed-sweep.json
```

This checks trajectory derivatives and continuity offline. The discarded
physical tuning harnesses and damping trials are not part of this workflow.

## Project map

| Location | Responsibility |
| --- | --- |
| `web/src/main.jsx` | Shared document, history, playback, connection state, and app layout |
| `web/src/panels/` | Pose library, sequence editor, scene boxes, and hardware controls |
| `web/src/Scene.jsx`, `poseInteraction.js` | 3D rendering and direct pose editing; rendering sleeps while unchanged |
| `web/src/document.js`, `history.js` | Project validation, trajectory preview sampling, undo/redo |
| `web/src/utils.js` | Shared API, JSON download, and angle conversion helpers |
| `rebot_planner/model.py` | Profile, kinematics, inverse kinematics, and CAD collision queries |
| `planning.py`, `motion.py`, `cartesian_motion.py` | Route construction, time scaling, and trajectory evaluation |
| `hardware.py`, `command_limits.py` | Explicit CAN connection, motor mapping, command bounds, and supervised execution |
| `collision_monitor.py`, `planning_worker.py` | Isolated geometry processes so native work cannot block motor commands |
| `trace.py`, `joint_recording.py` | Bounded run diagnostics and passive encoder recordings |
| `server.py` | Local HTTP API; no hardware connection on startup |
| `physics.py`, `scripts/calculate_physics.py` | Optional offline rigid-body calculations |
| `scripts/physics.sh`, `requirements-physics.*` | Isolated, pinned physics environment |
| `scripts/fetch_model.py`, `build_collision_parts.py` | Reproduce vendor assets and collision meshes |
| `scripts/export_physics_fk.py`, `replay_joint_recording.py` | Offline model/reference validation |
| `public/robot/` | Official URDF/meshes, collision manifest, joint profile, source/license records |
| `config/` | Example, commissioned, and ignored active hardware profiles |
| `docs/hardware/` | Commissioning records, immutable joint recording, geometry/reference evidence |
| `docs/cad/` | Separate mechanical adapter designs and source CAD; not loaded by the studio |
| `projects/` | Examples and retained user project exports |
| `tests/` | Software regression tests and fake hardware/native CAN capture fixtures |
| `third_party/` | Original PCBUSB distribution and its included license/notices |

Paths in the Python-module rows are relative to `rebot_planner/` unless prefixed.
Installed dependencies (`.venv/`, `node_modules/`), generated UI (`dist/`), and
runtime data (`.runtime/`) are ignored. Keep new calculation outputs under
`.runtime/analysis/` or export them elsewhere; do not accumulate trial scripts,
source copies, or generated experiment reports in the source tree.

## Model provenance and maintenance

`public/robot/joint_profile.json` is the shared source of measured joint limits
and CAD-origin corrections for Python and the browser. It references the
immutable encoder recording in `docs/hardware/recordings/`. Configuration maps
motor coordinates into those model coordinates; preserve both when maintaining
the robot. J7's physical jaw spacing remains unmeasured: the displayed travel is
nominal per-finger URDF travel, not jaw gap.

Collision meshes preserve disconnected CAD shells and selected concave patches.
Self-contact has no added margin; configured obstacles have 2 mm clearance.
Discrete checks and nominal CAD cannot account for unmodeled cables, payloads,
fixtures, or tracking errors. The source geometry and license records remain in
`public/robot/`; see `docs/hardware/link2-link5-alignment.json` for the elbow datum.

```sh
npm test
npm run build
./scripts/physics.sh -m unittest tests.test_physics -v
```

The normal suite exercises model geometry, trajectory derivatives, project
validation, pose editing, command encoding, telemetry, recording, execution
leases, watchdogs, and fault handling using fake motors. It sends no physical
CAN traffic. Physics tests run separately when the optional environment is
installed. Test control changes in simulation before considering an explicitly
authorized, attended robot run. Contributor constraints are in [AGENTS.md](AGENTS.md).
