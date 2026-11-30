# Rebot Motion Studio

A local workspace for posing, planning, previewing, and controlling the Seeed
Rebot B601-RS. Its focus is straightforward robot control, collision-checked
motion, and offline physics calculations for understanding motion quality.

Motion Studio is the only workspace. Bottle pickup/placement, Mission Studio,
camera/vision services, automated grasp policies, and damping/controller-tuning
experiments have been removed. Select either the original gripper or the
Wingman v2 adapter with the bare robot-side tool changer.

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
Builds clear only the generated `dist/` directory, with bounded filesystem
cleanup retries for transient directory-not-empty errors.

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
   Use **Save editor pose** to save the displayed pose in the left panel. The **Edit / Hide** button toggles numeric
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
5. Play, pause, or scrub the preview at 1×, 2×, 4×, or 8×. Export the project to retain poses, steps,
   and obstacles; export the trajectory for calculations. Editing or importing
   a project invalidates its plan and requires replanning.

To teach a pose by hand, first use **Settings → Connect / read positions**.
Support the arm with all installed motors off, position it manually, enter a
name at the top of **Pose library**, and click **Save robot pose**. Each click
requests fresh telemetry and saves the measured pose directly into the library,
also displaying it in the editor. It works with both the gripper and Wingman.
The button never enables torque or commands motion. Capture requires verified
joint setup, matching project/installed tools, fresh healthy feedback, and
motors off. An out-of-bounds measurement is rejected rather than clipped;
capture is not a collision certification. Plan and preview before executing.

Use **Rename** beside any saved pose, enter its new name, and choose **Save
name** (or press Enter). Cancel or Escape discards the rename. Captures and
renames autosave, support undo/redo, and survive project export/import. Existing
sequence steps retain their saved pose/name snapshots; newly added steps use
the renamed library entry.

Projects autosave under `rebot-project-v1` in this browser's local storage.
Existing project exports in `projects/` are retained; they are never loaded
or executed automatically. `linear-xy-example.json` demonstrates a relative XY
out-and-back move. Earlier exports are recovery snapshots of user work.

With Wingman selected, **Home / zero** loads the measured folded reference in
the editor. The six arm angle controls and pose summaries display angles
relative to that home, so the reference reads 0°. This is a display reference:
saved project/API coordinates, hardware mapping, motor zeros, and travel limits
are unchanged. **Reset ready** retains the original gripper-ready pose for the
gripper configuration. Loading either reference never moves the robot.
**Settings → Raw encoder angles** continues to show motor readings in their
existing coordinate system; those readings need not be zero at Home. The shared
profile's `home_reference.q` defines Home in the stored model coordinates.

The November 28 home fit changes the J2–J4 CAD angle references while retaining
the original base height and part dimensions. Heights are measured from the
**top of the base plate**; the approximately 2 mm pad underneath is not added.

| Measurement | Physical reference | Fitted model |
| --- | --- | --- |
| J4 motor center height | About 8.25 in | 8.250 in |
| Left arrow on the wrist bracket | 10 1/4 in | 10.250 in |
| Right arrow on the wrist bracket | 10 3/8–10 7/16 in | 10.405 in |
| J4 wider circular end-cover diameter | 63 mm | 63 mm |
| Green wrist bumper against J2 | Contact | Contact within numerical precision |
| J4 motor against J2 | Contact | **2.23 mm gap remains** |
| Docked tool-changer face | Approximately parallel to table | About 0.74° from level |

The 63 mm measurement is across the end cover; the CAD main cylinder is 57 mm.
The operator withdrew the “touching table” check, so it is not a fitting
constraint. No 2.17 mm base/shoulder spacer was added. The remaining J4/J2 gap
is shown in the pose controls: this is a provisional measured-height fit, not
proof of absolute encoder accuracy or agreement with every physical contact.
Evidence and previous references are preserved in
[`docs/hardware/model-home-reference-2026-11-28.json`](docs/hardware/model-home-reference-2026-11-28.json).
The measured home is retained exactly even if a different active limit profile
excludes it; planning still enforces that profile's limits.

**Linear XY** moves both horizontal axes together while preserving height,
full wrist orientation, and finger travel. Enter signed millimeter deltas.
The planner solves a nearby continuous joint path and checks the interpolated
motion; it rejects unreachable, colliding, or over-budget paths.

Useful shortcuts: **⌘Z / Ctrl+Z** undo; **⇧⌘Z / Ctrl+Shift+Z** redo; **C** camera
lock; **L** selected joint orientation lock; **E** numeric editor; **1/2/3**
camera views; **?** shortcut list. **Escape** pauses preview and requests Stop
if physical control is active. Joint locks clear when loading a pose or preview.

## Connect and control this robot

### Use the Wingman without a gripper motor

After the supported shutdown and physical tool replacement, start the updated
Studio and reload the page. While disconnected, choose **Settings → Installed
tool → Wingman v2 + robot side · 6 motors**, then connect normally. The driver
registers only CAN IDs 1–6: it never queries, enables, commands, or waits for J7.
Pose editing, XYZ IK, joint moves, Linear XY, preview, recording, motor-zero
review, supervised execution, hold, Stop, and fault checks use the six installed
motors. This selection does not connect CAN or enable torque.

The simulation and collision workers use the latest local adapter design,
`docs/cad/rebot-wingman-adapter-v2`, and the WM1-P-01-01-01 mechanical robot-side
changer. The complete rigid output assembly has a fixed −146.03° alignment
about local Z, based on the paired physical/Studio reference views in
`docs/hardware/wingman-mount-alignment.json`. The rotor, adapter, changer, and
TCP axes share this correction; screw, key, and dowel alignment within the
assembly is preserved. This is photo-based nominal alignment, not angular
metrology. J6 still controls wrist rotation; motor zeroing preserves the model
pose rather than resetting the displayed J6 angle. No encoder offsets or joint
origins are changed by the tool geometry correction.
The retained J6 `2-M6-ROTOR` stays; the original `2-M7-STATOR`, J7 motor,
and gripper are removed from the model. The nominal TCP is the coupling-face
center, 46 mm along +Z from the J6 output frame. No tool-side plate, electrical
module, cable, or payload is included. The arm's joint origins, recorded limits,
motor mapping, gains, and existing collision exclusions are preserved.

Changing tools requires a disconnected controller and discards retained plans
and geometry caches. With a hardware profile, the choice is saved atomically
as `"tool": "wingman"` in that profile; without a profile, it lasts for the
server session. `"tool": "gripper"` (also the legacy default when omitted)
restores all seven motors and the original model. Refit the original assembly
before selecting it and reconnecting. The seven-entry calibration arrays retain
J7's mapping for this return; recording six joints does not recalibrate J7.

Project exports retain their tool selection. Import and undo never change the
installed hardware tool: resolve a mismatch in Settings before planning.
Existing poses retain their seven-value format; Wingman planning uses J1–J6 and
sets the unused J7 slot to zero. Saved finger values remain in the pose library.
Explicit gripper actions are rejected, with the offending step identified;
remove those steps to run an arm-only sequence. Motor telemetry and command
trace arrays contain six entries in Wingman mode, while model-space pose and
velocity arrays retain seven entries with a zero placeholder for J7.

Runtime assets and provenance live in `public/robot/tools/wingman/`; reproduce
them with `./scripts/python.sh scripts/build_wingman_assets.py`. The browser and
planner share the same assembled geometry. Wingman mesh URLs include a content
revision so rebuilding updated geometry cannot silently reuse an older browser
mesh cache. Conservative tool collision hulls
enclose the full CAD surfaces; workcell boxes retain 2 mm clearance. The v2
adapter remains a PLA fit-check prototype with unverified physical fit and load
capacity. Software motion support does not qualify the adapter mechanically.
Offline rigid-body effort calculations reject Wingman exports until suitable
mass/inertia data are available; the CAD/trajectory benchmark supports both tools.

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

In **Settings**, **Connect / read positions** starts telemetry without enabling
motors. **Capture live pose as start** copies the measurement to the editor.
Plan and preview, then open **Sequence** and double-click **Physically Execute**. Execution requires the
launch flag, verified configuration, a matching fresh start, and a valid server
plan. A single click does not execute. Keep the controlling page open.

The arm holds its final pose until **Stop & disable torque** in **Sequence**. Disconnect also
releases the adapter. Stop, heartbeat loss, feedback faults, temperature,
tracking error, and collision faults disable torque; support the arm if it could
fall. Connecting at an out-of-range pose is allowed for observation, but planning
and execution remain blocked. Do not widen limits to silence a pose warning.

Disconnect continues in the background if CAN shutdown takes longer than five
seconds. Repeated Stop/disconnect requests share that pending shutdown; wait
for `disconnected` before reconnecting. The stop launcher waits up to two minutes.
If disabling fails, the error remains visible even after the adapter is released:
this does not confirm that torque is off. Support the arm and verify robot power
is off before recovering a controller whose motor state cannot be read.

A launcher opens an already-running server without replacing it. After code
changes, use the normal supported Stop/disconnect/shutdown procedure, restart,
and reload the page to use the new backend and interface.
Before an ordinary restart, verify fresh off states for all installed motors, or
obtain current operator confirmation that Stop can safely release the arm.
Then Stop, verify fresh off states, disconnect, shut down the launcher-owned
server, and launch again. Startup never enables torque. `/api/status` reports
loaded source/profile hashes, gains, mapping, adapter identity, and command rate;
compare these with the intended files before physical execution.

**Settings → Command updates** selects 50 or 100 Hz for this server session.
It changes command spacing, independently of motion timing and preview speed.
The displayed applied rate comes from the server. Changing it requires a
connected, idle controller and fresh feedback showing all installed motors off;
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

### Record limits and set up the joints

Use **Settings → Record joint limits** for the complete setup workflow. The
separate reference-calibration and powered sweep tools have been removed.

1. **Connect / read positions**, support the arm, and leave all motors off.
   **Start recording**, then move each joint through its full physical travel by
   hand. With the gripper installed, fully close and open it empty. All installed joints are recorded
   together; no per-joint reference capture or endpoint marking is required.
2. **Finish recording → Review and apply limits**. Compare the proposed 3D pose
   with the physical arm and confirm that every joint covered its complete
   travel. **Apply limits and references** saves the measured limits, gripper
   mapping, and software references together. No motor zero or motion is sent.
3. Optionally expand **Motor zeros**. Choose **Zero J1** through **Zero J7** (**J6** with Wingman), or
   **Review zeroing all motors here**, then explicitly confirm **Write motor
   zeros**. Keep every joint supported and stationary throughout the operation.
   This writes internal motor zeros at the current pose and compensates the
   software offsets, preserving the physical meaning of the 3D model, limits,
   and saved poses. Zeroing at a pose does not make all model joint angles zero.
4. Plan from the live robot, preview, then explicitly execute. Setup never
   enables torque or starts a motion automatically.

Recording is passive and provides no powered support. It continues beyond the
current planning limits and through modeled collisions; it cannot protect an
arm moved by hand. All telemetry is retained, but only fresh, healthy,
motors-off readings with new encoder reports contribute to proposed limits.
The joint checkmarks indicate that movement was captured, not proof of reaching
hard stops. The operator must confirm full travel and the physical pose.

For an already referenced arm, existing arm coordinates are preserved and the
observed endpoints become the new limits. For an unreferenced arm, confirmed
full travel identifies the commissioned minimum stops; those establish all six
arm references together. J7 closed/open readings set its nominal 0–50 mm
per-finger model travel, not measured jaw spacing. Motor directions and CAD
origins stay commissioned. A recording alone cannot establish new CAD geometry
or identify a changed mechanical datum; do not approve a mismatched 3D pose.

The update takes effect without rebuilding or restarting: editor controls,
planning/IK, hardware bounds, and isolated collision workers use the active
limits and mapping. Old plans are discarded. Collision meshes, exclusions, and
clearances are retained. A collision in the current resting pose is reported
but does not prevent saving the recording; move the supported arm clear before
planning. Physical execution still rejects collisions, out-of-bounds starts,
stale feedback, motor faults, and incomplete setup.

The active limits and mapping are saved atomically in the selected local
hardware configuration (`joint_limits` plus the existing mapping fields).
`public/robot/joint_profile.json` remains the commissioned baseline. Simulation
without a hardware profile uses that baseline; loading the local profile without
`--allow-physical-execution` also loads its recorded limits, without connecting
CAN. Existing projects and commissioning evidence are not rewritten.

Recordings and setup receipts, including before/after configuration and each
motor-zero result, stay under `.runtime/joint-surveys/`. Export them from the
same dialog. Applying or zeroing requires the hardware launcher, the verified
manufacturer profile, fresh stationary feedback, and a server-retained review
that expires after five minutes. Movement or Stop cancels the review.

Before any motor-zero write, execution is disabled persistently. If a write or
verification fails, every motor is disabled and execution stays locked across
restart. Inspect the receipt and the fault, reconnect, then make and apply a
**new full-travel recording** to restore the references; an old recording cannot
unlock changed motor coordinates. The operation never automatically retries a
zero, clears motor faults, or changes gains, modes, or range flags.

The driver uses MotorBridge 0.6.0, 1 Mbps CAN, IDs 1–7 (1–6 with Wingman), host `0xFD`, and MIT
position/velocity commands at 50 Hz by default (100 Hz is an explicit session
option). It verifies the 300 ms motor watchdog before
enable. Startup holds the fresh live pose with the verified profile gains, then
smoothly aligns the target to the plan's start over at least one second. This
short alignment is checked for bounds, speed, acceleration, jerk, and collisions
before enable; it does not release holding stiffness while the arm is loaded.
J1–J3 use RS06 motors; J4–J7 use RS00 (J7 absent with Wingman).
`scripts/python.sh` loads the bundled macOS PCBUSB library for this process;
it does not configure host networking or install a system driver.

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

For independent offline photo measurements, see
[`scripts/image_analysis/README.md`](scripts/image_analysis/README.md).
The [measurement and calibration specification](scripts/image_analysis/SPECIFICATION.md)
defines the draft process of record, metric references and staged robot integration.
The offline method-comparison page now separates opening rims, metal heads and
hex drives, with selectable fits and a partial dark-edge diagnostic overlay.
Its documented pipeline preserves unresolved/occluded features and compares
methods on matching image sets; partial-drive hypotheses do not alter measurements.
For click-to-label annotation, run `./start-photo-annotation.command` and open
<http://127.0.0.1:8878>. This separate, manually launched local tool opens images
or folders (including HEIC), labels joint centers, and exports review JSON.
It preloads `image_analysis/joints/`; Ctrl+C stops it.
This optional CLI detects circles and straight lines in a separate environment
(ellipse detection is enabled; circle-only CLI remains available), exports review overlays and candidate image-plane
angles at circle centers, and supports explicitly scaled
approximate planar distances. It does not connect to hardware or update model
references. Its offline HTML review supports accepted/manual geometry, explicit
angle and distance measurements, scale and rectangular-plane references, and
repeat-photo comparisons. iPhone metadata identifies the lens; residual distortion
correction requires a matching measured calibration, never guessed EXIF coefficients.
Keep its generated outputs under `.runtime/analysis/`.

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
| `trace.py`, `joint_recording.py` | Bounded run diagnostics, passive encoder evidence, recorded-limit proposals, and atomic setup saves |
| `server.py` | Local HTTP API; no hardware connection on startup |
| `physics.py`, `scripts/calculate_physics.py` | Optional offline rigid-body calculations |
| `scripts/physics.sh`, `requirements-physics.*` | Isolated, pinned physics environment |
| `scripts/fetch_model.py`, `build_collision_parts.py`, `build_wingman_assets.py` | Reproduce vendor assets, collision meshes, and the Wingman runtime assembly |
| `scripts/export_physics_fk.py`, `replay_joint_recording.py` | Offline model/reference validation |
| `public/robot/` | Official URDF/meshes, collision manifest, joint profile, source/license records |
| `config/` | Example, commissioned, and ignored active hardware profiles |
| `docs/hardware/` | Commissioning records, immutable joint recording, geometry/reference evidence |
| `docs/cad/` | Mechanical designs and source CAD; reviewed Wingman v2 geometry is promoted into separate runtime assets |
| `projects/` | Examples and retained user project exports |
| `tests/` | Software regression tests and fake hardware/native CAN capture fixtures |
| `third_party/` | Original PCBUSB distribution and its included license/notices |

Paths in the Python-module rows are relative to `rebot_planner/` unless prefixed.
Installed dependencies (`.venv/`, `node_modules/`), generated UI (`dist/`), and
runtime data (`.runtime/`) are ignored. Keep new calculation outputs under
`.runtime/analysis/` or export them elsewhere; do not accumulate trial scripts,
source copies, or generated experiment reports in the source tree.

## Model provenance and maintenance

The complete upstream B601-RS hardware folder, including the full-arm STEP
assembly, individual CAD parts, BOM, and reference images, is available as an
ignored local download. See [`docs/cad/rebot-b601-rs/README.md`](docs/cad/rebot-b601-rs/README.md)
for the pinned download and offline verification commands. Only its guide,
manifest, and downloader belong in Git; these references do not replace runtime
robot assets.

`public/robot/joint_profile.json` is the shared commissioned baseline for joint
limits and CAD-origin corrections. Applied recordings override limits through
the local hardware configuration; Python and the browser use the same active values. It references the
immutable encoder recording in `docs/hardware/recordings/`. Configuration maps
motor coordinates into those model coordinates; preserve both when maintaining
the robot. J7's physical jaw spacing remains unmeasured: the displayed travel is
nominal per-finger URDF travel, not jaw gap.

Collision meshes preserve disconnected CAD shells and selected concave patches.
Modeled self-contact uses a 0.5 mm overlap threshold: smaller overlaps do not
block planning, startup, or live collision monitoring. Reported blocking overlaps
retain their full penetration depth. This operator-selected tolerance allows
shallow CAD intersections; it does not establish physical clearance. Configured
obstacles retain 2 mm clearance, including when self-contact is tolerated.
Discrete checks and nominal CAD cannot account for unmodeled cables, payloads,
fixtures, or tracking errors. The source geometry and license records remain in
`public/robot/`; `docs/hardware/link2-link5-alignment.json` records the earlier
elbow alignment, and `docs/hardware/model-home-reference-2026-11-28.json`
records the current J2–J4 fit. A changed model reference can make an older saved
pose fail collision checking. Recheck poses and sequences; retain those failures
instead of changing limits or excluding collision pairs to accept old results.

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
