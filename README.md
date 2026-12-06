# Rebot Motion Studio

A local workspace for posing, planning, previewing and supervising the Seeed
Rebot B601-RS arm with either the original gripper or a TripleA Wingman tool
changer. It does four things: pose editing (joint and XYZ/IK), collision-checked
sequence planning (including tool pick-up and return at a fixed holder),
supervised physical execution with gravity support, and offline motion/physics
analysis.

The repository lives at `~/Code/Rebot-B601-RS`. It was moved off iCloud on
2026-12-01; absolute `~/Documents/ChatGPT/...` paths that remain in calibration
receipts and CAD metadata are historical records, not paths the code reads.

Bottle missions, camera/vision services, grasp policies and damping/tuning
harnesses were removed on purpose and are not coming back without a new request.

## Architecture

```
browser (React + three.js, web/src)  ──HTTP──>  rebot_planner.server (one process)
                                                 ├─ planning.py / motion.py / cartesian_motion.py
                                                 │    └─ collision helper pool (≤4 processes)
                                                 ├─ hardware.py  ── single CAN owner, 50 Hz loop
                                                 │    ├─ isolated gravity worker  (process)
                                                 │    ├─ isolated collision worker (process)
                                                 │    └─ jog_stream / planning_worker (process)
                                                 └─ trace.py (preallocated, exported only when idle)
offline only: physics.py + scripts/calculate_physics.py (.runtime/physics-venv)
```

| Location | Responsibility |
| --- | --- |
| `web/src/main.jsx` | Shared document, history, playback, connection state and layout |
| `web/src/panels/` | Pose library, sequence editor, live tape (`LivePanel.jsx`), scene, tool, hardware and controller-jog panels |
| `web/src/live.js` | Live tape document, queue builders, session tracking, key map |
| `web/src/liveController.js` | USB controller polling and jog input inside live sessions (owned by `main.jsx`) |
| `web/src/Scene.jsx`, `poseInteraction.js` | 3D view and direct pose editing; renders only on change |
| `web/src/document.js`, `sequence.js`, `history.js`, `toolScene.js` | Project validation, preview sampling, undo/redo, tool state |
| `rebot_planner/model.py` | Profile, kinematics, seed-local IK, CAD collision queries |
| `planning.py`, `motion.py`, `cartesian_motion.py` | Routes (direct, RRT detours, straight Cartesian), timing and evaluation |
| `hardware.py`, `command_limits.py` | Explicit CAN connection, motor mapping, command bounds, supervised execution, friction feedforward |
| `gravity.py`, `tool_loads.py` | Gravity profile (incl. measured bias), tool loads, dock transfers |
| `collision_monitor.py`, `planning_worker.py`, `jog_stream.py`, `jog.py` | Isolated geometry processes so native work never blocks motor commands; live goto/nudge/back-off planning and the live queue |
| `force_guard.py` | Live-session force guard and recorded-pass baselines (pure numpy, CAN-thread safe) |
| `control_timing.py` | macOS session QoS, Mach deadline waits, timing/GC evidence; no CAN I/O |
| `trace.py`, `joint_recording.py` | Run diagnostics, passive encoder recording and recorded-limit setup |
| `switch_controller.py` | Nintendo Switch 2 Pro Controller reader (separate venv) |
| `server.py` | Local HTTP API; never connects hardware at startup |
| `physics.py`, `benchmark.py`, `scripts/calculate_physics.py` | Offline rigid-body and speed-sweep calculations |
| `scripts/` | `python.sh`/`physics.sh` launchers, `run_tests.py`, asset builders, offline validation tools |
| `public/robot/` | URDF, meshes, collision parts, shared `joint_profile.json`, Wingman runtime assets |
| `config/` | Example and commissioned hardware profiles, `gravity.wingman.json`; `hardware.local.json` is the ignored active profile |
| `docs/hardware/` | Commissioning records, immutable recordings, references, archived session evidence |
| `docs/cad/` | Separate mechanical design work (not app runtime assets) |
| `projects/` | Example and retained user project exports; never executed automatically |
| `tests/` | Python and JS regression tests with fake motors and native CAN capture fixtures |

Paths in the Python rows are relative to `rebot_planner/`. Ignored local state:
`.venv/`, `node_modules/`, `dist/`, `.runtime/` (logs, CAN lock, server pid,
calibration receipts, joint surveys, physics/controller venvs and
`.runtime/analysis/` for disposable calculations).

## Run and test

Requires Python 3.11, Node 22.12+ and uv.

```sh
uv sync --locked
npm ci
./start.sh                       # build + simulation-only server on http://127.0.0.1:8776
```

| Command | Purpose |
| --- | --- |
| `./start.sh` | Build and launch simulation only |
| `./start-motion-studio.command` | Start/open the Studio with `config/hardware.local.json`; connection stays explicit |
| `./start-rebot.command` | Start/open the Studio and connect telemetry; never enables torque |
| `./stop-rebot.command` | Disable torque, disconnect and stop the launcher-owned server (support the arm first) |
| `npm test` | Python suite in parallel shards (`scripts/run_tests.py`, `REBOT_TEST_JOBS`) plus `node --test` |
| `npm run build` | Build the UI into `dist/` (meshes are served in place from `public/robot/`) |
| `./scripts/physics.sh -m unittest tests.test_physics -v` | Offline physics tests (optional environment) |
| `./scripts/python.sh -m rebot_planner.server --port 8877` | Separate simulation server for UI checks |

The suite uses fake motors and sends no CAN traffic. A single module runs with
`./scripts/python.sh -m unittest tests.test_planning -v`.

## Operating rules while the arm is powered

- **No heavy CPU work on the host while any motor is on.** That includes the
  test suite, builds, CAD/physics scripts, large trace analysis and trace export.
  The control loop is a 50 Hz Python thread; GIL contention or OS scheduling
  delays can push a cycle past the 150 ms overrun limit (which cancels motion
  into a powered hold) or the 300 ms drive watchdog. Run analysis after Release.
  While a powered session runs, `ControlTiming` lowers Python's GIL switch
  interval from 5 ms to 0.5 ms (restored afterwards; recorded as
  `control_timing.gil_switch_interval_s` in the trace), so another thread that
  computes in Python hands the lock back to the CAN loop sooner. It reduces
  the delay per handover; it does not make heavy host work safe.
- Trace export (`GET /api/trace`) is refused while any motor may be powered for
  the same reason: building and serializing a large trace holds the GIL longer
  than the watchdog. Release motors, then export.
- Support the arm before Release, disconnect or a restart. Removing torque is not
  a safe stop for a gravity-loaded arm.
- Startup, import, tests and builds never connect hardware or enable torque.

## Control and tuning state (2026-12-01/02)

These changes were measured on this arm with the bare Wingman adapter carried.
Traces and fit scripts are in `.runtime/analysis/y-corkscrew-2026-12-01/`,
`tool-change-demo/` and `perf-2026-12-01/`.

- **Gains.** The local profile runs J1 at kp 150 / kd 8.3 (raised 2026-12-02 to
  reduce ~2 Hz J1 stick-slip on slow Cartesian strokes) and J4–J6 at kp 100 (kd
  scaled by √2: 7.1, 5.7, 5.7); J2/J3 stay at kp 150 / kd 10. The commissioned
  `config/hardware.rebot.json` still records the original kp 50 values.
- **Moving-only friction feedforward** (`hardware.moving_friction`): J1 0.5 N·m
  Coulomb; J2 0.07 N·m Coulomb + 1.2 N·m·s/rad viscous; J3 0.2 N·m Coulomb
  moving positive and 0.4 N·m moving negative (it lagged ~0.2° only downward).
  Shaped by tanh(v / 0.01 rad/s), clipped to ±0.8 N·m, zero at rest, during
  teaching and in cached hold commands. J1 stays below its ~0.8 N·m breakaway.
  On a ±30 mm Y stroke this roughly halved J1 RMS lag (0.68° → 0.35°).
- **Drive torque-ripple feedforward** (`hardware.ripple_feedforward`, optional
  `torque_ripple` in the local hardware profile): J1–J3 each carry a repeatable
  ~0.2 N·m torque ripple 126 times per output revolution (2.857°), which made slow
  Cartesian strokes wobble at 2–4 Hz. It is not felt by hand with motors off. Three
  Fourier harmonics fitted from slow powered sweeps are added at the commanded
  angle, faded with commanded velocity like friction (none at rest, in holds or
  teaching), clipped to ±0.6 N·m, and disabled automatically if `model_offset`
  changes. Refit from new slow sweeps after any motor re-zero.
  **Refit 2026-12-06** (branch profile; evidence `docs/hardware/drive-torque-ripple-2026-12-06.json`):
  the ripple is about twice the first estimate (first harmonic J1 0.41, J2 0.41–0.47,
  J3 0.26–0.29 N·m). `scripts/fit_torque_ripple.py` fits it from runs of
  `projects/drive-ripple-sweeps-2026-12-02.json` (servo correction plus the sent
  feedforward, planned-acceleration inertia, filtered regressors, hold-out R² 0.97 /
  0.90 / 0.84). Against the 2026-12-02 coefficients at 200 Hz the ripple left for the
  servo fell 65 / 54 / 21 % and the 0.8–10 Hz wobble 48 / 49 / 11 % (J1/J2/J3).
  Coefficient bounds were raised to ±0.5 N·m (total ±0.6) to admit the measured
  amplitude.
- **Gravity model correction** (`config/gravity.wingman.json`, refit 2026-12-06;
  evidence `docs/hardware/gravity-distal-fit-2026-12-06.json`): the wrist housing
  (link4) carries a first-moment correction of 0.043 / −0.004 / 0 kg·m, about
  twice its URDF value, plus J2/J3 constants −0.194 / +0.673 N·m, fitted jointly to
  the J2–J6 residuals of the 37 two-sided static holds of the 12-02/03 surveys.
  The old model under-supported J4 by 0.44–0.61 N·m with the wrist near level
  (a cos J4 pattern), which let Live Guide and gravity teaching (target follows
  the arm, kp 15) sink J4 16° in 10 s untouched; after the refit the same test
  moved J4 0.04°. The same error made J2 depend on J4, which the 2026-12-04 local
  J2/J3 `measured_bias_points` were patching; they are removed. Held-out error
  J2/J3/J4 0.141/0.106/0.161 N·m (was 0.177/0.148/0.41). Folded Home is a
  contact rest (Park readings are servo preload against the stop), so it is not
  fitted. J5 keeps an unexplained ±0.3 N·m. Not surveyed with a tool carried.
- **Gravity feedforward slew** (`effort_slew_nm_s`, 2026-12-06): J2/J3 raised
  from 2 to 6 N·m/s. At dock speeds (19.8–24) the old limit left J2 up to
  0.8–1.4 N·m short of model gravity for ~1.8 s per run (≈0.5° sag at kp 150);
  at 6 N·m/s the shortfall is ≤0.24 N·m, mostly the tool-transfer load step,
  which still ramps. J1 and J4–J6 never reached their limits and keep 2/1/1/1.
  Replay script: `.runtime/analysis/gravity-slew-2026-12-06/slewdeficit.py`.
- **Trace guard.** Trace export is blocked while powered (see above).
- **Dock transfers.** Playback waits at the checked dock pose for up to 5 s for
  the latch to seat, keeping stiffness, gravity support and every check active;
  trace capacity includes this wait. A timeout latches a powered hold.
- **Controller jogging with removable tools** uses the selected pose's tool/load
  for the whole session; changing tools still requires a planned dock sequence.
- **Planner speed.** IK searches outward from the current pose and keeps the
  nearest solution (no elbow/wrist flips on small XYZ edits). Dense trajectory
  collision checks run in up to four helper processes with unchanged density
  and margins. The Python tests run in parallel shards.
- **Mesh serving.** Builds no longer copy ~110 MB of meshes; the server serves
  `/robot/` from `public/robot/` so browser caches survive rebuilds.

The current tool-change demo is `projects/undocking-demo-v6-seated-2026-12-01.json`
(hover, 25 mm straight descent, dock, 1 s seat, 80 mm straight pull along the
taught slot).

## Known issues

- **Holder slot friction.** The tool-side connector drags in the holder slot
  during docking and undocking. Playback compensates by waiting at the dock and
  pulling straight out along the taught slot axis, but the mechanical fit is not
  fixed and no sensor confirms the latch.
- **J2 gravity error is pose-dependent.** The 2026-12-03 survey interpolates it
  (see Measured gravity bias): held J2 error fell from about +0.3° to under 0.1°
  across the workspace and the docking approach is unchanged. Folded Home still
  holds about 7 mrad above the bumper (was 11): the error rises steeply in the last
  0.1 rad of the fold and is capped at 1.5 N·m. Not surveyed with a tool carried.
- **GIL / control-loop stalls.** Mitigated (Mach waits, isolated workers, trace
  guard) but not eliminated: any heavy Python or native work in the server
  process, or host CPU saturation, can still delay the 50 Hz loop.
- **Folded-Home rest contact.** Released at Home, the wrist settles at J4 ≈ -0.003 rad
  with the J4 motor resting on J2; the CAD reports this as 0.504 mm link2/link5 overlap,
  which blocked live planning. That pair alone allows 0.7 mm
  (`docs/hardware/folded-home-rest-contact-2026-12-03.json`); a new home fit should replace it.
- **Workcell probe (2026-12-03).** Prong presses measured the base pad (left edge at
  y ≈ 178 mm) and the table, which are now Scene boxes, and found the model-frame
  table dropping about 2.4 mm per 100 mm of reach (pad step reads ~4 mm for a 2 mm
  pad). A 36-point flat-table survey fits a -1.9° J2 offset (1.65 → 0.91 mm rms) but
  leaves ±1-2.6 mm structure, so calibration is unchanged. The holder registration
  was updated (+1.47 mm height, -0.86° tilt, slot centre +0.16 mm;
  `wingman-holder-registration-2026-12-03.json`). See `docs/hardware/workcell-probe-2026-12-03.json`.
  The docked seat then moved with the holder: `wingman-dock-reference-2026-12-03.json`
  is the earlier cycle seat moved by that correction (1.47 mm up, 0.85° tilt), and the
  assets use the same registration re-expressed in that seat frame
  (`wingman-holder-registration-2026-12-03-seat.json`; the holder does not move in the
  base frame). Projects whose dock is the old cycle seat now show the holder at its
  pre-calibration place relative to that seat. The calibrated cycles are
  `projects/tool-change-cycle-calibrated-{plain,force}-2026-12-03.json`.
  The operator then hand-guided a seated and a just-outside pose (21:07): the seat
  agrees with the calibrated one within 0.7 mm, but the slot runs 7.7° from the
  model's slot axis (yaw was not re-probed; the 12-01/02 gravity pose pair gives
  8.5°). The taught seated pose is now the dock datum
  (`wingman-dock-reference-2026-12-03-taught.json`), the holder is turned about it
  to match (`wingman-holder-registration-2026-12-03-taught.json`, the asset build
  source), and the cycles on those poses are
  `projects/tool-change-cycle-taught-{plain,force}-2026-12-03.json`.
- **Model reference.** The Nov 28 home fit leaves a 2.23 mm J4/J2 gap and about
  0.74° docked-face tilt; it is not validated encoder accuracy.
- The holder CAD registration and the v2 adapter are provisional prototypes;
  software checks do not qualify them mechanically.

## Development server

For development, run `npm start` for the API and `npm run dev` for the Vite UI at
<http://127.0.0.1:5178>. The Vite proxy targets the normal port 8776. A separate
test server (`--port 8877`, above) is simulation only unless explicitly given a
hardware profile and the execution flag.

## Use Motion Studio

1. Adjust joint angles and modeled finger travel, or drag joints in the 3D view.
   Use **Save editor pose** while the editor is open to save the displayed pose.
   Editors start closed. Each pose's slider icon expands compact joint controls
   directly beneath that pose, with a short expansion animation (disabled for
   reduced-motion preferences). **New pose** opens the current preview for saving
   a new editor pose. **XYZ position & IK** reveals the Cartesian controls. The XYZ sliders edit the tool position
   along one world axis while preserving orientation and the other coordinates;
   unreachable targets are rejected. They do not command hardware or certify a
   collision-free path. **Position target (IK)** solves an XYZ
   endpoint with free orientation.
2. Add saved poses to **Sequence**. Drag the numbered grip to reorder steps;
   the insertion marker shows the destination and cards animate into place.
   Numbers update automatically. Throughout Motion Studio a **pose** is a place
   (absolute joint angles) and a **move** is relative (X/Y/Z distances from
   wherever the previous step left the arm); a move is never tied to a pose.
   A **Go to pose** step stores a snapshot (copy) of its pose and tool; it is not
   linked to the pose library.
   **Add logic** offers **Go to pose**, **Move (relative XYZ)**, **Force move**, **Timed pause**,
   **Repeat block**, and **Gripper action** only when the gripper is selected.
   A Move takes relative X/Y/Z distances in millimeters along robot-base axes,
   starting at the preceding step’s endpoint (or the plan’s live/editor start for
   the first step), with tool orientation fixed. Repeats apply the delta again
   from each new endpoint. Enter a nonzero displacement, then plan to check the
   complete straight path; unreachable or colliding paths are rejected without
   substituting a joint detour. Go to pose starts as a copy of the editor
   pose; expand **Edit pose** to enter J1–J6 targets, displayed relative
   to measured Home for Wingman. Gripper projects also expose finger travel.
   **Force move** is a Move (at most 100 mm) with a planned force, for pushing through
   resistance, for example pulling the Wingman out of its holder or pushing it
   back in, where the holder drives the latch levers (TripleA: about 30–40 N
   resistance; robot force must stay ≤ 100 N). Its peak tool speed is capped at
   20 mm/s, TripleA's default tool-change speed. The stroke waits for the tool:
   while the TCP lags the commanded stroke by more than 1.5 mm, plan time slows,
   and at 3 mm it stops, so the command never stretches the arm's servo spring
   far ahead of a stuck tool (at the dock that spring is only ~1.9 N/mm along the
   slot, and each newton of lag tilts the tool ~0.15°). A tool that breaks free
   and runs more than 1 mm ahead pulls the command up to it at up to twice the
   stroke speed rather than being pulled back.
   The set force (1–100 N, default 35 N) is an assist: it targets zero at 0.5 mm
   of lag and the full force at 2 mm, rising over 0.4 s and easing off over
   0.15 s (full scale). A force move ends only at its end point: plan time stays
   there, the assist keeps building while the tool is short, and once the tool is
   within 0.7 mm for 0.3 s the assist fades over 0.5 s. If the tool springs back
   more than 1 mm while it fades or for 0.2 s after, the tool is not seated (the
   latch was not actuated) and the run ends in a powered hold. So does a stroke
   held back for 4 s without 0.5 mm of progress, or one still short of its end
   after 4 s.
   **Press to seat** (for pushing a tool into its holder) ends the stroke on
   force and contact instead of the taught end point. **Auto** (the default)
   turns it on when the force move ends where the tool is next returned to its
   holder (each joint within 0.02 rad of the return transfer, with no other
   force move or transfer between); **On** and **Off** override that. The plan
   segment shows `press: "auto"` when it was turned on automatically. At the end the full set
   force is applied along the stroke whatever the lag, plus 10 N downward (each
   ramped in over 0.4 s), for at least 0.7 s. The tool is seated once it has
   stopped (less than 0.1 mm deeper in 0.3 s) at least as deep as the latched
   tool measured when this run picked it up at the same dock, less 0.3 mm
   (without a pickup in the run: within 0.7 mm of the end). The press then fades
   over 0.5 s, and spring-back of more than 1 mm from the pressed depth means the
   latch did not release the tool: powered hold. Running 2.5 mm past the end
   without meeting the holder stop, or staying short of the required depth for
   4.7 s, also ends in a powered hold, and the message gives both depths.
   An optional **Press force** sets the force for the final press only (blank:
   the stroke's Force). During the press, gravity plus press torque may exceed
   J4's 5 N·m rating up to 8 N·m (RS00 peak 14 N·m; drive `limitTorque` 14),
   with J1–J3 at 11 and J5–J6 at 5 N·m (operator approval 2026-12-03). Time
   above any rating is limited to 1.5 s per press: if the tool has not seated by
   then, the press ends in a powered hold. Traces record `over_rated_s` and the
   peak press torques per joint. A tool transfer after a force move also requires the TCP within
   1 mm of the dock along that stroke's axis; otherwise the dock wait ends in a
   powered hold after 5 s. The first straight-line step after a tool return
   (the lift away) is gated the same way with no force: if it is held back for 1.5 s, the tool is probably still latched and
   the arm holds instead of dragging the holder. A joint move after a return
   is not guarded, and neither is the pull-out after a pickup. The planner converts the force at the TCP into per-joint
   torques (Jacobian transpose) and rejects a stroke that needs more than the
   motors' rated torque (11 N·m on the RS06 J1–J3, 5 N·m on the RS00 J4–J6;
   reseller summary of the RobStride spec). About 35 N along the holder slot
   needs roughly 4.3 N·m on J4, so J4 caps that stroke near 40 N. The assist is
   added to sent commands only; holds and stops never carry it, and it is dropped
   for the rest of the step if gravity plus force exceeds rated motor torque.
   Traces record it as `force_nm`, and `force_moves.strokes` gives each stroke's
   result, maximum lag and lead, held and seat time, peak assist and spring-back;
   `dock_waits` records the axis error. Trajectory time lags wall time while a
   stroke waits.
   These edits change only the sequence. All movement types save their own
   tool/load selection and support a step-speed override. A timed pause holds the preceding pose for
   0.05–30 seconds, then continues. Drag moves or pauses inside a repeat block
   and choose 2–20 total runs; drag them back out to remove them from the block.
   Blocks move together and do not nest. Children are numbered 2.1, 2.2, etc.
   Keyboard: focus the grip, press Space, use Up/Down to choose a slot,
   Right/Left to enter/leave a repeat, Enter to place, or Escape to cancel.
   Reordering supports undo/redo; reduced-motion preferences disable animation.
3. Add measured workcell boxes in **Scene**. The visual grid is not a floor
   obstacle. Collision checks cover the modeled arm and enabled boxes.
4. Choose **Motion speed**, **Motion ramps** and **Between poses**, then **Plan sequence**. When
   connected, the server reads a fresh robot start pose. Otherwise it uses the
   editor pose. Changing the editor does not move the physical robot.
   For a joint, Delta XYZ or Force move, check **Step speed** to override only that
   arm movement. Uncheck it to inherit the global speed; ramps remain global.
5. Play, pause, or scrub the preview at 1×, 2×, 4×, or 8×. Export the project to retain poses, steps,
   and obstacles; export the trajectory for calculations. Editing or importing
   a project invalidates its plan and requires replanning.

Repeat blocks are expanded before planning into at most 60 executed steps and
the existing five-minute maximum. Each repetition is checked, including the
return from its last pose to its first. Per-step speeds and saved tool loads
are retained. Preview highlights the child step and current run; exported
trajectory segments retain their source step and iteration. Empty or excessive
repeat drafts can be saved, but must be fixed before planning. A timed pause is
an automatic dwell; operator-controlled Stop/Pause and its powered-hold behavior
are unchanged. No indefinite wait, automatic tool swap, or unimplemented logic
is offered in the menu.

Process-isolated sequence planning has a two-minute wall-clock deadline, including
model preparation, every expanded repeat, dense collision validation and optional
tool dynamics analysis. Joint moves are collision-checked at their timed
samples. Delta XYZ/Cartesian strokes are collision-checked evenly along the path
at ≤1 mm of TCP travel (and no coarser than joint moves); their denser timed
samples (≤0.25 mm, ≥50 Hz) check only the pose tolerance. Checks run in
parallel: up to four helper processes rebuild the same geometry (they must report
the same tool identity) and run the unchanged collision query on their share,
while the planner reports the first collision in path order. Helpers exit with
their planner. Tool transfers reuse the worker's cached geometry for each scene.
Every sample keeps the same density and collision margins; a
deadline leaves samples unchecked and rejects the plan. Expiry never accepts a
partial trajectory. Pose queries and jogging
retain their shorter deadlines. Planning does not start physical motion.

Use **Connect**, **Capture live pose**, and **Disconnect** in the upper-right header.
**Settings** contains **Hotkeys**, **Import project**, and **Export project**.
The camera lock and joint-circle toggle sit beside **Isometric**, **Front**, and
**Top**. Hold **Shift** and drag anywhere on the model to pan; camera lock
blocks orbit, pan, and zoom. Hiding the circles preserves existing joint locks.
The pose editor’s compact −/+ buttons adjust joint angles by 1° and XYZ by 1 mm.
Hover or focus an info
button for larger explanatory text.

To teach a pose by hand, first use **Connect** in the header.
Support the arm with all installed motors off, position it manually, enter a
name at the top of **Pose library**, and click **Save robot pose**. Each click
requests fresh telemetry and saves the measured pose directly into the library,
also displaying it in the editor. It works with both the gripper and Wingman.
The button never enables torque or commands motion. Capture requires verified
joint setup, matching project/installed tools, fresh healthy feedback, and
motors off (or stable powered teaching after its gain transition, described below).
An out-of-bounds measurement is rejected rather than clipped;
capture is not a collision certification. Plan and preview before executing.

Use the slider icon beside a saved pose to expand its editor in place. Adjust
the sliders or numeric controls, then **Save changes** to update that pose. **Cancel edit** restores its
saved angles without changing the library. Existing sequence snapshots stay
unchanged; saved edits use normal autosave and undo/redo.

Use the pencil **Rename** icon beside any saved pose, enter its new name, and choose **Save
name** (or press Enter). Cancel or Escape discards the rename. Captures and
renames autosave, support undo/redo, and survive project export/import. Existing
sequence steps retain their saved pose/name snapshots; newly added steps use
the renamed library entry.

**Default Home** uses the same card layout as saved poses and cannot be deleted. Existing projects
receive the current Studio Home for each tool: Wingman's measured folded Home
and the gripper's Ready pose. **Set as Home** replaces the
default angles and saved tool for the selected robot configuration and is shown only inside that pose's
expanded editor. The controller dialog also offers **Set selected
point as Home** while paused. Home is stored separately from the deletable pose
library, supports undo/redo, and survives autosave and project export/import.
Older imports without Home data receive the existing Studio references.
Default Home has the same editable tool label as other poses: select no carried
tool, the bare adapter, or the pipette, then **Save tool**. Home retains its own
load/TCP snapshot through autosave, undo/redo and import/export. Loading Home
or adding a new Home sequence step uses that snapshot; changing another pose or
the editor assembly does not overwrite it. Existing Home sequence steps keep
their previous snapshots and must be re-added to pick up a new assignment.
Legacy Homes without a saved tool show **Tool unassigned**, never an inferred load.
Loading Default Home only updates the editor. Customizing it does not change
the measured angle-display reference, calibration, encoder zeros, or limits.
Pose checks distinguish actual reported collisions from joint-limit or other
validation failures. Changing the tool does not change saved joint coordinates.

Projects autosave under `rebot-project-v1` in this browser's local storage.
Existing project exports in `projects/` are retained; they are never loaded
or executed automatically. The removed Linear XY step type (replaced by
Delta XYZ) is no longer accepted on import.

With Wingman selected, **Reset to Home** loads the measured folded reference in
the editor. The six arm angle controls display angles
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

Useful shortcuts: **⌘Z / Ctrl+Z** undo; **⇧⌘Z / Ctrl+Shift+Z** redo; **C** camera
lock; **L** selected joint orientation lock; **E** numeric editor; **1/2/3**
camera views; **?** shortcut list. **Escape** pauses preview and requests Stop
if physical control is active. Joint locks clear when loading a pose or preview.

### Live sequencing (Live tab)

The **Live** tab (right panel, beside **Sequence**) builds a sequence on the
powered arm instead of planning it first. **Sequence** remains the place for
collision-checked, planned programs, tool changes and force moves.

**No collision checking.** By operator decision (2026-12-03), live moves skip
scene boxes, self-collision and the RRT planner. Joint limits, lease and
heartbeat, the drive watchdog, tracking tolerance, temperature, drive-fault
handling and the timing-overrun powered hold all still apply. Check clearance
yourself. Live sessions require the Wingman with gravity support, because the
force guard below is the only contact protection and it needs the gravity model.

**The tape.** `doc.live` stores up to 60 steps. Each step is either a **pose**
or a **move**:
- A **pose** is a place: joint angles (Home-relative angles are shown), reached
  by **Joint** (a smooth septic move) or **Line** (straight tool path with
  orientation interpolated; it is refused if IK would change arm configuration).
- A **move** is relative: X/Y/Z distances (up to 1000 mm per axis) along
  robot-base axes with the tool orientation held. It runs as a straight line
  from wherever the arm is when the step starts, so the same move taught at one
  place runs the same way anywhere else. It is never converted into a pose.

Every step also has:
- **Speed** 5–100 %. Speed scales joint velocity, acceleration and jerk
  linearly within the jog caps (45°/s, 1.5 rad/s², 16 rad/s³; tool 0.1 m/s on
  lines). The minimum move time is 0.25 s.
- **Force limit**, 3–100 N at the tool; 15 N by default.
- **Dwell**, 0–30 s at the step before the next one.

The tape can be edited while the session runs. Clicking a step selects it, and
**▶ Go** runs it now: a pose goes there, a move runs from where the arm is.
Back and Retry need a known start: they retrace the last movement when it
provably ended at the current step; otherwise they go to the nearest pose at or
before the step's start and run the moves after it. At the end of a move, Back
runs the same distances reversed. A move with no pose before it cannot be
retried (there is no known start). Touch up applies to poses only; edit a move's
distances in its settings.

**Adding steps.** **Record pose** (M) adds the measured pose after the current
step; in a session it waits for a settled hold (or a still hand in gravity
mode). **Add from project** lists **Pose library** poses, **Sequence · poses**
(Go to pose steps) and **Sequence · moves** (Move and Force move steps) and
inserts the chosen one after the current step; consecutive adds keep their
order, so Next reaches the first one. Poses stay poses and moves stay moves:
nothing is resolved into an end pose. A Force move's planned force (or its
final press, if larger) becomes the live move's force limit; no planned push
force is applied live. **New move** adds a move from typed X/Y/Z distances.
**Add whole Sequence** inserts every pose and move in planner order (repeat
blocks expanded), adds each wait to the preceding step's dwell (max 30 s) and
skips gripper steps. In a session, the picker's **▶ Go** runs the chosen pose
or move without adding it (an off-tape step: the current step is unchanged).
Poses saved for the other robot tool are refused; moves suit any tool. Live
steps carry no tool snapshot; the session's installed tool and load are used
for gravity and the force guard. **Copy to Sequence** appends poses as Go to
pose steps and moves as Move steps.

**Session.** **Start live session** enables the motors at the measured pose
(confirmation as for any execution). While it runs, the page sends a keepalive
every 100 ms. If keepalives stop for 0.35 s (tab hidden, network or browser
stall), motion takes its bounded stop. **Halt** or **Esc** holds the commanded
pose at once and keeps the session live. The floating **Pause & hold** stays the
hard stop into a fixed powered hold. **Release** still needs the arm supported.

| Key | Action |
| --- | --- |
| Space / Shift+Space | Next step / run to the end of the tape |
| Backspace | Back: retrace the last movement exactly if it started at a known step; at the end of a move, run it reversed; otherwise reach the previous step through its nearest pose |
| R | Retry the current step (retrace, or reach its start through the nearest pose, then run it) |
| M / U | Record the measured pose as a new pose step after the current one / touch up the current pose to it |
| G | Gravity mode (hand-guiding) on/off inside the session, no torque cycling |
| ← → ↓ ↑ PgDn PgUp | Nudge −X +X −Y +Y −Z +Z by 0.1, 1 or 5 mm along robot-base axes, orientation held |

Live keys work only on the Live tab, with no text field focused. Space on a
focused button activates that button. After a force trip, a held arrow key does
not resume nudging until it is released and pressed again.

**Gravity mode** (hand-guiding) switches the running session to the teaching
gains with gravity support. With no session, the **Gravity mode** button starts
one (motors on, holding the measured pose) and then switches to gravity mode;
the G key and the controller only toggle it inside a session. Turning it off, halting, losing keepalives or reaching the profile's
teaching time holds the measured pose with the commissioned gains, without
cycling torque. Hand motion cannot be retraced, so jog history is cleared.

**Controller.** **Connect controller** in the Live tab reads the same USB
controller and mapping as the Controller jog dialog (the dialog takes it over
when opened). In a session the sticks and D-pad jog continuously (no collision
checking; the force guard runs with the model baseline and the 15 N default).
While connected, every 40 ms poll sends one jog input, the direction or an
empty keepalive, so the 0.35 s input deadman stops the arm if polling stalls;
a reply slower than 250 ms, a hidden or unfocused page, or a focused text
field counts as neutral. The stick is ignored while a live run, back-off or
gravity mode is active, and outside the Live tab. After a force trip every
input must return to neutral; only a fresh deflection acknowledges the trip.
Default buttons: A or Capture records a pose (after the arm settles), B or Home
halts, − rewinds and + redoes the last movement, L1/R1/ZL/ZR and the right
stick jog joints, the left-stick press toggles gravity mode and the
right-stick press goes to the next step. GL/GR change the jog speed. Mappings
edited in the Controller jog dialog apply after reconnecting.

**Force guard.** While a goto, move, nudge, controller jog, retrace or back-off runs, each control
tick computes the external torque: reported torque minus unslewed model gravity
(including the measured bias), moving friction and drive ripple. The isolated
gravity worker supplies a damped Jacobian map (0.04 m damping, which caps
amplification near folded Home and singular poses) that turns this into a tool
force. The guard trips after three consecutive filtered ticks over any of:
- the step's tool force;
- a per-joint floor (model J1–J6: 1.5, 3.0, 2.5, 1.2, 0.8, 0.8 N·m);
- the rated torque, 11 N·m on J1–J3 and 5 N·m on J4–J6.

Thresholds double for 0.3 s at the start of a goto or move and after a joint reverses.
Nudges get no start grace. Between moves, in holds and while guiding, only the
rated ceiling applies. A rated exceedance at rest latches one hold at the
commanded pose; it does not yield step by step.

**Recorded passes.** The first clean pass of a forward goto or move step records its
residual profile against path progress (64 bins). The browser stores it on the
step, and later passes compare against it with tighter floors. A recorded
baseline is used only when all of these match exactly:
- start and end poses, mode and speed (so a move's recording applies only when
  it runs from the same start again);
- tool identity;
- gravity profile hash;
- hardware identity (signs, zero, gains, ripple, friction).

The model guard at max(force, 15 N) still runs as a ceiling, so a recording can
only tighten the guard. Otherwise the step falls back to the model baseline and
the panel says why.

**On a trip** the arm first holds the **measured** pose. This unloads the servo
spring that was pressing the contact; a reading inside the limit noise band past
a recorded stop holds the stop itself. The arm then backs off along the path it
just executed, by the tape's back-off distance (1–20 mm, default 5). The
distance is measured as tool travel, where rotation counts as the travel of a
point 50 mm from the tool. The back-off keeps the servo deflection, never walks
past the last direction reversal, and runs at most 20 mm/s. The arm then holds
until you give an explicit command: Retry, Back, a step, a nudge, Guide or
**Acknowledge**. A trip during the back-off stops motion with no further
back-off. Timing overruns, drive faults, lost feedback or heartbeat and watchdog
problems keep their existing fixed powered hold; nothing moves on its own after
those.

API (all require the live lease): `POST /api/jog/prepare {…, live: true}`,
`/api/live/run {lease, sequence, items, jog_speed, backoff_mm?}` (items: `goto`
to a pose `q`, `move` or `nudge` by `delta_m` from the arm's rest pose, or
`rewind`), `/api/live/halt`,
`/api/live/guide {on}`, `/api/live/recording {id}`. `status().live` reports the
mode (hold, moving, dwell, backoff, halted, guide), queue, trip latch, guard
readout, completions with serials, history depth and recorded ids. The trace
records `guard_force_n`, `guard_ratio`, `guard_baseline_nm` and `live_progress`.
Return Home is not offered in live sessions.

### Jog with a Nintendo Switch 2 Pro Controller

Install the optional USB reader once with `sh scripts/controller-setup.sh`.
Its pinned HID/USB packages live in `.runtime/controller-venv`, separate from
the live robot environment. macOS also needs libusb (`brew install libusb` if
it is not already installed). No additional server or login service is needed.

Open **Controller jog** in the header. It automatically connects to the USB
Switch 2 Pro Controller and shows its live inputs and complete mapping. Use
**Reconnect USB** if the cable or controller was disconnected.
After updating Studio, stop and relaunch the backend while the robot is
disconnected, then reload the browser. Opening `start-motion-studio.command`
while a server is already running reuses that server; it does not load new
Python endpoints. An older backend can show the new dialog but reject its
Connect button with **Unknown API endpoint**.
The current dialog also requires jog protocol 7 before enabling jogging or
Return Home, so a backend without latched fault hold cannot be used through
the updated controls. Support the arm and disconnect before restarting.
USB initialization and button/report decoding use the protocol documented in
[RoboDrop/Switch2Controller_PF400](https://github.com/RoboDrop/Switch2Controller_PF400).
Only Nintendo USB `057e:2069` is opened; connecting this input device never
connects CAN, enables robot torque, or changes host networking. Initialization
may take several seconds after reconnecting the cable. The reader exits when
the dialog closes or stops polling for five seconds. It is never started on
application launch or import.

Jogging controls the physical robot only. Connect the robot using the header,
match the installed tool and select the current carried assembly in the pose
editor, then open the dialog and choose **Start robot jogging**. The selected
load and TCP are retained for gravity support, XYZ jogging and rewind/redo.
Missing carried-load data blocks startup; preparation alone never changes the
active load or commands motors. Editing a pose during jogging does not change
the powered session's load. This button enables a position hold, then accepts
velocity commands from the sticks and buttons. Let go of both sticks and release
all buttons first. Controller jogging has **collision checking disabled** in
robot jogging, including startup and live monitoring.
Recorded joint travel limits remain active; the operator watches clearance.
There are no additional confirmation checkboxes. Ordinary sequence planning and
playback retain their collision checks.

| Control | Default command |
| --- | --- |
| D-pad up / down, left / right | World X + / −, Y + / −; fixed tool orientation |
| Left stick up / down | World Z + / −; fixed tool orientation |
| Left stick horizontal | Unassigned |
| Right stick left / right, up / down | J5 + / −, J4 + / − wrist movement |
| L1 / R1 (L / R) | J6 wrist rotation − / + |
| L2 / R2 (ZL / ZR) | J1 base rotation − / + |
| − / + | Rewind / redo the last completed jog movement |
| A or Capture | Save point to the shared pose library |
| X | Rename the selected saved point |
| GL / GR | Decrease / increase jog speed by 10% |
| Y | Reset jog speed to 30% |
| B or Home, or Escape | Pause jogging |

The defaults match the custom layout used to teach the latest docked poses:
right-stick horizontal and vertical are both reversed, with a 15% dead zone.
**Restore default mapping** restores this layout; saved browser overrides still
take precedence on reopening the dialog.

**Edit commands & directions** changes each stick axis, reverses direction,
assigns buttons, and adjusts the dead zone. Mappings persist in this browser.
J1 and finger travel are available as alternative mappings; Wingman never
commands J7. C is not exposed by this USB report profile. Translation, joint
rotation and finger motion are separate groups: the strongest group wins,
while X/Y/Z can combine for diagonals. The new directional defaults replace the
previous layout; saved point/action buttons and dead-zone preferences are retained.

Jogging is continuous and has no fixed move distance. At 100%, requested rates
are up to 100 mm/s translation, 45°/s joint rotation, or 10 mm/s nominal per-finger
travel. The speed slider spans **1–100%**. Sticks use a quadratic response outside
the dead zone for fine movement near center while retaining full speed at full
deflection. The controller is polled every 25 ms. Short velocity transitions
replace the old 700 ms look-ahead; releasing a stick requests braking immediately,
without finishing a long queued move. Acceleration and braking remain smooth.

The motor loop stays at 50 Hz. Kinematics and joint-limit calculations use one
isolated worker; there are no collision queries or collision-worker pool during
jogging. Gravity support remains active for Wingman, with its calculations in the
existing isolated worker. On macOS, explicit execution acquires a temporary
user-initiated latency-critical activity and gives only the CAN worker
user-interactive thread QoS, after the planning workers are warm and before
enabling motors. The activity remains through powered holds and ends after
motor disable; it prevents idle system sleep during that session without
changing persistent power settings. Import, startup and telemetry connection
do not acquire it. Failure to establish the protection blocks motor enable.
These OS scheduling hints cannot guarantee deadlines or remove Python GIL
contention. Encoder feedback, tracking, temperature, motor watchdog,
and browser/input lease checks remain in force. Repeated identical button input
renews the input lease without rebuilding movement history. Jog curve sampling
never waits for the jog planning/history lock: it can follow the already
approved curve and its bounded stop while that lock is busy.
Lost input (350 ms), B/Home/Escape,
closing the dialog or switching away stops jogging. Stopping still takes the time
and distance needed to decelerate. A joint-limit message identifies the joint;
choose another direction, reduce speed, or release and retry. XYZ commands also
need a reachable direction from the current arm configuration.

Each press of **−** retraces one completed jog movement, including its curved
path, and **+** redoes it. A movement runs from a stationary start until the arm
stops again; changing direction without stopping stays in the same movement.
A press during jogging first brakes to a settled hold, then starts the retrace.
Retracing uses the recorded pace, reduced when the selected speed is lower.
The same joint limits, input timeout and bounded stopping apply. **B**, Pause,
focus/input loss, or a new direction interrupts a retrace. An interrupted retrace
clears the old history because its endpoint has changed. A fresh jog after rewind
replaces the redo branch. History belongs to the current powered jogging session
and retains up to 32 movements within a bounded 12,000-span buffer; an overlong
single movement resets history. It is separate from project Undo/Redo.

**Return to Home** in Controller jog is a single-click physical-motion command
within an already powered jogging session. Release the sticks and direction
buttons, then click it. Studio brakes to a settled hold, plans from that held
position to the selected tool's Default Home, and executes the server-retained
route on the same motor session. Unlike manual jogging, this route and live
feedback are collision checked against the session's scene. Invalid limits,
collisions, stale starts, or failed planning block the return and report why;
no limits or collision exclusions are relaxed. Return speed is conservative,
using the lower of the project speed and the jog slider fraction (with the
planner's minimum speed), and the project ramps.

Keep the dialog focused and the controller connected. Pause, B/Home/Escape,
input loss, closing the dialog, or a new direction cancels the return using the
existing Stop behavior: powered hold with gravity support, torque off otherwise.
The return ends in a powered hold; it never releases motors automatically.
Wait for **Home reached**, verify the physical resting position and support the
arm, then double-click **Release motors**. A saved Home is a requested shutdown
position, not certification that the arm can support itself without power.
After returning, release motors before starting another jogging session.

**Stop robot** uses the existing independent stop path (powered hold with gravity
support; torque off otherwise). **Release motors** requires a double-click; if
assigned to a controller button, two distinct presses within 0.7 seconds are
required. Resuming after focus or input loss requires releasing the sticks and
buttons first; this does not move or home the robot.

Saving while jogging brakes smoothly and waits for a settled
hold, then saves fresh **measured** angles rather than target or clipped angles.
Enter the next point's name before capture, or select and rename any saved point
in the dialog. Points and renames use the normal project autosave, undo/redo and
export/import; existing sequence snapshots retain their original names/poses.

## Removable Wingman tools and taught poses

The pose library supports the bare tool-side adapter and the adapter with the
reinforced v2 harness and completed INTEGRA pipette. Select the tool under
**Pose library → Current pose tool**, or load a saved pose to use its tool as
the starting state. Each saved pose and sequence move has its own editable tool
label. There is no separate carried-tool confirmation in Settings. Selecting a
tool changes the editor only; it never connects hardware, enables motors or
moves the arm. The original seven-motor gripper versus six-motor Wingman choice
still requires disconnection.

**Scene → Tool holder** places the holder from a frozen snapshot of the saved
`docked` pose. Editing that library pose does not move the holder. **Settings →
Load model & tool tip** edits sourced mass properties and TCP. Poses and sequence
steps retain independent snapshots; changing a library pose does not rewrite
existing steps. Edit a sequence step's tool label directly to change its snapshot.
Old unassigned poses must be assigned before planning a removable-tool sequence.

A sequence may start and end with different carried-tool states. For example,
use the bare adapter on the first move, then move to `docked` with **No carried tool** selected,
then leave with another no-tool pose. The approach uses the carried geometry;
at the dock a one-second stationary transfer interval switches to the docked
geometry and unloaded wrist. To pick it up, arrive without the tool and select
the adapter on the departure pose. Transfers are accepted only at the saved
coupling transform, with both before/after collision checks. A direct change
between two carried assemblies or a load/TCP relabeling is rejected: return the
carried assembly first. This model describes one fixed holder and one removable
assembly per transfer; it does not invent an additional rack or latch actuator.

The starting tool shown in Sequence comes from the first movement step, including
inside a repeat block or after an initial pause. It is already carried at the
start; a different editor tool does not create an initial tool transfer or require
a dock visit. Starting joint coordinates still come from the editor or fresh live
feedback. Set the first move's tool label to choose the starting assembly. **Physically Execute** uses that selected
starting load and the server-retained transfer schedule. **Start gravity teaching**
uses the current pose's load. Motor-off capture records the selected pose load;
powered capture must match the active session. Loading or editing a pose while
motors are off does not alter a running session's gravity model.

Preview, exported trajectories, offline dynamics and live collision/gravity
workers follow the same transfer schedule. Worker models are prepared before
motor enable. At a transfer, playback waits at the checked dock target for up to
five extra seconds, keeping position stiffness and gravity support applied so
the latch can seat under contact resistance. Arrival uses the existing 0.015 rad
joint tolerance and a fresh, stable encoder-position window, rather than a single
noisy firmware velocity reading. While waiting, trajectory time stops; motor
commands, feedback/collision/tracking checks, Stop, lease, watchdog and any run
deadline remain active. Gains, effort limits and collision allowances are unchanged.
Once settled, the full one-second transfer interval begins; subsequent sequence
steps shift by the actual wait. A blocked or unsettled latch times out into fixed
powered hold without declaring a tool change or automatically retrying.
A fresh result for the new model is required before departure, and feedforward
changes retain the existing slew limits. Failed transfer checks cancel motion
into powered hold. Traces retain the nominal schedule, actual dock waits and active
tool index, with capacity for the added waiting time. There is no
physical attachment sensor: these are operator-declared tool states and nominal
geometry, not proof that the mechanical changer latched. Existing fresh-start,
lease, watchdog, bounds, collision, temperature and fault checks remain active.
Controller jogging uses the selected pose's tool/load and TCP for the whole
session. It supports the bare wrist, removable adapter and pipette assembly;
changing the carried tool during a powered run requires a planned dock transfer.

Default estimates are **156 g** for the bare tool side and **470 g** for the complete
pipette assembly. The [TripleA datasheet, E-3](https://triplea-robotics.com/wp-content/uploads/TripleA-robotics_WINGMAN_Brochure_Datasheet_WM1-P-.pdf)
lists the tool side at 156 g. The supplied CAD is treated as an assumed INTEGRA
VIAFLO single-channel family; the [INTEGRA product description](https://www.integra-biosciences.com/sites/default/files/documents/Product_Description_VIAFLO_2022.pdf)
and operating manual did not establish its exact SKU or weight. **200 g for the
complete pipette is a guess**, not a manufacturer specification. Harness mass is
about 102 g using the user's PLA/20% infill instruction, assumed density
1.24 g/cm³, six 0.4 mm walls and eight 0.15 mm caps; add a 12 g fastener/liner allowance.
Printed shell/interior volume is integrated on a 0.6 mm voxel grid. Stock parts use
uniform CAD volume for COM/inertia; aggregate tensors use the parallel-axis theorem.
No disposable tip or liquid is included. The stationary holder and existing
robot-side wrist mass are excluded from these payload totals.

**Settings → Load model & tool tip → Use estimated load** populates editable mass properties. New pose tool selections use these estimates when no saved load is available,
preserving existing saved load inputs and the selected TCP. Full assumptions and source mesh hashes are in
`docs/hardware/wingman-tool-load-estimates-2026-11-30.json`; runtime values are in
`public/robot/tools/wingman/attachments/load_estimates.json`. Reproduce them with
`.runtime/cad-venv/bin/python scripts/estimate_tool_loads.py` (offline CAD environment
only). Replace estimates with measured values in **Assembly mass properties**, then
teach/reassign poses and replan with the revised load. This does not
retroactively rewrite saved pose or sequence load snapshots.

For scene-only docking, expand **Scene → Tool holder**, load the docking pose,
then choose **Pick up tool in preview** or **Return tool in preview** while disconnected. The holder stays
fixed and the assembly changes parent between rack and wrist. These preview
transfers only change the current editor tool state. Import
`projects/wingman-docked-preview.json` to inspect the supplied geometry; it never
executes automatically.

The supplier's **30 mm assembled stack** places the tool mounting face 6 mm
beyond the existing coupling reference. The holder's separate CAD registration
is provisional: the saved joint pose alone does not measure its mechanical
mount. Source hashes, transforms and limitations are in
`public/robot/tools/wingman/attachments/manifest.json`; the actual saved reference
is retained in `docs/hardware/wingman-dock-reference-2026-12-01.json`, with the
previous reference retained alongside it. The project
`projects/rebot-holder-at-docked-2026-12-01.json` applies that Docked reference
consistently to scene, pose, sequence and Home snapshots while preserving joint
angles and carried tools. The supplied
upper pipette body is retained at its original scale. The missing lower chamber,
collar and bare nozzle now come from `best_estimate_pipette_v2_symmetric_mm.stl`,
rigidly registered and joined through the overlapping neck. The head and upper
grip are unchanged; no disposable tip is invented. Source hashes and the exact
registration are in `docs/cad/pipette-completed-v1/`. The default TCP is now the
estimated bare nozzle end. Existing saved TCP entries are preserved; choose
**Use model tip reference** to reset one explicitly. Measure the operating tip
before physical use.

**Assembly mass properties** accepts the complete carried mass in kg, COM in
meters from the coupling reference, and a symmetric positive inertia tensor in
kg·m² about COM, expressed in coupling-frame axes. Include fasteners, liners and
the pipette; record the measurement or estimate source. Missing load data blocks
loaded execution until supplied. With sourced load
data and the optional physics environment installed, planning calls the offline
calculator in a bounded separate process and reports sampled joint effort.
Exported tool plans carry the active recorded joint limits into that calculation.
The Wingman model has six degrees of freedom; its legacy seventh array slot is
zero. It uses the existing estimated wrist mass/COM with an explicitly labeled
uniform-box wrist inertia approximation, never the removed gripper inertials.

An optional project `tool_scene.effort_envelope` object accepts `limit_nm` (six
positive joint-effort limits) and `source`. Exceeding it rejects the plan;
static overload reports that slowing cannot resolve it. Without an envelope,
effort is reported without claiming load-dependent timing qualification. These
are sampled rigid-body estimates, not certified maxima or actuator ratings.
Loaded playback requires the isolated
physics calculation and rejects sampled static or dynamic efforts exceeding the
existing gravity support envelope. Live compensation remains static gravity
feedforward; inertia is used for planning analysis, not a new inverse-dynamics
controller. No gains or limits are widened.

Rebuild the source-derived assets with
`./scripts/python.sh scripts/build_wingman_assets.py --attachments`. This leaves
the commissioned robot-side asset manifest intact. The pipette CAD union can
also be rebuilt with `--reconcile-pipette` in the isolated CAD environment,
using the dependencies recorded with its source registration. Each removable part's
collision is a few convex pieces (holder 7, tool side 26, saddle 31, cradle 7,
pipette 7) cut from the source surface by recursive planes, so together they
enclose every source triangle. A piece may fill concavities up to 3 mm deep
(4 mm on the scanned pipette) and openings narrower than 12 mm, and is then
replaced by an enclosing polytope at most 0.25 mm larger; the holder fork stays
open. Harness and pipette pieces may fill space occupied by the other rigidly
carried parts. The pieces only ever add clearance loss; they never omit surface.
The robot-side changer, adapter and wrist rotor remain one hull each. The holder, robot-side changer/mounting adapter, and removable
tool-side connector are allowed to contact each other in both attached and docked
states. Their collision meshes are separated from the wrist rotor and carried
harness/pipette, so the allowance does not exempt those parts, arm links, or
workcell obstacles. The same rules apply to pose checks, planning and isolated
live geometry workers. This contact allowance does not verify holder registration,
physical latch engagement, prototype fit/strength, mass distribution or controller
tracking.

## Connect and control this robot

### Use the Wingman without a gripper motor

After the supported shutdown and physical tool replacement, start the updated
Studio and reload the page. While disconnected, choose **Settings → Installed
tool → Wingman v2 + robot side · 6 motors**, then connect normally. The driver
registers only CAN IDs 1–6: it never queries, enables, commands, or waits for J7.
Pose editing, XYZ IK, joint moves, preview, recording, motor-zero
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

Changing between the gripper and Wingman motor assemblies requires a disconnected
controller and discards retained plans
and geometry caches. With a hardware profile, the choice is saved atomically
as `"tool": "wingman"` in that profile; without a profile, it lasts for the
server session. `"tool": "gripper"` (also the legacy default when omitted)
restores all seven motors and the original model. Refit the original assembly
before selecting it and reconnecting. The seven-entry calibration arrays retain
J7's mapping for this return; recording six joints does not recalibrate J7.

Project exports retain their tool selection. Import and undo never change the
six/seven-motor hardware assembly: resolve that mismatch in Settings before planning.
Removable carried tools are selected directly on poses and sequence steps.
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
Offline rigid-body effort calculations support Wingman using the estimated
wrist mass/COM and carried-load data; the CAD/trajectory benchmark supports both tools.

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

In the upper-right header, **Connect** starts telemetry without enabling
motors. **Capture live pose** copies the measurement to the editor.
Collision checks of live feedback treat a reading up to the limit noise band past a
recorded stop (about 0.1°; e.g. J3 compressing the folded-Home bumper) as the arm resting
on that stop (`hardware.geometry_pose`). Larger overruns are still checked as measured, and
tracking, holds and traces always use the raw measurement.
Plan and preview, then open **Sequence** and double-click **Physically Execute**. Execution requires the
launch flag, verified configuration, a matching fresh start, and a valid server
plan. A single click does not execute. Keep the controlling page open. Use one
Motion Studio tab: every tab autosaves the same browser project, so the footer
warns when another tab is open.

Without gravity support (including the original gripper), the arm holds its final
pose until **Stop & disable torque** in **Sequence**. Disconnect also
releases the adapter. Stop, heartbeat loss, feedback faults, temperature,
tracking error, and collision faults disable torque; support the arm if it could
fall. Connecting at an out-of-range pose is allowed for observation, but planning
and execution remain blocked. Do not widen limits to silence a pose warning.

### Gravity-assisted teaching and playback

The server automatically loads the estimated bare-Wingman model from
`config/gravity.wingman.json` when Wingman is installed. No manually certified
profile, qualification boolean, or hash needs to be supplied. The model uses
published/CAD/print estimates: approximately 210 g for the complete wrist
assembly, with a provisional COM 22 mm forward of link6's origin. These are not
measured values or a physical accuracy claim. The existing execution flag and
explicit motor-enable confirmation remain required. Launching never enables
motors. The original gripper retains its existing controller behavior.

`--gravity-profile /path/to/load-data.json` is an optional engineering override;
`config/gravity.example.json` is an incomplete template for that override.
Missing/invalid load data, mismatched assembly geometry and nonzero attached
payloads block execution instead of silently falling back.

An isolated gravity worker computes static gravity effort using the existing
model transforms and explicit installed mass/center-of-mass data. During sequence
execution, collision checks run in a separate isolated worker so dense geometry
does not delay gravity updates. Each worker processes at most one pending pose;
both retain the 250 ms deadline, and gravity retains the 0.03 rad pose-lag guard.
Tool transfers require fresh results from both workers for the new tool model.
Both workers are prepared before motor enable and closed with the session.
Playback adds
bounded, rate-limited feedforward to the commissioned position gains. At the
sequence endpoints it reports the measured joint error against the unchanged
0.003 rad (0.17°) accuracy target. This is informational: playback follows the
planned timing, including when that accuracy target is missed. The final report
updates while the motors hold the final target. It does not learn torque, accumulate integral correction,
change saved angles, or automatically return Home. Absolute tool accuracy and
repeatability still require measurement; friction, compliance and calibration
errors are not eliminated by a gravity model.

The base joint (J1) also receives a 0.5 N·m Coulomb friction feedforward while
the trajectory or jog commands J1 velocity, shaped by tanh(velocity / 0.01 rad/s).
It is zero at rest, during gravity teaching and in cached powered-hold commands,
and stays below the ~0.8 N·m breakaway measured on 2026-12-01, so it cannot move
J1 by itself. Without it, J1 stick-slip (about 0.9° lag at kp 50) bent straight
Delta XYZ strokes by 2–4 mm. Gains, limits and stop behavior are unchanged; traces
record the setting under `friction_feedforward`. Held endpoints keep their
existing J1 static error because no friction is applied at rest.
J2 and J3 receive smaller moving-only terms fitted from the same Y-stroke traces
(J2 0.07 N·m Coulomb + 1.2 N·m·s/rad viscous; J3 0.2 N·m Coulomb moving positive
and 0.4 N·m moving negative, from the 2026-12-02 free-air Y trace). Each joint's
friction feedforward is clipped to ±0.8 N·m. The local hardware profile runs
J1 at kp 150 / kd 8.3 and J4–J6 at kp 100 (kd scaled by √2) since 2026-12-02.

The gravity profile may also carry `measured_bias_nm` (six values within ±1.5 N·m)
with a required `measured_bias_source`. It is added to model gravity everywhere
support is computed, including holds and teaching, and is still subject to
`max_effort_nm` and the slew limit. The installed constants (J2 −0.194, J3
+0.673 N·m) were fitted together with the link4 correction below from the 12-02
and 12-03 two-direction static surveys with the bare adapter (see Control and
tuning state). It has not been surveyed with a picked-up tool; repeat the
survey for that load.

Optional physical corrections (the installed profile uses a link4
`link_moment_corrections` since 2026-12-06; no base tilt):
`base_up_tilt_rad` ([rx, ry], within ±0.05 rad) rotates the support direction for
a base that is not level, and `link_moment_corrections` (per link1–link6, kg·m,
norm ≤ 0.05) adds a first mass moment, the same as moving that link's centre of
mass without changing its weight. Either requires `gravity_fit_source`.
`scripts/fit_gravity_physics.py` fits them to an evidence file's per-pose residual
table (default the 2026-12-03 refit) with the same leave-one-pose-group-out
scoring and writes a report and a proposed fragment to
`.runtime/analysis/gravity-physics-fit/`; it never edits the profile. On the
2026-12-03 holds (2026-12-06 run): base tilt does not help (held-out J2 rms 0.23
→ 0.27 N·m); constants plus a link4 moment (+0.040, −0.007, 0 kg·m) give J2/J3
0.188/0.096 N·m against 0.177/0.148 for the installed interpolated bias (J3 −35%,
J2 +6%, aboveDock J2 worse). The J2/J3 residual changes with J4 (J3 +0.94 to
+0.46 N·m across the J4 sweep), which no J1–J3 bias table can represent. Not
adopted: that is an operator decision after new holds, ideally with a tool carried.
After release, the retained measurement is labeled **Previous run**; it is not
an accuracy result for a newly edited or failed plan. Relative Delta XYZ moves
start at the previous planned endpoint. A saved joint pose, including Home,
sets an absolute target and does not inherit earlier Cartesian offsets.

In **Settings → Gravity Support**, click **Start gravity mode** once to power
the arm. Teaching follows Seeed example 9's basic control: a half-second smooth
transition from holding gains to Kp=15 / Kd=2.5, then each position target follows
the measured joint position with gravity feedforward. These values match the
current RS `profiles.basic` configuration, rather than the older wiki's 2/1
example. There is no fixed-Home drift check or low movement-speed latch.
Once the state says `teaching`, guide the arm and click **Pause & hold position**.
Enter a name in **Pose library** and click **Save robot pose** while the motors
hold. Click **Resume gravity mode** to teach another position without releasing
torque; the same half-second transition starts from the current held pose.
You can also save while stationary in hand guidance.
Saving still requires stable, fresh measured feedback and all six motors running.
The six-motor Wingman model, calibrated mappings, collision worker, and 50 Hz
commissioned command rate remain in use. No automatic Home route is copied.
See [the pinned source and adaptations](docs/hardware/gravity-support.md).

In this mode, **Pause & hold position**, the teaching deadline, heartbeat loss,
or motion outrunning a fresh gravity calculation ends
guidance/playback and enters a powered position
hold. Full position gains and the last valid gravity effort are retained; there
is no automatic restart or return route. A stable paused teaching session can
resume explicitly from its controlling browser tab; paused playback requires
release and replanning. **Release motors** is a double-click
torque-off action, available in the panel and the floating controls on every
tab. Release ends a normal powered pause in Ready, without requiring a restart;
actual faults remain faults. A paused guidance session displays its reason
beside the release control. During an established gravity-supported run,
software faults (including timing overruns), stale/missing feedback, geometry
failures, and failed CAN sends cancel motion and latch a fixed position hold.
Recovery retains the last transmitted position, zero velocity, commissioned
position gains and last valid gravity effort. It does not require a fresh
encoder packet before attempting to retain support, recompute a route, resume
motion, re-enable a stopped motor, or clear a fault. Faults remain visible.
Repeated hold errors do not unwind into global torque-off cleanup. Every joint's
hold send is attempted even if another send fails. A confirmed drive fault or
temperature cutoff sends zero effort once to that joint, then stops refreshing
it; other joints retain hold attempts. Recovery never calls the blocking
acknowledgement-based disable API. Feedback reads use the existing background
receive cache instead of competing with its unbounded receive drain.
The UI reports unverified support and unavailable joints instead of claiming
that the arm is held when feedback or communication cannot verify it.

Only explicit Release, disconnect, or server shutdown disables all motors after
a fully enabled supported run. Interrupted startup and execution without gravity
support retain their existing shutdown behavior. Fault holds cannot resume motion
in the same session. Support the arm before explicitly releasing motors.
The 300 ms drive watchdog is unchanged: a host/process/CAN outage can still
expire it before software recovers, and this code must never re-enable that
motor. This change removes software-triggered cascading torque-off; it cannot
guarantee support through a drive, power, or host outage. The November 29 stall's
initiating cause remains unproven; fake-motor tests are not physical validation.

Load data is bound to the tool assembly. Model/controller/configuration changes
while a server is running require restart, and traces retain the loaded source
and load-data identities. [Gravity support setup](docs/hardware/gravity-support.md)
records the estimates, limitations and supported checks to perform before relying
on physical repeatability. No motor fault protections are disabled or auto-cleared.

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

**Settings → Command updates** selects 50, 100, 200 or 400 Hz for this server session;
the profile's `control_hz` is the startup rate (the branch profile uses 200). The
live force guard smooths and debounces per tick (alpha 0.3, three ticks) as
measured at 50 Hz, so it runs on its own 20 ms cadence at any command rate; Live
sessions are allowed up to 200 Hz. 400 Hz is evaluation-only: one tick takes about
2.3 ms, 1.9 ms of it six blocking USB sends, so ~9 % of 400 Hz ticks are skipped
(368 Hz delivered on the arm) with no tracking gain over 200 Hz. Every other part of
the powered loop is timed in seconds. On the arm, 200 Hz cut J2 tracking error
~15 % (max ~25 %) against 50 Hz with no skipped ticks or overruns.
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

1. **Connect**, support the arm, and leave all motors off.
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
planning. Sequence execution still rejects collisions, out-of-bounds starts,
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
enable. Sequence startup holds the fresh live pose with the verified profile gains, then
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

**Between poses** (saved with the project, off by default) chooses **Stop at
each pose** or **Flow through poses**. With flow-through, where two Go-to-pose
moves (or two edges of one move's detour) meet with no wait, tool transfer,
gripper/finger change, Delta XYZ or Force step between them, every joint that
keeps its direction passes the shared pose at the smaller of the two segments'
average speeds; a joint that reverses or is still stops as before. Durations,
start and end times, limits and every other stop are unchanged: the septic gains
end-velocity terms (`motion.blended_septic`), which with those speeds stays
monotone between the poses and never exceeds the rest-to-rest velocity,
acceleration or jerk peaks. Each blended piece is verified numerically and
collision-checked again on its new curve at the normal joint resolution; a hit
fails planning with the blended step named. The arm no longer settles at a
passed-through pose, so its endpoint report there is a pass-by reading. Plans
carry `blending.passes_through` and segments `blend_through`.

**Wrist in free space** (saved with the project, off by default): **Soft between
poses** blends J4–J6 to the hardware profile's `free_space_wrist` gains (kp/kd per
joint, validated as no stiffer than the commissioned gains) over 0.3 s after a run
of Go-to-pose moves starts and back before it ends; every other step, every hold,
teaching, jog and Live stay stiff. A soft plan is refused when the profile has no
such gains. Measured 2026-12-06 (kp 30, kd 3.9/3.1/3.1): wrist torque jitter fell
~30 % but J4 tracking RMS rose 0.31° → 0.76° and tool-point error 1.2 → 2.1 mm with
unchanged wobble, so stiff remains the recommendation.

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

**Export motion trace** retains commanded/measured positions and velocities,
tracking error, raw encoder positions, temperatures, motor states, feedback ages,
and command timing for startup, trajectory, and five seconds of settling.
Fault diagnostics are retained with the trace. Export after stopping, before
another run replaces it. Export (and `GET /api/trace`) is refused while any motor
may be powered, including holds and jogging: building a large trace can pause the
control loop longer than the motor watchdog. Release motors first.
Gravity runs additionally retain model feedforward, profile identity, powered
waypoint position errors, pause diagnostics, and up to 60 seconds of extra powered-hold diagnostics. Trace motor
arrays remain six entries for Wingman; no J7 query or command is introduced.
Trace capacity covers the five-minute maximum trajectory, the permitted startup
alignment, and five seconds settling at either rate. Numeric columns are
preallocated; row reconstruction and serialization happen on export outside
the motor loop. Per-motor host send times, feedback sequence IDs and receipt
timestamps remain available. Missed deadlines are recorded and skipped, without
catch-up bursts. The 150 ms overrun threshold, lease and watchdog limits are
unchanged; supported timing interruptions use the latched fixed hold described above.
The CAN deadline wait uses monotonic deadlines and waits of at most
1 ms, checking explicit release before each wait. Powered macOS sessions use
`mach_wait_until` directly, initialized before motor enable, instead of Python's
`time.sleep`/`nanosleep` path. Other platforms and the emergency wait fallback
use relative sleeps. There is no busy spin or catch-up burst. This also avoids macOS CPython
3.11's wall-clock-based timed `Event.wait`, which an isolated native clock-fault
test stretched from 20 ms to roughly 269 ms. The same injected clock fault
leaves the replacement wait near 20 ms. This establishes and removes a concrete
stall mechanism; it does not prove that a clock discontinuity caused the saved
November 29 incident. No host clock, scheduling configuration, drive watchdog,
or hardware connection is changed by the regression test.
Bounded overrun metadata retains the first/latest interruption, its control
stage, scheduled/observed times, command ages and total count, including a late
wake-up that occurred before a feedback sample could be recorded.
Traces also retain the applied scheduling policy, per-cycle process CPU time,
deadline-wait entry/return (both monotonic and wall-clock time),
and the last 16 garbage-collection intervals at an overrun. Comparing wall,
control-thread CPU and process CPU time helps distinguish execution work from
waiting; GC remains enabled with unchanged thresholds. These diagnostics do not
by themselves prove which thread or OS policy caused a stall.
The December 1 controller-jog trace recorded a 242 ms deadline wait where about
17 ms remained, triggering the unchanged 150 ms interruption limit. The process
used only about 3 ms CPU during that wait, with no overlapping recorded GC pause;
the earlier wall-clock wait fix was already loaded. That evidence locates the
stall in the wait interval but does not identify its OS/native/GIL trigger.
The direct Mach wait removes the Python nanosleep path as a possible source;
it is a mitigation, not proof that this incident cannot recur. Traces now retain
the longest individual wait slice and its requested/actual duration. Their
summary reports interruption count and maximum observed command age at an
interruption separately from normal motion-sample intervals, which previously
could appear healthy despite a late-wake cancellation. OS scheduling, interpreter,
USB, power and drive outages can still interrupt control and expire the watchdog.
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

## Model provenance and maintenance

The separate [Wingman pipette harness v3](docs/cad/wingman-pipette-harness-v3/README.md)
is a dry-fit redesign with a raised lower edge, rear finger-rest capture, and
thin fit gauges. V2 failed physical fit: ejector interference, looseness and
upward slipping were reported. V3 requires an actual ejector/fit check before
printing the full mount; CAD checks alone do not validate the mechanism.
The requested [1 mm-per-side clearance revision](docs/cad/wingman-pipette-harness-v3-1mm/README.md)
provides 2 mm total nominal clearance and retains the original v3 files separately.
The [earlier v1 design](docs/cad/wingman-pipette-harness-v1/README.md) retains the
original photo-based ejector estimate; v2 preserves a conservative open front corridor.
It is offline design work; its payload and geometry are not installed in
Motion Studio's bare-Wingman model.

`public/robot/joint_profile.json` is the shared commissioned baseline for joint
limits and CAD-origin corrections. Applied recordings override limits through
the local hardware configuration; Python and the browser use the same active values. It references the
immutable encoder recording in `docs/hardware/recordings/`. Configuration maps
motor coordinates into those model coordinates; preserve both when maintaining
the robot. J7's physical jaw spacing remains unmeasured: the displayed travel is
nominal per-finger URDF travel, not jaw gap.

Collision meshes preserve disconnected CAD shells and selected concave patches.
`scripts/build_collision_parts.py` omits shells wholly enclosed by another kept
hull (internal screws, bearings, inserts); the collision union is unchanged.
Modeled self-contact uses a 0.5 mm overlap threshold: smaller overlaps do not
block planning, startup, or live collision monitoring. Reported blocking overlaps
retain their full penetration depth. This operator-selected tolerance allows
shallow CAD intersections; it does not establish physical clearance. Controller
jogging bypasses these collision checks. Configured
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

`npm test` runs the Python tests through `scripts/run_tests.py`: one interpreter
per test class, at most eight tests per shard, in parallel (`REBOT_TEST_JOBS`
sets the number of jobs). Failing shards print their full output. A single
module still runs with `./scripts/python.sh -m unittest tests.test_planning -v`.

The normal suite exercises model geometry, trajectory derivatives, project
validation, pose editing, command encoding, telemetry, recording, execution
leases, watchdogs, gravity virtual work, waypoint accuracy reporting, teaching interruptions,
and fault handling using fake motors. It sends no physical
CAN traffic. Physics tests run separately when the optional environment is
installed. Test control changes in simulation before considering an explicitly
authorized, attended robot run. Contributor constraints are in [AGENTS.md](AGENTS.md).
