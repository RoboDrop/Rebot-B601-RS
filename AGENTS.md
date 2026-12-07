# Host network safety (user requirement)

- Never disable, restart, or toggle Wi-Fi or another internet-facing network service.
- Never add, delete, or change a default route, DNS configuration, network service order, router/gateway, DHCP mode, or persistent interface address unless the user first approves the exact command and exact network service after being warned that connectivity may be interrupted.
- A request to connect to or troubleshoot lab hardware authorizes read-only diagnostics only. It does not authorize host network changes.
- Directly connected lab devices must not be configured with a router/gateway on the Mac-side interface. Never use the Mac interface's own address as its router.
- Do not run helpers that automatically choose an active network adapter and rewrite it. Identify an adapter by stable hardware identity and get explicit approval before any change.
- Prefer application-level device selection, a dedicated labeled adapter, or a temporary narrowly scoped route/interface setup that leaves the existing internet path untouched. Verify the default route and internet reachability before and after any explicitly approved change, and define rollback first.

# Project purpose

Keep one small Motion Studio for the B601-RS: pose editing, collision-checked
sequences, live (on-arm) sequence building, supervised robot control, and
offline motion/physics analysis.
Bottle missions, camera/vision automation, grasp policies, and damping/tuning
experiment harnesses were removed intentionally. Do not reintroduce them or
background services without a new explicit request.

# Location, scope and live-arm hazards

- The repo is `~/Code/Rebot-B601-RS` (moved off iCloud on 2026-12-01). Older
  `~/Documents/ChatGPT/...` paths in receipts and CAD metadata are historical
  records; do not rewrite them, and never put the repo back under iCloud.
- Never run heavy CPU work on this host while any motor may be powered: the
  test suite, builds, CAD/physics scripts, large trace analysis or trace export.
  The control loop (200 Hz by default) is a Python thread; GIL contention or CPU saturation can
  exceed the 150 ms overrun limit or the 300 ms drive watchdog. Check fresh
  telemetry (`/api/status`: phase and motor states) first, or wait for Release.
- Keep the trace guard: `GET /api/trace` returns 409 while any motor may be
  powered. Do not move trace building or serialization into the control loop.
- Current tuning is listed in `docs/STATUS.md` ("Current control tuning"):
  moving-only friction feedforward on J1–J3 in `hardware.py` (J3 direction-dependent),
  the J1–J3 drive `torque_ripple` feedforward and gains (kp 150 J1–J3, 100 J4–J6)
  in `config/hardware.local.json`, and in `config/gravity.wingman.json` link3/link4
  `link_moment_corrections` with J2/J3 `measured_bias_nm` constants (fitted
  2026-12-06 to two-sided static holds; evidence `docs/hardware/gravity-link3-fit-2026-12-06.json`,
  `gravity-distal-fit-2026-12-06.json`; folded Home is a contact rest, not a fit target).
  `config/hardware.local.json` is tracked: commit every tuning change with its
  measured source in the message. Gains must stay inside each drive's MIT range
  (RS06 kd ≤ 100, RS00 kd ≤ 5); `hardware.check_mit_gains` enforces it because
  motorbridge clamps silently.
  The ripple phase is tied to motor zero; it disables itself if `model_offset`
  changes, so refit from new slow sweeps after any re-zero. Change these only
  from new measured traces, and record the source next to the value.
- The released folded-Home rest (J4 motor resting on J2, J4 ≈ -0.003 rad) is
  modeled as ~0.5 mm link2/link5 overlap. On operator direction (2026-12-03)
  only that pair has a 0.7 mm allowance (`LINK2_LINK5_REST_CONTACT_M`, evidence in
  `docs/hardware/folded-home-rest-contact-2026-12-03.json`); all other pairs keep 0.5 mm.
- Live collision geometry uses `hardware.geometry_pose`: readings within the
  limit noise band past a recorded stop (e.g. J3 on the folded-Home bumper) are
  the arm resting on that stop (operator request 2026-12-02). Larger overruns,
  tracking, holds and traces keep the raw measurement, except the live-session
  unload hold (force trip, guide end), which commands that projected pose because
  a reading past the stop cannot be commanded; the trip keeps the raw reading.
- Live sessions (Live tab, operator decisions 2026-12-03; see
  `docs/operator-guide.md` "Live sequencing"): no collision checking (no scene, self-collision or RRT planner);
  Wingman with gravity support required, because the force guard
  (`force_guard.py`, model baseline on a step's first pass, then its recorded
  pass, with the model guard always kept as a ceiling) is the only contact
  protection. A force trip holds the measured pose, backs off a few mm (1–20,
  default 5) along the path it just executed, then holds until an explicit
  operator command. That back-off is the only automatic motion after a guard
  event. It never resumes the original motion. Overruns, drive faults, lost
  feedback or heartbeat and watchdog problems keep their fixed powered hold. Do
  not widen guard thresholds, grace or the back-off without new measured traces
  and operator direction. Keep guard work in the CAN thread to small numpy;
  finalize recordings off it.
- Command rate: 50/100/200/400 Hz per server session. The live force guard runs on
  its measured 50 Hz cadence (`GUARD_PERIOD_S`) at any rate; Live sessions are
  refused above `LIVE_MAX_CONTROL_HZ` (200). Keep guard filter/debounce changes
  tied to new measured live traces.
- Soft free-space wrist (`soft_wrist`, profile `free_space_wrist`) is opt-in and
  measured worse for tracking; never let it apply outside Go-to-pose runs.
  Stiff steps (per-step `stiff`, profile `stiff_gains`, operator request
  2026-12-06) apply only to steps the operator marks, never to holds, waits,
  teaching or Guide; `stiff_gains` stays between the commissioned gains and
  twice them, inside each drive's MIT range. `ControlTiming` owns the session's
  GIL switch interval; restore it on every exit path.
- Sequence blending (`blend`, off by default) never retimes: it only adds end
  velocities to Go-to-pose edges inside the bounds proven in `motion.py`, and
  each blended curve is re-checked. Keep stops at waits, transfers, gripper,
  Cartesian and force steps.
- Gravity physical corrections: the installed profile uses link3/link4
  `link_moment_corrections`; `base_up_tilt_rad` is supported but was rejected by
  the fit. Change either only from a new fit and new holds. Do not re-enable
  drive-cogging cancellation in Guide/teaching (J3 runaway, 2026-12-06) until the
  J3 torque offset in `docs/STATUS.md` is explained.
- Known open issues and owed hardware checks are in `docs/STATUS.md` (J3 torque
  offset, J5 residual, holder slot friction, host timing stalls, server thread
  exhaustion). Do not paper over them by widening limits, tolerances or timeouts.

# Where code belongs

- `web/src/main.jsx` owns shared state (including the live session lease,
  keepalive and keys, because tab switches unmount panels); `web/src/panels/` owns
  focused controls; `web/src/live.js` holds pure live-tape logic and
  `web/src/liveController.js` the live controller polling that main.jsx owns.
  `Scene.jsx` renders on changes, not continuously while idle. Preserve numeric
  controls, direct pose editing, XYZ IK, history, playback, and project import/export.
- `model.py` owns model/profile/geometry; `planning.py`, `motion.py`, and
  `cartesian_motion.py` own routes and their timing. All are in `rebot_planner/`.
- `hardware.py` is the single CAN owner. Keep camera processing, physics
  calculations, file serialization, and native geometry out of its control loop.
  Geometry during control belongs in the existing isolated workers.
- `server.py` serves `/robot/` meshes in place from `public/robot/`; builds do
  not copy them (`copyPublicDir: false`).
- Poses vs moves (operator request 2026-12-04): a pose is a place (joint
  angles); a move is relative X/Y/Z from wherever the arm is and is never
  resolved into or tied to a pose. Keep this wording and behavior coherent in
  the Sequence editor, pose library and Live tab. Stored kinds are unchanged:
  Sequence `move` is the "Go to pose" step, `delta_xyz` the "Move" step; live
  tape steps are `kind: "pose"` (goto) or `kind: "move"` (server item `move`).
- Sequence steps are `move`, `delta_xyz`, `force_xyz` (operator request
  2026-12-03: a Delta XYZ stroke with a planned force along it, ≤ 100 N for the
  Wingman levers), `wait`, `gripper` and repeat blocks.
  The legacy `linear_xy` step was removed; do not reintroduce it.
- `physics.py` and `scripts/calculate_physics.py` are offline. Optional physics
  dependencies stay in `.runtime/physics-venv`, outside the live `.venv`.
- `public/robot/joint_profile.json` is the shared measured profile. Preserve
  commissioned mappings and the recording/evidence in `docs/hardware/`.
- `projects/` contains user exports and examples; never execute them automatically.
  `docs/cad/` contains separate design work, not app runtime assets.

# Model references and installed tools

- `cad_joint_origins` in the shared profile adjusts only fixed model transforms.
  Keep Python `model_xml` and browser `applyJointProfile` consistent; do not also
  apply these corrections to encoder mappings or saved pose coordinates.
- Wingman's `home_reference.q` is the measured folded Home. The editor, pose
  cards, and sequence summaries display J1–J6 relative to it; stored/API angles
  retain their existing coordinates. Raw encoder telemetry is a separate
  coordinate system. Loading Home must never send a motor-zero or motion command.
- Preserve `docs/hardware/model-home-reference-2026-11-28.json` and its previous
  references. The angle-only fit matches the retained heights and green-bumper
  contact, but leaves a 2.23 mm J4/J2 gap and about 0.74° docked-face tilt.
  Do not describe it as full contact agreement or validated encoder accuracy.
  Heights use the base-plate top; no 2.17 mm spacer was added. The operator
  withdrew the “touching table” constraint. New fits need new physical evidence.
- Active recorded limits come from the local hardware profile. Propagate them
  to the editor, planner, and isolated geometry workers without rewriting the
  immutable recording or clipping saved/measured poses to make them pass.
- Keep the installed tool explicit across hardware, plans, geometry, and traces.
  Wingman has six motors: never query or command J7. Model arrays retain the
  legacy seventh slot as zero during Wingman planning; retain J7 calibration
  for returning to the gripper. Changing between gripper and Wingman motor
  assemblies requires disconnection. Removable tools are selected on poses,
  without a separate Settings confirmation. Sequence planning takes its starting
  tool/load from the first movement step, including inside repeats or after pauses;
  editor/live feedback supplies the starting coordinates. An editor-tool mismatch
  must not create an initial transfer or require a dock visit. Subsequent tool
  changes in powered runs occur only at server-planned dock transfers.
- The holder uses a frozen coupling-frame snapshot of the taught Docked pose.
  Preserve `docs/hardware/wingman-dock-reference-2026-12-01.json` and the prior
  reference. Updating a holder reference must keep project scene, pose, sequence,
  and Home snapshots consistent without changing their angles or carried tools.
  The taught datum and allowed mating contact do not certify the physical latch
  or the provisional holder CAD registration.
- Promote reviewed Wingman CAD through `scripts/build_wingman_assets.py` into
  `public/robot/tools/wingman/`, retaining source hashes and licenses. Do not add
  CAD dependencies to the live controller or use gripper inertials for Wingman.

# Working on this project

- Read README.md for setup and module responsibilities, `docs/STATUS.md` for
  what works and what is open, and `docs/operator-guide.md` for operation and units.
- Prefer removing obsolete paths and sharing existing helpers over adding another
  abstraction, service, dependency, launcher, or copy of the same implementation.
- Put disposable calculations under `.runtime/analysis/`; do not retain generated
  trial reports or source snapshots in the repository. Do not delete active CAN
  locks, server files, calibration receipts, or user recordings as generic caches.
- Startup and import must never connect hardware or enable torque. Code cleanup,
  builds, and tests do not authorize physical motion, zeroing, gain changes, or
  restarting a connected controller. Use a separate simulation server if needed.
- Standing user authorization (2026-12-01): after completing and validating
  Motion Studio updates, automatically load them instead of leaving a stale
  backend/browser session or asking the operator to restart. This authorizes
  restarting a connected controller only after fresh telemetry confirms every
  installed motor is off and the session is idle. Preserve the current trace
  before shutdown, use the existing disconnect/stop/start launchers, confirm
  disconnection completes, and restore the prior telemetry-only connection.
  Reload existing Motion Studio browser tabs and verify loaded backend source
  hashes and frontend assets match the updated checkout. Never enable torque,
  resume motion, clear faults, or release a powered arm for an update. If motors
  are on or their state cannot be verified, wait for an operator-supported stop
  rather than restarting. This is an update-completion workflow, not a background
  service or a change to startup/import behavior or host-network rules.
- Preserve explicit execution confirmation, server-retained plans, fresh-start
  checks, exclusive adapter ownership, lease/heartbeat, watchdog, bounds,
  collision, tracking, and temperature checks. Stop must remain independent of
  planner locks. Removing torque is not a safe stop for an unsupported,
  gravity-loaded arm. A control-loop timing overrun must cancel motion and
  latch a fixed powered hold when gravity support is active. Software faults,
  delayed/missing feedback, geometry failure, failed sends, and exhausted
  watchdog margin must never fall through to global motor disable. Retain the
  last commanded position and valid feedforward with zero velocity; keep all
  checks and expose unverified support. Never automatically resume, re-enable,
  clear a drive fault, or extend/disable the watchdog. Confirmed drive faults or
  overtemperature send zero effort once and stop refreshing only the affected
  joint; avoid blocking disable acknowledgements while retaining support attempts
  on other joints. All-motor disable is for explicit Release, disconnect,
  shutdown, or interrupted startup before the full supported run is established.
- Never widen limits, suppress collision pairs, clear faults, or change calibration
  merely to make a test or a live pose pass. The operator explicitly allows mutual
  contact among the fixed tool holder, robot-side changer/mounting adapter, and
  removable tool-side connector. Keep that allowance limited to the separated
  changer collision meshes in `model.py`; retain checks against the arm, wrist
  rotor, harness, pipette, and workcell obstacles. Apply the same rules in planning
  and isolated live geometry workers. Keep measured feedback distinct from the
  bounded planning representation. J7 is nominal per-finger travel, not jaw gap.
- Run `npm test` and `npm run build` for control/planner/UI changes. The suite uses
  fake motors and runs Python tests in parallel shards via `scripts/run_tests.py`
  (`REBOT_TEST_JOBS` limits jobs); see the live-arm CPU rule above first. For physics changes also run
  `./scripts/physics.sh -m unittest tests.test_physics -v`.
- For UI checks: build, then run `./scripts/python.sh -m rebot_planner.server --port 8877`
  without hardware/execution flags. Stop only the test server you started.
- Keep README.md, `docs/STATUS.md` and `docs/operator-guide.md` accurate when
  behavior, commands, paths, tuning or scope changes.
  Retain the host-network safety requirements above without weakening them.
