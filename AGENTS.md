# Host network safety (user requirement)

- Never disable, restart, or toggle Wi-Fi or another internet-facing network service.
- Never add, delete, or change a default route, DNS configuration, network service order, router/gateway, DHCP mode, or persistent interface address unless the user first approves the exact command and exact network service after being warned that connectivity may be interrupted.
- A request to connect to or troubleshoot lab hardware authorizes read-only diagnostics only. It does not authorize host network changes.
- Directly connected lab devices must not be configured with a router/gateway on the Mac-side interface. Never use the Mac interface's own address as its router.
- Do not run helpers that automatically choose an active network adapter and rewrite it. Identify an adapter by stable hardware identity and get explicit approval before any change.
- Prefer application-level device selection, a dedicated labeled adapter, or a temporary narrowly scoped route/interface setup that leaves the existing internet path untouched. Verify the default route and internet reachability before and after any explicitly approved change, and define rollback first.

# Project purpose

Keep one small Motion Studio for the B601-RS: pose editing, collision-checked
sequences, supervised robot control, and offline motion/physics analysis.
Bottle missions, camera/vision automation, grasp policies, and damping/tuning
experiment harnesses were removed intentionally. Do not reintroduce them or
background services without a new explicit request.

# Where code belongs

- `web/src/main.jsx` owns shared state; `web/src/panels/` owns focused controls.
  `Scene.jsx` renders on changes, not continuously while idle. Preserve numeric
  controls, direct pose editing, XYZ IK, history, playback, and project import/export.
- `model.py` owns model/profile/geometry; `planning.py`, `motion.py`, and
  `cartesian_motion.py` own routes and their timing. All are in `rebot_planner/`.
- `hardware.py` is the single CAN owner. Keep camera processing, physics
  calculations, file serialization, and native geometry out of its control loop.
  Geometry during control belongs in the existing isolated workers.
- `physics.py` and `scripts/calculate_physics.py` are offline. Optional physics
  dependencies stay in `.runtime/physics-venv`, outside the live `.venv`.
- `public/robot/joint_profile.json` is the shared measured profile. Preserve
  commissioned mappings and the recording/evidence in `docs/hardware/`.
- `projects/` contains user exports and examples; never execute them automatically.
  `docs/cad/` contains separate design work, not app runtime assets.

# Working on this project

- Read README.md for setup, operation, module responsibilities, and units.
- Prefer removing obsolete paths and sharing existing helpers over adding another
  abstraction, service, dependency, launcher, or copy of the same implementation.
- Put disposable calculations under `.runtime/analysis/`; do not retain generated
  trial reports or source snapshots in the repository. Do not delete active CAN
  locks, server files, calibration receipts, or user recordings as generic caches.
- Startup and import must never connect hardware or enable torque. Code cleanup,
  builds, and tests do not authorize physical motion, zeroing, gain changes, or
  restarting a connected controller. Use a separate simulation server if needed.
- Preserve explicit execution confirmation, server-retained plans, fresh-start
  checks, exclusive adapter ownership, lease/heartbeat, watchdog, bounds,
  collision, tracking, and temperature checks. Stop must remain independent of
  planner locks. Every fault path must attempt to disable every motor.
- Never widen limits, suppress collision pairs, clear faults, or change calibration
  merely to make a test or a live pose pass. Keep measured feedback distinct from
  the bounded planning representation. J7 is nominal per-finger travel, not jaw gap.
- Run `npm test` and `npm run build` for control/planner/UI changes. The suite uses
  fake motors. For physics changes also run
  `./scripts/physics.sh -m unittest tests.test_physics -v`.
- For UI checks: build, then run `./scripts/python.sh -m rebot_planner.server --port 8877`
  without hardware/execution flags. Stop only the test server you started.
- Keep README.md accurate when behavior, commands, paths, or scope changes.
  Retain the host-network safety requirements above without weakening them.
