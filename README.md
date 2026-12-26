# Rebot Motion Studio

A local workspace for the Seeed Rebot B601-RS with the TripleA Wingman tool
changer or the original gripper. **Program** uses one sequence for planning
and Live work. Record a measured pose into both the library and the sequence,
calculate a relative XYZ move between poses, or enter a push in newtons or
peak joint assist in N·m. For a Wingman coupling stroke choose
[Dock line](docs/operator-guide.md#dock-line). It pauses travel to correct
misalignment, keeps feasible forward pressure through encoder noise and
can use the remaining rated torque to center the coupling. Validate force protection and
release travel on an instrumented fixture before contact.
Choose the starting tool once. An explicit **Tool
change** updates the carried assembly for subsequent steps.

| Task | Start here |
| --- | --- |
| Edit a pose or calculate a move | [Pose library and Program](docs/operator-guide.md#use-motion-studio) |
| Plan a push or a dock transfer | [Push settings](docs/operator-guide.md#planned-push) and [Wingman tools](docs/operator-guide.md#removable-wingman-tools-and-taught-poses) |
| Record, hand-guide, nudge or run individual steps | [Live controls](docs/operator-guide.md#live-sequencing) |
| Check hardware status or known problems | [Project status](docs/STATUS.md) |
| Change the code | [Project rules](AGENTS.md) and [extending Program](docs/program.md) |

**Clearance is the operator's responsibility.** Planned paths check modeled
self-contact, including the carried tool. Boxes, the fixed holder and a tool
left in the holder are visual references. Live sessions and manual controller
jogging skip self-checks too. The Live contact trip setting controls when a
move stops. Planned push assistance requires **Plan sequence**.

When the Wingman holder moves, open **Scene → Tool holder**, choose the newly
taught pose or Go to pose step, and click **Set holder**. This updates the
[project's holder location](docs/operator-guide.md#removable-wingman-tools-and-taught-poses)
and keeps all joint targets and tool selections. Replan before playback.

The repository moved off iCloud to `~/Code/Rebot-B601-RS` on 2026-12-01.
Absolute `~/Documents/ChatGPT/...` paths in receipts and CAD metadata are
historical records.
Bottle missions, camera/vision services, grasp policies and damping/tuning
harnesses were removed on purpose and are not coming back without a new request.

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
| `./stop-rebot.command` | Disable torque, disconnect and stop the launcher-owned server (support the arm first). If the server does not answer, asks you to confirm robot power is off |
| `npm test` | Python suite in parallel shards (`scripts/run_tests.py`, `REBOT_TEST_JOBS`) plus `node --test` |
| `npm run build` | Build the UI into `dist/` (meshes are served in place from `public/robot/`) |
| `./scripts/physics.sh -m unittest tests.test_physics -v` | Offline physics tests (optional environment, `./scripts/physics.sh --install`) |
| `./scripts/python.sh -m rebot_planner.server --port 8877` | Separate simulation server for UI checks |
| `npm start` + `npm run dev` | API plus Vite dev UI at <http://127.0.0.1:5178> (proxies to port 8776) |

The suite uses fake motors and sends no CAN traffic. Run a single module with
`./scripts/python.sh -m unittest tests.test_planning -v`.

A launcher reuses a running server. Before updating, check fresh
`/api/status` telemetry for an idle session and every installed motor off.
Preserve the trace before shutdown. Disconnect and wait for `disconnected`,
then use `./stop-rebot.command` and the appropriate start launcher. Reload the
Studio tab and verify the loaded source hashes, profile and command rate in
`/api/status`. Restore telemetry only if it was connected before the update.

## Operating rules while the arm is powered

- **Check fresh motor states before CPU-heavy work.** Wait for every motor to
  be off before tests, builds, CAD/physics scripts, large trace analysis or trace export. The control
  loop is a Python thread (200 Hz by default). GIL contention or OS scheduling
  delays can push a cycle past the 150 ms overrun limit, which cancels motion into
  a powered hold, or past the 300 ms drive watchdog. Run analysis after Release.
- Trace export (`GET /api/trace`) is refused while any motor may be powered.
- Support the arm before Release, disconnect or a restart. Removing torque is not
  a safe stop for a gravity-loaded arm.
- Starting the server, importing a project, running tests and building the UI
  leave CAN disconnected. The telemetry launcher explicitly connects after startup.
  No launcher enables torque.

## Architecture

```
browser (React + three.js, web/src)  ──HTTP──>  rebot_planner.server (one process)
                                                 ├─ planning.py / motion.py / cartesian_motion.py
                                                 │    └─ collision helper pool (≤4 processes)
                                                 ├─ hardware.py  ── single CAN owner, control thread
                                                 │    ├─ isolated gravity worker  (process)
                                                 │    ├─ isolated self-collision worker (process)
                                                 │    └─ jog_stream / planning_worker (process)
                                                 └─ trace.py (preallocated, exported only when idle)
offline only: physics.py + scripts/calculate_physics.py (.runtime/physics-venv)
```

| Location | Responsibility |
| --- | --- |
| `web/src/main.jsx` | Shared document, history, playback, connection state, live-session lease and layout |
| `web/src/panels/` | Pose library, Program step editor, Live controls, scene, tool, hardware and controller jog |
| `web/src/live.js`, `liveController.js` | Derive Live actions from Program rows, track completed moves and poll the USB controller |
| `web/src/Scene.jsx`, `poseInteraction.js`, `coordinates.js` | 3D view, direct pose editing and frame transforms for pose differences |
| `web/src/document.js`, `sequence.js`, `history.js`, `toolScene.js` | Project validation, preview sampling, undo/redo, tool state |
| `rebot_planner/model.py` | Profile, kinematics, seed-local IK, CAD self-collision queries |
| `planning.py`, `motion.py`, `cartesian_motion.py`, `docking.py` | Routes (direct, RRT detours, straight Cartesian, force moves, blending), timing |
| `hardware.py`, `command_limits.py` | CAN connection, motor mapping, gain validation, command bounds, supervised execution, friction and ripple feedforward |
| `gravity.py`, `tool_loads.py` | Gravity profile (bias, physical corrections), tool loads, dock transfers |
| `collision_monitor.py`, `planning_worker.py`, `jog_stream.py`, `jog.py` | Independent self-collision and gravity workers, Live moves, nudges and back-off |
| `force_guard.py` | Live-session force guard and recorded-pass baselines (pure numpy, CAN-thread safe) |
| `control_timing.py` | macOS QoS, Mach deadline waits, GIL switch interval, timing/GC evidence; no CAN I/O |
| `trace.py`, `joint_recording.py` | Run diagnostics, passive encoder recording and recorded-limit setup |
| `switch_controller.py` | Nintendo Switch 2 Pro Controller reader (separate venv) |
| `server.py`, `request_pool.py` | Local HTTP API; never connects hardware at startup. Fixed request threads, two reserved for Stop, Release and Live halt |
| `physics.py`, `benchmark.py` | Offline rigid-body and speed-sweep calculations |
| `scripts/` | Launch helpers, `run_tests.py`, asset builders, ripple/gravity fitting, offline validation |
| `public/robot/` | URDF, meshes, collision parts, shared `joint_profile.json`, Wingman runtime assets |
| `config/` | `hardware.local.json` (active, tracked profile), `hardware.rebot.json` (2026-11-14 commissioning), `hardware.example.json`, `gravity.wingman.json` |
| `docs/` | Status, operator guide, hardware evidence (`docs/hardware/`), mechanical design (`docs/cad/`) |
| `projects/` | Current tool-change cycles, taught poses and sweep projects cited by evidence; never executed automatically |
| `tests/` | Python and JS regression tests with fake motors and native CAN capture fixtures |

Python paths are relative to `rebot_planner/`. Ignored local state: `.venv/`,
`node_modules/`, `dist/`, `.runtime/` (logs, CAN lock, server pid, calibration
receipts, joint surveys, physics/controller venvs, `.runtime/analysis/`).
Superseded evidence, CAD and project exports live outside the repository in
`~/Code/Rebot-B601-RS-archive/`.

## Hardware

- Seeed B601-RS arm: RobStride RS06 on J1–J3, RS00 on J4–J6 (and on the J7
  gripper). MIT commands over 1 Mbps CAN via motorbridge 0.6.0, host `0xFD`,
  IDs 1–6 with Wingman (1–7 with the gripper), 300 ms drive watchdog.
- Dedicated UTC-T01 / XCAN-USB adapter, identified by USB identity, owned
  exclusively by the server. `scripts/python.sh` loads the bundled macOS PCBUSB
  library for this process only; it never changes host networking.
- TripleA Wingman tool changer with a PLA v2 adapter (prototype), a fixed holder,
  and an INTEGRA pipette harness under design (`docs/cad/`).
