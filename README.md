# Rebot Motion Studio

A local workspace for posing, planning, previewing and supervising the Seeed
Rebot B601-RS arm with a TripleA Wingman tool changer (the original gripper is
still supported). It does four things:

- pose editing (joint angles and XYZ/IK);
- collision-checked sequence planning, including tool pick-up and return at a
  fixed holder, plus Live sessions that build sequences on the powered arm;
- supervised physical execution with gravity support;
- offline motion and physics analysis.

**Where things stand, what works and what doesn't:** [docs/STATUS.md](docs/STATUS.md).
**How to operate it:** [docs/operator-guide.md](docs/operator-guide.md).
**Rules for changing the code:** [AGENTS.md](AGENTS.md).

When the Wingman holder moves, open **Scene → Tool holder**, choose the newly
taught pose or Go to pose step, and click **Set holder**. This updates the
[project's holder location](docs/operator-guide.md#removable-wingman-tools-and-taught-poses)
and keeps all joint targets and tool selections. Replan before playback.

The repository lives at `~/Code/Rebot-B601-RS`. It was moved off iCloud on
2026-12-01; absolute `~/Documents/ChatGPT/...` paths that remain in calibration
receipts and CAD metadata are historical records, not paths the code reads.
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
| `./stop-rebot.command` | Disable torque, disconnect and stop the launcher-owned server (support the arm first) |
| `npm test` | Python suite in parallel shards (`scripts/run_tests.py`, `REBOT_TEST_JOBS`) plus `node --test` |
| `npm run build` | Build the UI into `dist/` (meshes are served in place from `public/robot/`) |
| `./scripts/physics.sh -m unittest tests.test_physics -v` | Offline physics tests (optional environment, `./scripts/physics.sh --install`) |
| `./scripts/python.sh -m rebot_planner.server --port 8877` | Separate simulation server for UI checks |
| `npm start` + `npm run dev` | API plus Vite dev UI at <http://127.0.0.1:5178> (proxies to port 8776) |

The suite uses fake motors and sends no CAN traffic. Run a single module with
`./scripts/python.sh -m unittest tests.test_planning -v`.

A launcher opens an already-running server without replacing it. After a code
or profile change, with every motor off and the session idle, run
`./stop-rebot.command`, then `./start-rebot.command`, and reload the page.
`/api/status` reports the loaded source, profile hashes and command rate.

## Operating rules while the arm is powered

- **No heavy CPU work on the host while any motor is on**: the test suite,
  builds, CAD/physics scripts, large trace analysis or trace export. The control
  loop is a Python thread (200 Hz by default). GIL contention or OS scheduling
  delays can push a cycle past the 150 ms overrun limit, which cancels motion into
  a powered hold, or past the 300 ms drive watchdog. Run analysis after Release.
- Trace export (`GET /api/trace`) is refused while any motor may be powered.
- Support the arm before Release, disconnect or a restart. Removing torque is not
  a safe stop for a gravity-loaded arm.
- Startup, import, tests and builds never connect hardware or enable torque.

## Architecture

```
browser (React + three.js, web/src)  ──HTTP──>  rebot_planner.server (one process)
                                                 ├─ planning.py / motion.py / cartesian_motion.py
                                                 │    └─ collision helper pool (≤4 processes)
                                                 ├─ hardware.py  ── single CAN owner, control thread
                                                 │    ├─ isolated gravity worker  (process)
                                                 │    ├─ isolated collision worker (process)
                                                 │    └─ jog_stream / planning_worker (process)
                                                 └─ trace.py (preallocated, exported only when idle)
offline only: physics.py + scripts/calculate_physics.py (.runtime/physics-venv)
```

| Location | Responsibility |
| --- | --- |
| `web/src/main.jsx` | Shared document, history, playback, connection state, live-session lease and layout |
| `web/src/panels/` | Pose library, sequence editor, Live tape (`LivePanel.jsx`), scene, tool, hardware and controller-jog panels |
| `web/src/live.js`, `liveController.js` | Live tape logic; USB controller polling inside Live sessions |
| `web/src/Scene.jsx`, `poseInteraction.js` | 3D view and direct pose editing; renders only on change |
| `web/src/document.js`, `sequence.js`, `history.js`, `toolScene.js` | Project validation, preview sampling, undo/redo, tool state |
| `rebot_planner/model.py` | Profile, kinematics, seed-local IK, CAD collision queries |
| `planning.py`, `motion.py`, `cartesian_motion.py` | Routes (direct, RRT detours, straight Cartesian, force moves, blending), timing |
| `hardware.py`, `command_limits.py` | CAN connection, motor mapping, gain validation, command bounds, supervised execution, friction and ripple feedforward |
| `gravity.py`, `tool_loads.py` | Gravity profile (bias, physical corrections), tool loads, dock transfers |
| `collision_monitor.py`, `planning_worker.py`, `jog_stream.py`, `jog.py` | Isolated geometry processes so native work never blocks motor commands; live goto/nudge/back-off planning |
| `force_guard.py` | Live-session force guard and recorded-pass baselines (pure numpy, CAN-thread safe) |
| `control_timing.py` | macOS QoS, Mach deadline waits, GIL switch interval, timing/GC evidence; no CAN I/O |
| `trace.py`, `joint_recording.py` | Run diagnostics, passive encoder recording and recorded-limit setup |
| `switch_controller.py` | Nintendo Switch 2 Pro Controller reader (separate venv) |
| `server.py` | Local HTTP API; never connects hardware at startup |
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
