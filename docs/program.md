# Extending Motion Studio

Read [project rules](../AGENTS.md) before changing code. See the [operator guide](operator-guide.md) for controls and units.

## Where a change goes

| Concern | Owner |
| --- | --- |
| Import, defaults, measured capture, Home, holder snapshots | `web/src/document.js` |
| Ordering, repeat paths, starting and inherited tools, plan payload | `web/src/sequence.js` |
| Library editing, offsets and the step menu | `web/src/panels/PosePanel.jsx`, `PosePositionEditor.jsx`, `SequenceEditor.jsx`, `StepFields.jsx` |
| Pose comparison and direct manipulation | `web/src/coordinates.js`, `poseInteraction.js`, `Scene.jsx` |
| Session lease, heartbeat, command ordering, history and retained plan | `web/src/main.jsx` |
| Live projection, cursor, rewind, trips and recorded passes | `web/src/live.js` |
| USB polling and mappings | `web/src/liveController.js`, `controller.js`, `panels/ControllerJogDialog.jsx` |
| Request validation, plan retention and command dispatch | `rebot_planner/server.py` |
| Path generation, timing and coupling control | `planning.py`, `motion.py`, `cartesian_motion.py`, `docking.py` |
| Model, carried assemblies and isolated workers | `model.py`, `tool_loads.py`, `planning_worker.py`, `collision_monitor.py` |
| Live inputs and motor commands | `jog.py`, `jog_stream.py`, `force_guard.py`, `hardware.py` |

## One program, two execution paths

The document stores library snapshots in `poses` and one editable list in
`steps`. Add commands make copies. A change to a saved pose leaves existing
steps intact. Record pose uses fresh measured encoder data and creates both
copies in one history edit. Each edit invalidates the retained plan. The
browser serializes the project, never an execution lease.

| Project kind | Planned path | Live projection |
| --- | --- | --- |
| `move` | Absolute pose in `q` | `pose` sent as `goto` |
| `delta_xyz` | Relative translation | `move` with `delta_m` |
| `force_xyz` | Translation with assist | Boundary |
| `tool_change` | Stationary transfer at the taught dock | Boundary |
| `gripper` | J7 per-finger opening | Boundary |
| `wait` | Stationary dwell | Added to preceding compatible motion when possible, otherwise a boundary |
| `loop` | Expand before planning | Expand into unique occurrence IDs |

A boundary stops queue construction. Never skip a step or implicitly convert
a push to a Live contact setting. Each step may keep Live-only options under
`live`. The plan serializer removes those options and browser IDs. The
server owns the retained trajectory and rechecks the start before execution.
Only explicitly refused geometry queries can retry on worker contention.

`start_tool` describes the assembly already present. A first movement
can supply it when unspecified. `inheritTools` derives saved motion snapshots
after adding, reordering or removing rows. The planner resolves the carried
assembly again in expanded execution order with `inherit_tools: true`.
A Tool change never inserts an approach. It checks the taught coupling
transform and changes the carried geometry at W2. Ordinary changes also
switch support there. A paired Dock line schedules the support change at W3.
Switching the motor assembly is a separate disconnected hardware operation.

## Frames and effort

Store radians, meters, seconds, newtons and newton-meters. Wingman keeps a
zero seventh slot. The UI converts lengths to mm. For coupling positions
p₁ and p₂ the base displacement is p₂ − p₁. The tool displacement is
R₁ᵀ(p₂ − p₁), where R₁ rotates the first coupling frame into the base frame.
The result stores only the translation and frame. Every execution resolves
it from its own start, including repeated steps. Poses can differ in orientation
while the resulting stroke holds its starting orientation. New moves use
`frame: "tool"`. An absent frame means base for historical moves. Continuous
controller inputs distinguish tool_x/y/z from legacy x/y/z in the base frame.

Wingman Dock line stores `kind: "force_xyz"` with `dock_line: true` and no
manual effort field in Program v2. Optional `slot_tilt_rad` and
`seat_push_m` (≥ 0) on the W2–W3 line define that transfer's seat
(`docking.seat_transform`); all its legs and the Tool change keep the seat
orientation, and transfer legs translate in the W2 holder frame. `peak_effort: true`
selects `force_guard.PEAK_NM` for that line's allocation. `seat_overtravel_m`
(return W3–W2 only) adds virtual axial travel past W2 to `DockControl`'s force
law; it never changes the path. `seat_force_n` (return W3–W2 only, up to 100)
replaces both: `DockControl._seat_push` ramps to that total axial force at W2,
holds it for `SEAT_HOLD_S`, releases it, and only then does the arrival check
start. `DockControl.watch_seat` ends the push early on the J6 seating signature and never
stops the run. `docking.SeatShift` then returns to the pickup W2 and lifts along the entry path.
Only drive peak torque and `CHANGE_MAX_N` may reduce it. Do not add another
limit, pause or halt to this push without asking Neil (decision 2026-12-26). The planner request uses `kind: "dock_line"`
with the marker so that older servers reject it. Capability and retained plan
both have `dock_protocol: 1`. Resolve roles after repeat expansion. A marked
transfer has three explicit legs. A standalone line has no transfer. Only
`tool_changes[].load_transfer` selects the gravity event separately. Use
`plan_tool_scene(..., support=True)` for the gravity target and the default
for geometry. The display uses the same schedule. Runtime docking events
bind the incoming force-move index at its exact end time. Keep that controller
at its final knot during the arrival check and adjoining transfer. Never look
up the next stroke by frozen plan time or retain dock assist in a fault hold.
See [Dock line](operator-guide.md#dock-line).

An ordinary planned push stores exactly one of `force_n` or `torque_nm`. Sample the
Jacobian transpose along the path to resolve peak joint assist. The runtime
compares feedback with the last sent target, accounts for signed gravity,
friction and ripple, and excludes assist from cached holds. See
[planned push](operator-guide.md#planned-push) for ratings and changer-only
criteria. Live `step.live.force_n` is a contact threshold. Its recorded pass
requires the same path, tool, gravity and hardware identity. Isolate geometry
and recording finalization from the motor tick.

## Compatibility and tests

Project schema 1 uses `program_version: 2`. Older projects get explicit
transfer rows. A separate legacy Live take is retained for explicit append
when another sequence exists or expansion cannot fit. The first local
migration saves the original text under `rebot-before-program-v2`. A failed
load pauses autosave. Preserve old units and do not edit exported originals.
Server status advertises `live_protocol: 2` for frame-aware requests.

When adding a kind, define its import and copy rules, frame, units, inheritance,
repeat behavior, plan handler, timeline mapping and Live behavior together.
Keep numeric drafts in `NumberInput.jsx`. Use hover or focus help for guidance.
Test the behavior at its boundary using existing suites. Cover the round trip,
reordering, replay from a different start and unsupported combinations.
Use fake motors for control transitions and the simulation-only server for
browser checks. Follow the validation and reload procedure in
[AGENTS.md](../AGENTS.md).
