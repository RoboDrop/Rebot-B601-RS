# Project status

Updated 2026-12-18. See the [README](../README.md) for setup and the
[operator guide](operator-guide.md) for operating procedures.

## The system in one paragraph

A Seeed B601-RS arm (RobStride RS06 drives on J1–J3, RS00 on J4–J6) driven over
CAN from a Mac through a dedicated UTC-T01 / XCAN-USB adapter and motorbridge
0.6.0. It currently carries a TripleA Wingman tool changer (six motors; the
original seven-motor gripper is still supported) and picks a tool-side adapter
up from, and returns it to, a fixed holder. Motion Studio is one local Python
server (planning, supervised execution, gravity support, Live sessions) plus a
React/three.js UI. Nothing runs automatically: every powered run is explicitly
confirmed, and the server never enables torque on startup.

## Program revision

**Program** now shares poses, XYZ moves, repeats and pauses between planned
and Live operation. **Record pose** writes a library pose and a program step.
Offsets, moves and Live nudges support tool and base axes. **Calculate XYZ**
copies a translation between two poses. **Starting tool** and explicit dock
changes determine the carried load. Live refuses to skip a push or transfer.

Planned checks cover self-contact, including the carried assembly. The fixed
holder, docked tool and boxes are visual references. Live and manual jogging
skip self-collision checking. Planned pushes use force or peak joint assist.
The installed gravity profile and push calculations use rated motor torque.
Live trip settings remain independent of assist. See [planned push](operator-guide.md#planned-push)
for the automatic transfer constraints and trace fields.

[Dock line](operator-guide.md#dock-line) adds planned coupling-frame
correction with signed torque allocation. A marked change transfers
attachment at W2 and gravity support at W3. The overlap model assumes
holder support. On December 18 the adapter pickup and show succeeded.
The first return timed out at W3 with 2.25 mm error after assistance faded.
The next run reached W3 and completed the support switch. The W2 check
timed out with 1.45 mm position error despite only 0.17 mm axial error.
The latest revision adds transverse integral correction, holds travel
outside alignment tolerance and retains axial pressure through sub-bin
crossings. [W2 replay and fixture tests](wingman-docking-plan.md#final-insertion-at-w2)
are offline only. The measured slot direction, real load sharing, physical
flange protection, release and closed-loop stability on hardware remain
unverified. See [evidence and commissioning](wingman-docking-plan.md).

The offline Wingman calculator applies the installed link3 and link4 first
moments to potential energy and gravity effort. Its mass matrix still comes
from the rigid-body inertias. Command offsets and drive friction compensation
belong to the controller and are excluded from the physics estimate.

| Isolated startup comparison | Before | After |
| --- | ---: | ---: |
| Measured and planned starts match | 4.83 s | 1.51 s |
| Slight start drift | 4.59 s | 1.83 s |

These preflight measurements excluded CAN. They do not predict time from
click to motion on the arm. Independent workers start concurrently. Gravity
loads kinematics without collision meshes. An exact start needs no alignment
move. Small differences take only the time required by the velocity,
acceleration and jerk bounds.
Fresh feedback, motor mode, watchdog and path checks still precede enable.

## Earlier hardware evidence

These measurements predate the Program revision. The updated behavior still
needs supervised verification on the physical arm.

| Area | State | Evidence |
| --- | --- | --- |
| Telemetry, supervised execution, powered hold, fault holds | In daily use; fault and timing holds latch a fixed powered hold with gravity support | `tests/test_hardware.py`, `test_studio_safety.py`; arm sessions 11-26 to 12-06 |
| Planning: direct, RRT detours, straight Cartesian, force moves | Working. Docking sequence plan time 74 s → 24 s (parallel collision helpers, same density and margins) | `.runtime/analysis/perf-2026-12-01/` |
| Tool change at the holder | Historical cycles, including the retired final press, ran 2026-12-03 with `projects/tool-change-cycle-taught-force-v4-2026-12-03.json`. Latch is not sensed | `.runtime/analysis/undock-2026-12-03/` |
| 200 Hz command rate | 0 skipped ticks, 0 overruns, lateness ≤ 0.43 ms; J2 tracking RMS −15 % vs 50 Hz | `.runtime/analysis/metal-inspired-2026-12-06/` |
| Flow-through blending of Go-to-pose moves (opt-in) | Passes through poses at commanded speed; stopped time 3.96 → 1.46 s on Home → P1–P4 | same |
| Drive torque-ripple feedforward (J1–J3) | 2026-12-06 refit: ripple left for the servo −65/−54/−21 %, 0.8–10 Hz wobble −48/−49/−11 % (J1/J2/J3) | `docs/hardware/drive-torque-ripple-2026-12-06.json` |
| Straight Cartesian strokes | ±30 mm Y run, mean per stroke, 12-02 → 12-06 (200 Hz, refit ripple; before the 12-06 gravity refits): error vs plan 1.65 → 1.11 mm, sideways 1.19 → 1.03 mm, endpoint 1.09 → 0.86 mm, tool twist 0.49° → 0.37°, Z wobble 1.46 → 1.41 mm. The residual repeats every stroke (systematic): mostly J2 (0.31 mm of Z) and J4 (~0.2 mm sideways); J4 tracking RMS rose 0.11° → 0.15° | `.runtime/analysis/y-straightness-2026-12-02/results.md`, `.runtime/analysis/followups-2026-12-06/trace_y_mirrored.json` (`yrun.py`) |
| Live sessions, nudges, force guard and back-off | In use with Wingman and gravity support; no collision checking by operator decision | `tests/test_live_*.py` |
| Live Guide / gravity teaching | J4 drift fixed (untouched J4 moved 0.04° in 10 s, was 16°). J2–J4 travel limit (45°, re-anchored at rest) stops runaway | `docs/hardware/gravity-distal-fit-2026-12-06.json`, `gravity-link3-fit-2026-12-06.json` |
| Retired higher-gain experiment | Profile `stiff_gains` (kp 250 J1–J3 / 200 J4–J6, kd 10.7/12.9/12.9/5/5/5) blended over 0.3 s. Bare ±30 mm Y strokes, normal → stiff (12-06, 10 strokes each): error vs plan 1.47 → 1.00 mm, sideways 1.21 → 0.81 mm, Z wobble 1.55 → 1.07 mm, twist 0.42° → 0.28°, endpoint 0.91 → 0.60 mm; stroke torque noise unchanged, 0 overruns. Live stiff move verified (gains raised only while it ran) | `.runtime/analysis/wrist-tests-2026-12-06/` (`stiffrun.py`, `trace-ynormal/ystiff.json`, `live_stiff.py`) |
| Switch 2 Pro Controller jogging, rewind and redo | Working | operator guide |

## Project holder location

**Scene → Tool holder → Set holder** takes a snapshot of a saved Wingman pose
or Go to pose step. One undoable edit updates the scene, pose library, sequence
(including repeats) and Home. The planner still checks the coupling position,
orientation and self-contact on both sides of a transfer. A fixed holder is a
transfer datum and visual reference. No sensor verifies the latch.

## Unverified: hardware checks owed

Keep these checks separate from tuning changes so the source of any regression
is clear. The untouched Guide retest was completed on 2026-12-06 as part of the
J3 investigation below.

1. **Dock run at speed ~20** for the J2/J3 gravity slew change (2 → 6 N·m/s,
   commit 6acfc8d). Compare J2 tracking with
   `.runtime/analysis/undock-2026-12-03/trace-undock.json`. At speed 10 the old
   limit barely binds, so the comparison must be at dock speed.
2. **Gravity survey with a tool carried** (needs a pickup from the holder). All
   fits so far are bare-adapter.
3. **Revised execution and dock transfers.** Measure startup latency with the
   physical drives. Compare assisted arrival, pull-out, progress and J1/J4 tracking
   against the 12-03 traces using the commissioned gains. Prior runs used a
   different final press and cannot verify this implementation.
4. **Live controls.** Verify hand guidance → Pause → hand guidance, capture,
   tool-frame nudges and contact behavior with the installed load.

The Y-straightness rerun was done 2026-12-06 (table above). It predates the
commanded-torque gravity refit, so another run is optional, not owed.

## Known issues

- **J3 torque reporting differs from commanded torque (2026-12-06).**
  Across 54 two-sided static holds on four survey days,
  J3's reported torque exceeds its MIT command (feedforward + kp·error + kd·velocity
  error) by **+0.226 ± 0.081 N·m** on average, independent of approach direction.
  It is **not a constant**: 3,884 static windows from 68 traces (11-26 to 12-06)
  show it grows with load. A straight-line fit gives J3 ≈ +0.07 N·m + 4.7 % of
  commanded torque; J2 ≈ +6.8 % with no offset (both torque directions); J1 ≈ 0.
  **Load test 2026-12-06 (no added weight):** J3 was held at 50°, 70° and 92°, and J2 was
  moved to change J3's load at each J3 angle (9 two-sided holds, `j3load.py`, `trace-j3L.json`).
  At J3 70° the gap went +0.05 → +0.18 → +0.22 → +0.24 N·m as load rose 1.1 → 4.9 N·m.
  At 92° it was −0.06 at ~0 load. Load explains it (RMS 0.033 N·m vs 0.09 for a constant);
  J3's angle adds nothing. So this is the drive's torque reporting, not J3's position.
  J2 shows the same curve, and it changes sign with the torque. Over all 63 holds, for both
  RS06 joints, gap ≈ −0.07 + 0.32·tanh(τ/w) with w 2.2 (J3) / 3.3 (J2) N·m. It rises
  steeply below ~3 N·m and levels off near +0.25 above 4 N·m (`shape_fit.py`, evidence
  `docs/hardware/torque-report-shape-2026-12-06.json`). Gravity fits before that date used *reported*
  torque, but Guide and feedforward act in *commanded* torque. That mismatch
  explains the recurring J3 symptoms: Guide over-support, the parked equilibrium, the
  12-06 runaway, and the link3 fit forced to its bound.
  - Fitted on commanded torque (holds + runaway), the profile is consistent:
    link3 [0.018, −0.024], link4 [0.046, 0], J2/J3 +0.109/+0.225. link3 sits at
    59 % of its bound, and the runaway mismatch is −0.01 N·m.
    Candidate file: `.runtime/analysis/j3-torque-2026-12-06/gravity.wingman.cmd-candidate.json`.
  - **Test A** (six new two-sided holds, not used in either fit): the previous profile
    over-supports J3 by +0.15 N·m mean (RMS 0.18); the candidate gives +0.05
    (RMS 0.11). J2 is equal (RMS 0.12 for both).
  - **Test B** (untouched Guide, previous profile, also the owed Guide retest): no
    runaway, no travel-limit stop. J3 jumped +1.8° in the first 0.5 s at J3 14°,
    then held. At 50° and 70° it did not move. This matches the previous profile's
    predicted over-support (+0.19, +0.06, +0.02 N·m). J4 moved ≤ 0.22° and J5 sank
    about 1° every time.
  - **Installed 2026-12-06** (operator approval): the commanded-torque profile in
    `config/gravity.wingman.json`, plus `reported_torque_offset` (J3 +0.226 N·m) in
    the hardware profile. The Live force guard subtracts that offset from reported
    torque so it compares against the model in commanded units. The constant is a
    simplification. It is right at J3's usual working load (3.5–5 N·m) but
    over-corrects by up to ~0.28 N·m when J3 is nearly unloaded (forearm upright).
    J2 is not corrected at all (about ±0.25 N·m at heavy loads in either direction).
    Either way that is about 1 N at the tool against a 15 N default threshold. The
    better form is the tanh curve above, for J2 and J3, evaluated at commanded torque.
    Operator decision 12-06: keep the constant; the curve is not wanted. Evidence:
    `docs/hardware/gravity-commanded-fit-2026-12-06.json`.
  - **Test B rerun with the installed profile:** at J3 14° the Guide hand-over
    moved J3 0.04° (was 1.8°); 50° and 70° stayed still; J4 moved ≤ 0.02° (was
    ≤ 0.29°). 0 overruns, 0 skipped ticks. J5 still sinks about 1° (see below).
  - Scripts and traces are in `.runtime/analysis/j3-torque-2026-12-06/` (`j3survey.py`, `j3load.py`, `shape_fit.py`,
    `j3guide.py`, `extract_cmd.py`, `fit_cmd.py`, `analyse_A.py`, traces `trace-j3A/B/B2.json`).
- **A Live "go to" folded Home trips the force guard as it lands (12-06).** It is
  not a stalled queue: on arrival the folded rest takes some of the arm's weight,
  J2/J3 read ~1.1–1.8 N·m below the model, and the guard sees ~16 N at the tool
  (limit 15 N, mostly −X). It trips, backs off 5 mm along the path (J2/J3 end
  ~1.3°/1.6° above Home: the "1.6° short" seen earlier) and drops the step, so
  "home" never completes. Reproduced twice (`live_home.py`, `trace-live-home.json`;
  `live_stiff.py`). Account for this contact when choosing the last Live pose. Support
  the arm before releasing torque. A trip always requires an explicit next action.
- **J5 gravity residual** ±0.3 N·m, unexplained and asymmetric (J4 −43° vs +43°,
  J5 ±46°), so no centre-of-mass term can fit it. **Not drive ripple:** the 12-06
  slow J4/J5 sweep (`wrist-tests-2026-12-06/`, `analyse_sweep.py`) found RS00
  ripple at 140 cycles/rev (RS06: 126), phase-stable on every pass, but only
  ~0.17 N·m on J4 and ~0.08 N·m on J5. Cancelling it would need a per-joint cycle
  count in the ripple feedforward; it would not remove the J5 residual. J5 still
  sinks ~1° in untouched Guide.
- **J2 moving vs static.** Slowly moving J2 reads about −0.45 N·m against the
  static constant; untested since the 12-06 refit.
- **Gravity never surveyed with a tool carried.** All fits use the bare adapter.
  Pipette-loaded support is model-only (owed check 2 above).
- **Holder slot friction.** The tool-side connector drags in the slot during
  dock and undock (~13 N measured 12-01). Playback waits at the dock and pulls
  straight along the taught slot axis. Nothing senses the latch.
- **Host timing stalls.** Mitigated (Mach waits, isolated workers, trace guard,
  0.5 ms GIL switch interval) but not eliminated: a 185 ms overrun on 12-01
  happened under heavy host load (tests and builds), and a 242 ms wait with almost
  no CPU has no identified trigger. Never run heavy work while motors are on.
- **Server thread exhaustion (mitigated 2026-12-22).** The server log holds seven
  lockups since mid-November. Each reached the macOS limit of 8,192 threads per
  process, and then every request failed, Stop and Release included. One leak is
  measured: with the CAN adapter absent, each failed PCBUSB 0.13 `CAN_Initialize`
  leaves one thread behind, and MotorBridge 0.6.0 retries about seven times a
  second. That reaches the limit in about 20 minutes. It fits the lockups but is
  not proven for each one; the log does not record when the adapter was unplugged.
  - Requests now use fixed threads (`request_pool.py`) with two reserved for Stop,
    Release and Live halt. In simulation at the real thread limit the old server
    reset every request and the new one answered Stop and Release in 1–2 ms.
  - An idle connection closes within seconds of the adapter disappearing.
  - Still open: a run, powered hold or recording keeps its connection, so the
    library leaks until Release. Not yet tried with the physical adapter: unplug it
    while connected with motors off, and expect `CAN adapter unplugged`.
- **Workcell and model calibration.** The Nov 28 home fit leaves a 2.23 mm J4/J2
  gap and ~0.74° docked-face tilt. Probing (12-03) found the model-frame table
  dropping ~2.4 mm per 100 mm of reach; a −1.9° J2 offset only halves it, so
  calibration is unchanged. Each project stores its own taught holder location.
  The December 3 seat measurements are historical evidence. A least-squares kinematic
  calibration from many poses would replace these hand fits.
- **Folded-Home rest contact.** Released at Home the J4 motor rests on J2. Only
  that pair has a 0.7 mm overlap allowance (all others 0.5 mm) until a new
  home fit replaces it.
- **Pipette harness.** v2 failed its physical fit but still supplies the runtime
  pipette geometry; v3 (1 mm per side) has not been fit-checked. The v2 adapter
  and the holder registration are prototypes.
- **Flaky tests under load.** `tests.test_live_session` and
  `tests.test_live_stream` can fail with "the planner missed its splice deadline"
  when the parallel suite runs on a loaded host; they pass when rerun alone.
- **`hardware.py` is the single CAN owner.** Splitting it is
  deferred: it is live control code, and its source hash is part of every
  execution identity.

## Settled decisions: don't reopen without new evidence

- **Dock height matters.** Raising the path +1 mm jammed the tool and faulted
  J4 (12-01). Program uses the supplied XYZ path without automatic vertical offsets.
- **No drive-cogging cancellation in Guide.** It ran J3 away (12-06, reverted in
  f7aab6f). The J3 jump it targeted is gone since the commanded-torque gravity
  refit, so it is no longer needed. Any Guide feedforward change must first be
  tried with a travel limit or a hand on the arm.
- **No ripple cancellation at the measured angle**, moving or in Guide: it acts as
  a delayed position-dependent spring and exposed the J3 runaway.
- **Retired soft-wrist experiment.** J4 tracking RMS rose from 0.31° to 0.76°.
  Tool error rose from 1.2 to 2.1 mm despite roughly 30% less torque jitter.
- **400 Hz is evaluation-only.** Only 368 Hz is delivered (six blocking USB sends
  take ~1.9 ms of a ~2.3 ms tick); no tracking gain over 200 Hz.
- **No C++/non-blocking CAN driver rewrite.** The drives close kp/kd internally;
  host feedback is already ~1 ms old at 200 Hz and jitter is unchanged at 400 Hz.
- **No J2/J3 kp 150 → 175 trial**; the ripple refit, friction FF and 200 Hz cover
  the lag it targeted. No holding-only integral term (hunting risk; no peer uses one).
- **J2/J3 kd stays 10.** A/B 12-06 (stop-and-go Home → P1–P4, 1.5 s holds,
  speeds 10 and 20): post-stop overshoot is ~0.01° (one encoder count) at either
  kd, while kd 14 raised at-rest torque noise ~45–55 % (J2 0.11 → 0.16, J3
  0.16 → 0.24 N·m). The ~3 Hz ringing seen before the 12-06 refits is no longer
  measurable (`analyse_kd.py`, `trace-kdA*/kdB*.json`).
- **No absolute torque calibration.** Gravity and feedforward use commanded
  torque. A known-weight test has not established an absolute force scale.
- **Base tilt rejected** by the gravity fit; the pose-interpolated J2/J3 bias
  table (12-03) was replaced by physical link moments (12-06).
- **Live sessions skip collision checking** (operator decision 12-03); the force
  guard is the only contact protection, so Live requires Wingman with gravity support.

## Current control tuning

The tracked hardware profile is `config/hardware.local.json`. Its `tuning_history`
summarizes changes before 2026-12-06. Gravity uses `config/gravity.wingman.json`.
Moving friction is implemented in `rebot_planner/hardware.py`.

| Item | J1 | J2 | J3 | J4 | J5 | J6 |
| --- | --- | --- | --- | --- | --- | --- |
| kp | 150 | 150 | 150 | 100 | 100 | 100 |
| kd | 8.3 | 10 | 10 | 5.0 | 5.0 | 5.0 |
| Moving friction FF (N·m) | 0.5 Coulomb | 0.07 + 1.2 N·m·s/rad viscous | 0.2 (+) / 0.4 (−) | – | – | – |
| Ripple FF, 1st harmonic (N·m) | 0.41 | 0.44 | 0.23 | – | – | – |
| Gravity slew (N·m/s) | 2 | 6 | 6 | 1 | 1 | 1 |
| Rated torque (N·m) | 11 | 11 | 11 | 5 | 5 | 5 |

- Command rate 200 Hz (50/100/200/400 selectable per session; Live ≤ 200 Hz; the
  force guard runs on its own 20 ms cadence).
- Friction FF is shaped by tanh(v / 0.01 rad/s), clipped to ±0.8 N·m and zero at
  rest. Ripple FF (126 cycles/rev, 3 harmonics) is applied at the commanded
  angle while moving, clipped to ±0.6 N·m, and disables itself if `model_offset`
  changes. Refit from new slow sweeps after any re-zero (`scripts/fit_torque_ripple.py`).
- Gravity (fitted on commanded torque, 2026-12-06): link4 moment 0.046/0/0 kg·m,
  link3 0.018/−0.024/0 kg·m, J2/J3 constants +0.109/+0.225 N·m. Teaching gains kp 15 / kd 2.5.
- J2/J3 torque reports differ from the command by a load-dependent amount (≈ −0.07 + 0.32·tanh(τ/w), w 2–3 N·m). The force guard currently removes a constant J3 +0.226 N·m (`reported_torque_offset`).
- The controller uses commissioned gains for playback and holds. Legacy
  `stiff_gains` and `free_space_wrist` data are inactive. Teaching still has its
  own transition. Rated load references are the RobStride
  [RS06](https://www.robstride.com/products/robStride06) and
  [RS00](https://robstride.com/products/robStride00) specifications.
- RS00 drives cap kd at 5.0 and motorbridge clamps silently. The 12-01 change
  that set J4–J6 kd to 7.1/5.7/5.7 never took effect. hardware.py now rejects any
  gain outside a drive's range.

## Repository and branches

- `main` is the only maintained branch. The 2026-12-01 cleanup branch was merged
  into it on 2026-12-06, and history was rewritten to strip committed archives
  and duplicate CAD.
- `image-angle-correction` (remote, pvjthomas) holds the offline joint-photo
  analysis work. It was never merged.
- Outside the repo, `~/Code/Rebot-B601-RS-archive/` holds:
  - the 11-26..29 session-archive tarballs;
  - superseded CAD (pipette-imprint reconciliation, harness v3 at 0.45 mm);
  - superseded project exports;
  - `pre-rewrite-2026-12-06.bundle`, a full copy of the repository before the history rewrite;
  - `demo-motion-studio-web-2026-12-06.bundle`, the deleted browser-only showcase branch.
- `.runtime/` (ignored) holds traces, analysis scripts and receipts referenced above.

## Where the documentation is

| Document | Contents |
| --- | --- |
| [README](../README.md) | What it is, setup, launchers, architecture, safety rules |
| [STATUS](STATUS.md) | This page |
| [Operator guide](operator-guide.md) | Using every part of the Studio |
| [AGENTS](../AGENTS.md) | Rules for anyone (human or agent) changing the code |
| [Gravity support](hardware/gravity-support.md) | Source and adaptations of the gravity-teaching controller |
| `docs/hardware/*.json` | Measurement evidence: references, fits, surveys, recordings |
| `docs/cad/*/README.md` | Mechanical design packages (adapter, harness, pipette) |
