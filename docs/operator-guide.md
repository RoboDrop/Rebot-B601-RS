# Motion Studio operator guide

**Program** is the shared sequence for preview, planned execution and Live
operation. The pose library stays on the left. **Scene** holds the taught
holder position and visual references. **Settings** holds hardware, load data,
import and export. Hover over a control for its purpose or the reason it is
unavailable. See [project status](STATUS.md) for measured results and known
issues and the [README](../README.md) for launchers and setup.

| Operation | What the software checks |
| --- | --- |
| Pose query, planned route, planned playback, standalone gravity teaching, controller Return to Home | Modeled self-contact, including the robot base and any carried assembly |
| Live session, including Live gravity and Live controller jog | No collision checks. The contact guard uses motor feedback and modeled gravity. |
| Standalone manual controller jog and retrace | No collision checks or Live contact guard |

**Watch the entire workspace.** The grid, visual boxes, fixed holder and any
assembly resting in it never block motion. A dock transfer still requires the
taught coupling pose. No sensor verifies latch engagement. A self-check does
not establish physical clearance. Keep the controlling page active. Support
the arm before releasing torque or disconnecting.

## Use Motion Studio

Type numbers directly. **Enter** or leaving the field commits an edit.
Scrolling never changes a numeric field. Invalid input keeps the previous
value and shows an alert beside the field. **Escape** discards the draft
and still performs its usual pause or stop action during motion.

### Choose where a pose goes

A pose stores an absolute joint configuration. A move stores a relative
translation. Changing a saved pose leaves earlier program snapshots intact.

| Action | Result |
| --- | --- |
| **New pose → Apply offset → Save editor pose** | Save an edited preview in the library |
| Header **Connect**, then **Capture** | Read the robot into the editor while idle |
| **Save robot pose** beside a name in the library | Save a fresh measurement in the library and update the editor |
| **Program → Record pose** or **M** | Save the measured pose in the library and append a Go to pose step |
| **＋** on a library card or Home | Append a copy to Program |
| Expand a pose step → **Replace pose** or **Save to library** | Replace its target from a pose or copy the step back to the library |

**Connect** opens telemetry only. With motors off, support and position the
arm yourself. For powered recording, wait for a settled hold or keep your
hand still in gravity mode. Capture reads fresh, healthy encoder feedback,
requires matching installed and project tools, and rejects out-of-travel
measurements. It never clips or commands a position. The library holds up to
200 poses. Powered capture saves the active tool with the library entry.
The program step follows the program's carried tool.

Use **Edit** on a pose card to adjust it, then **Save changes** or **Cancel
edit**. Open **⋯** for the saved tool, Rename and Delete. **Set as Home** stores a pose
and tool for the installed motor assembly. Home is independent of the
deletable library. The saved tool label opens **Save tool**. Loading Home or
a library pose changes the editor only. **Reset to Home** restores the
measured Wingman reference in the preview, and **Reset ready** restores the
original gripper reference. Neither changes the encoder zeros or calibration.

### Move along the changer axes

1. Record two poses, for example **Approach** and **Contact**. To turn a
   pair of recordings into one approach and a relative stroke, keep the
   Approach step and remove the Contact step from Program. Both library
   entries remain available.
2. Choose **Add step → Move XYZ**. Select **Tool axes** for the changer
   frame at the start of the stroke or **Base axes** for the fixed robot
   frame. New moves default to Tool axes. Older moves without a frame keep
   their original Base axes behavior.
3. Enter X, Y and Z in millimeters or expand **From two poses**. Select
   Approach and Contact and choose **Calculate XYZ**. Home, library poses,
   program pose steps and the current view are available as inputs.
4. Inspect the numbers and choose **Plan sequence**. To add assistance to
   this same stroke, change **Move only** to a push mode.

The calculation copies the difference between coupling positions (gripper
TCP with the original gripper). Tool coordinates use the **From** pose's
orientation. The move holds its starting orientation even when the two
recordings have different wrist rotations. Use **Go to pose** when the
destination orientation matters. Changing the frame reinterprets the
numbers, so calculate again to express the same displacement in new axes.
Edits to either source pose do not change the copied move.

Each repetition starts at the preceding endpoint. Live starts each move at
the arm's actual rest pose. A zero vector is incomplete. Inputs support
±1000 mm per axis subject to reach, active joint travel and the straight-path
solver. An unreachable straight move fails without substituting a joint detour.

**Apply offset** in the pose editor uses the same axes to shift only the
preview, keeping tool orientation and existing locks. **Tip position · mm ·
free IK → Solve position** targets a base-frame XYZ endpoint and may rotate
the tool. With the gripper installed, enter **Finger · mm** or drag the
grip directly in the 3D view. The value is nominal travel per finger.

### Arrange and run a program

- **Add step** offers a pose from the current view, XYZ move, XYZ push,
  timed pause, repeat block and tool-specific actions. For Wingman see
  [Go to holder and Tool change](#removable-wingman-tools-and-taught-poses).
  A gripper step specifies nominal travel of each finger, 0–50 mm.
- Click a row to edit its name and settings. Clear a step's **Speed** to
  inherit the program speed. **Program settings** controls ramps, flow
  through poses, Live speed, back-off, sequence clearing and trajectory export.
- Drag the numbered grip to reorder or move a row into or out of a repeat.
  With the grip focused, press Space, use Up/Down to position and Right/Left
  to enter or leave a block, then Enter to place or Escape to cancel.
  Blocks run 2–20 times without nesting. Timed pauses accept a positive
  duration up to 30 seconds. The planner accepts up to 60 rows including
  children, 60 executed steps after expansion and five minutes of planned
  motion. Each iteration is checked, including the path back to its start.
- Choose **Starting tool** to match what is physically carried. **Plan
  sequence** uses a fresh idle robot reading when connected and calibrated,
  otherwise the editor pose. Planning sends no motion commands. Review the
  timeline, scrub or play at 1×, 2×, 4× or 8×. Preview speed affects only
  the browser. Editing the project invalidates the plan.
- On an execution-enabled server, double-click **Execute ×2** to run the
  retained plan once. If the arm moved, choose **Replan from robot**.
  [Physical execution](#connect-and-control-this-robot) describes startup,
  holds and release.

Joint paths use timed self-contact samples. Straight strokes use checks at
most 1 mm apart in TCP travel, also respecting joint resolution. Denser
samples (at least 50 Hz and at most 0.25 mm apart) check Cartesian pose
error. Up to four helper processes test the same geometry and report the
first blocking contact in path order. Process-isolated planning has a
two-minute deadline covering model setup, expanded repeats, validation and
optional tool dynamics. Incomplete checks reject the plan.

### Planned push

**Add step → Push XYZ** creates an assisted straight move. Choose one input.
Both modes apply assist along the entered stroke, including a stroke in tool
axes.

| Input | Meaning |
| --- | --- |
| **Push · N** | Requested peak assist at the tool, initially 35 N |
| **Push · N·m** | Largest absolute joint assist anywhere on the stroke, initially 1 N·m |
| **Live settings → Trip · N** | Estimated contact threshold for Live moves, initially 15 N. No push is commanded. |

For a planned push, the planner computes the joint torques for a unit force
along the path using the Jacobian transpose at 25 knots. It scales those
torques to the requested force or peak assist. Hover over the planned result
for the maximum force before gravity, limiting motor and per-joint peaks. The motor that reaches its rating first can differ from
the motor with the largest absolute torque. Exported segments include
`force_n`, `peak_assist_nm`, `limiting_joint` and `max_force_n`. The last
value describes assist alone, before gravity. For torque input the segment
also retains `torque_nm`. Force and torque requests must be positive and
finite. A plan exceeding rated assist identifies the limiting motor.

Rated loads are 11 N·m on J1–J3 ([RobStride RS06](https://www.robstride.com/products/robStride06))
and 5 N·m on J4–J6 ([RobStride RS00](https://robstride.com/products/robStride00)).
The available force depends on the arm geometry and stroke direction.
Ordinary pushes share the Move XYZ travel range and timing. Assisted
arrival or departure strokes at an automatic Wingman transfer also use the
manufacturer's 100 N tool-change rating and 20 mm/s change profile
([Wingman guide, p. 4 and §8.5.6](https://triplea-robotics.com/wp-content/uploads/TripleA-robotics_WINGMAN_User-Guide.pdf)).
The transfer association survives intervening waits and stationary pose
steps. A push elsewhere in the same program uses ordinary timing and the
path-dependent motor ratings. There is no additional seating dwell, downward
press or rebound test at a push endpoint.

Actual assist depends on measured lag. The target rises from zero at 0.5 mm
of lag to full assistance at 2 mm. Full-scale rise and fall take 0.4 and
0.15 seconds. Assistance fades inside the stroke and never carries into a
hold or following step. The setting does not guarantee a measured contact
force. The controller adds assist to signed gravity, moving friction and ripple
feedforward. If their total would exceed a motor rating, assistance drops for
the rest of that stroke. This check covers feedforward only. The drive's own
position and velocity feedback also contribute to actual torque.

Plan time slows above 1.5 mm of lag and pauses at 3 mm. An advance of more
than 1 mm can pull the commanded trajectory forward at up to twice the
stroke rate. A stalled push with less than 0.5 mm progress over four seconds
requests a powered hold. The trace records `force_nm`, stroke progress and
lag statistics in `force_moves.strokes`, and the joint and effort that caused
any assist drop in `force_moves.dropped`. Transfer waits appear in `dock_waits`.

### Dock line

With Wingman selected, add **Move XYZ** or **Push XYZ** and select **Dock line**
in the existing mode menu. Choose tool or base axes, enter XYZ or use
**From two poses**, and use **Plan sequence**. The line begins at its own
start, keeps its orientation and controls the center of the mating face.
Calculate XYZ copies only the displacement, including when one recording
has a different load. Check **Starting tool** against the actual wrist.
A standalone line changes no tools. Live stops at a Dock line.

For a tool change use all three Dock lines and one explicit **Tool change**.
A wait may separate rows. Each line must meet the next waypoint at the
taught orientation. A missed datum requires correcting the path or teaching
the reference with physical evidence.

| Pickup, starting bare at W1 | Return, starting loaded at W4 |
| --- | --- |
| W1 → W2 along tool +Z, at least 25 mm | W4 → W3 along the verified slot approach |
| **Tool change** to Adapter or Pipette | W3 → W2 straight in, 12 mm |
| W2 → W3 straight out, 12 mm | **Tool change** to Bare wrist |
| W3 → W4 until at least 70 mm along the slot from W2 | W2 → W1 along tool −Z, at least 25 mm, guarded without assist |

**Slot tilt** (degrees) and **Seat push** (mm) are set on a transfer's W2–W3
line and define its seat: W2 tilted about the in-plane axis across the slot
(positive moves the holder-side face edge toward the tool) and pushed into
the face along tool +Z. The tilt holds on every leg of that transfer, at
W1, W2, W3 and W4, so its Go-to-pose W1 or W4 must carry it. The push
applies at W2 only: include it in the W2–W3 line's Z and the W1 line.
Operator direction 2026-12-19 to counter undetected arm flex in the slot;
values are explicit, never automatic, and W3 and W4 stay on the holder geometry.

**Effort · Peak** on a Dock line uses the motors' transient torque (RS06
36 N·m, RS00 14 N·m, `force_guard.PEAK_NM`) instead of rated torque for that
line only. The 100 N changer limit, stall timeout, 5 s arrival check and
temperature checks still apply. Use it for the final insertion, not routinely.

**Push force · N** (return W3–W2 line only) finishes the insertion at W2 with the
force you set, up to 100 N, wherever the tool is. It takes 0.5 s to build, holds
for 3 s and releases in 0.5 s at up to the motors' peak torque. The arrival
check starts after that. The slide before it never pauses. If the run stops, the
message gives the set and held force. During the push the arm's target follows the
tool along the slot and three quarters of its sideways and vertical offset, so the
holder guides the tool while the arm holds it square. A tool at or past W2 along the
slot counts as seated, whatever its tilt. The push ends early
when the wrist torque shows the tool snapping in; otherwise it runs in full. It fades to
no force with the target following the arm, then the arm goes
back to the pose it entered the holder with at pickup (the return W2 when the
program has no pickup), lifts along that entry path, and returns to the plan in
the next move. It replaces Overtravel and Effort.

**Overtravel · mm** (return W3–W2 line only) makes the force law push as if
the target continued that far past W2 along the slot, ramped in over the
same distance before W2. The path, arrival check and Tool change stay at
W2; the push holds through the arrival check and transfer and never carries
into the withdrawal. Operator direction 2026-12-19.

W2 is the fully seated holder reference. Measure the slot direction in the
coupling plane. Keep any verified incline on the outer W3–W4 leg; the slot itself stays flat apart from an explicit Seat push at W2.
The marked change moves at up to 20 mm/s. The W1–W2 and W3–W4 lines hold that
speed between short ramps. When the W2–W3 and W3–W4 lines follow each other
directly, the arm runs through W3 at that speed. With a step between them, or in
a very slow program, it stops at W3. Slow program speeds or ramps lengthen the ramps. At W2 self-contact geometry
changes. On the inner leg the model assigns the removable weight to the
holder and keeps the attached geometry. At W3 the gravity worker switches
load in passing, and the new load must be in effect within 1 s. If the arm stops at W3, it
switches during a stationary interval of 0.25 s, extended until the checks below pass (at most
1 s once the arm is at rest). The drive support slews at
the installed rate. Departure requires fresh worker results, a completed
ramp and settled alignment. Each endpoint uses the existing 1 mm and
0.01 rad Cartesian criteria plus the joint and settle checks. These
criteria do not establish mechanical clearance.

**Available** estimates axial force at the weakest point. Focus or hover
for direction, load and assumptions. The drive springs and damping stay
commissioned. Feedback corrects sideways and rotational error. Path progress
slows as the face deviates and pauses outside the existing 1 mm cross-track
or 0.01 rad orientation tolerance. The stall clock still runs. Dock line
has no catch-up acceleration. It recomputes signed headroom for feedforward
and estimated total drive effort each tick, including friction, ripple and
drive feedback. After the immediate alignment correction, it preserves
feasible forward pressure and uses remaining torque to correct persistent
drift across the line. While off line and lateral error dominates, it pauses
further axial buildup. If resistance pushes the arm back, it can still
oppose that lag at the fixed target. The first joint or changer constraint
determines the available effort. See [RobStride ratings](https://github.com/RobStride/Product_Information)
and [the return replay](wingman-docking-plan.md#final-insertion-at-w2).

Dock line keeps correcting at the fixed endpoint during the five-second
arrival check. Its pressure no longer fades with plan time. Existing pressure
can continue through an immediately adjoining stationary transfer.
A small encoder crossing within the projected command and report resolution
preserves pressure. A resolvable lead, a resolved forward step through zero
or loss of immediate alignment authority clears stored axial pressure.
After verified arrival, forward pressure cannot accumulate further. Lateral
correction can build again if position drifts outside tolerance during the
transfer. The final measured check and deadline still apply.
It never carries into a new stroke, an ordinary pause, Stop or fault hold.
Withdrawal after returning the tool remains unassisted.
A stall, lost feedback or failed handoff still requests a powered hold.

**Before contact**, verify independent force limiting and stopping under
the [Wingman guide §9.7](https://triplea-robotics.com/wp-content/uploads/TripleA-robotics_WINGMAN_User-Guide.pdf#page=53).
The automatic-change calculation includes an estimated 100 N flange constraint.
Impact, real force, latch state and holder load sharing are unmeasured.
A powered hold may sustain contact. Verify the slot, actual assembly mass and
balance, face clearance and stopping on an instrumented fixture first.
Sudden unloading can produce overshoot before fresh feedback arrives.
Keep hands clear of the arm and fixture during motion and powered holds.

In traces, `tool_index` follows attachment and `support_index` follows the
selected gravity target. `gravity_nm` shows the ramp. `dock_waits` records
arrival and transfer checks. Assisted samples include `dock_cross_m`,
`dock_tilt_rad`, `dock_spin_rad`, `dock_alignment` (immediate spring fraction),
`dock_transverse_n` and `dock_transverse_integral_n` (allocated lateral
command magnitude and its integral component), `dock_advance` (alignment
multiplier on path speed),
`dock_requested_n`, `dock_delivered_n` (allocated axial command),
`dock_available_n` (instantaneous axial headroom after alignment),
`dock_integral_n` (retained pressure contribution) and
`dock_limiter` (0 unrestricted, 1–6 joint, −1 flange). See the
[calculation and verification plan](wingman-docking-plan.md).

### Files, view and shortcuts

Projects autosave under `rebot-project-v1` in browser storage. Keep one
Studio tab open to avoid competing saves and commands. **Settings → Export
project** saves the editable project. **Import project** restores it.
**Program settings → Export trajectory** saves a planned path for analysis.
Files in `projects/` are never run automatically.

Older projects convert inferred tool transfers to explicit rows. A Live-only
take that fits becomes program steps, including pauses. Where a separate
take remains, use **Program settings → Append old Live take** to add it
deliberately. Retired press, slide and gain options have no effect. Review
the imported path, load and tool transfers before execution. The legacy
`linear_xy` step is unsupported.

**Scene → Add box** creates a visual reference. Edit its center and size
in millimeters. **Hide** and **Show** affect rendering only.

Drag empty space to orbit, Shift-drag to pan and scroll to zoom. Joint
circles control orientation locks for direct 3D editing. Hiding the circles
preserves locks. Loading a pose or entering preview clears them.

| Key | Action |
| --- | --- |
| ⌘Z / Ctrl+Z, with Shift for redo | Undo / redo |
| C / L / E | Camera lock / selected joint lock / pose editor |
| 1 / 2 / 3 / ? | Isometric / front / top / shortcuts |
| Escape | Pause preview, halt an owned Live queue, or request Stop during other physical control |

### Live sequencing

**Live requires a calibrated Wingman, ready gravity model and command rate of
200 Hz or less. Live skips all collision checks.** Choose the actual carried
assembly under **Wrist** in the pose library before starting. This load stays
fixed for the session. A different **Starting tool** in Program does not
change the powered load.

1. **Start Live** enables the motors and holds the measured pose. **Gravity**
   can start the session directly in hand guidance. These are physical actions.
2. The Live controls appear above the pose library. **Pause** stops the
   queue, or ends hand guidance at the measured pose. Wait for holding mode
   and choose **Gravity** to guide again without cycling torque. G toggles
   guidance during a session. Hand movement clears retrace history.
3. Record with **M** or **Record pose** when still. Use **Go** on an
   eligible row to run just that step. **Continue after this step** changes
   the cursor without moving. **↤** resets it before the first row, also
   without moving. **Next** starts after the cursor. **Run to end** requires
   the entire remaining queue to be eligible. **Go** in the pose library
   moves directly to a pose without adding a row. It uses the active load
   and accepts a matching or unassigned saved tool.
4. Pick tool or base axes beside the nudge controls and choose 0.1, 1 or
   5 mm. Each nudge holds orientation. After a contact trip, release a held
   nudge key and press it again before requesting another move.

Live uses the same sequence as planning. It expands repeats and combines
timed pauses with the preceding eligible move up to 30 seconds. A leading
pause, excess dwell, empty repeat, push, transfer, gripper action, incomplete
move or incompatible tool blocks a queue through that row. Use planned
execution for these operations. Editing a row changes future commands.
An already submitted queue retains its submitted steps.

Open a pose or ordinary XYZ row's **Live settings** for **Speed** and
**Trip · N**. Live speed is 5–100%, initially 30%, independently of planned
timing. A pose's **Joint** path is a smooth joint move. **Line** interpolates
tool orientation along a straight path and can fail if IK would switch arm
configuration. At full Live speed the jog bounds are 45°/s, 1.5 rad/s²,
16 rad/s³ and 100 mm/s on straight lines. Minimum move time is 0.25 s.

**Back** and **Retry** retrace a known movement or reconstruct the start
from a prior pose and subsequent translations. At the end of a relative
move, Back can reverse the delta. If no starting pose or usable history
exists, some actions are unavailable. A nudge, trip or hand-guided motion
can invalidate the previous start.

| Key in Program | Action |
| --- | --- |
| Space / Shift+Space | Next / Run to end |
| Backspace / R | Back / Retry |
| M / G | Record pose / toggle Live hand guidance |
| ← → / ↓ ↑ / Page Down Page Up | Nudge −X +X / −Y +Y / −Z +Z in the selected frame |
| Escape | Halt the Live queue and remain in the session |

Typing in a field takes priority over shortcuts. Space on a focused button
activates it. The page normally renews the Live input every 100 ms. A gap
of 350 ms requests a bounded stop. The floating **Stop Live** ends Live motion
and requests a fixed powered hold. A stopped session cannot resume. Support the arm before double-clicking
**Release motors ×2** to disable torque.

**Controller jog** in the header connects USB directly during Live. Select
**End controller jog** to stop using USB input. The same mapping applies as
in the standalone dialog below. In Live, A or Capture records into both
the library and Program, the left stick press toggles guidance and the
right stick press requests Next. The sticks and D-pad are active only in
Program with no queue, back-off or gravity guidance in progress. Live
controller translation uses the same tool or base axes as Live nudges.
Every 40 ms poll sends a direction or an empty keepalive. A reply delayed
over 250 ms, hidden or unfocused page or focused text field counts as
neutral. Return all inputs to neutral after a contact trip.

#### Contact trips and recorded passes

**Trip · N** accepts a positive finite contact setting. Larger values reduce
sensitivity. The guard estimates tool force from the difference between
reported motor torque and the expected model torque. It corrects the
reported J3 bias, accounts for modeled gravity, friction and drive ripple,
and uses a damped Jacobian map (0.04 m damping). These estimates depend on
the load and pose. There is no tool force sensor.

The guard runs every 20 ms. Three consecutive violations trigger a stop.
Either tool force, joint residual or rated torque can cause a trip. Model
joint residual thresholds start at 1.5, 3.0, 2.5, 1.2, 0.8 and 0.8 N·m for
J1–J6. Recorded thresholds start at 0.6, 1.0, 1.0, 0.35, 0.3 and 0.3 N·m.
They scale upward above 15 N and 8 N respectively. Force and residual
thresholds double for 0.3 seconds at a pose or move start and after a
direction reversal. Nudges have no start grace. Rated torque always applies,
including in a hold or hand guidance. Missing torque feedback also trips
after three successive missing samples during guarded motion.

A clean forward pass can record a 64-bin residual profile for later passes.
**REC** marks an available recording. **Clear recording** removes it from
the step. Reuse requires matching start, target, mode, speed, tool identity,
gravity profile and hardware settings. Otherwise the guard falls back to
the model. The model guard remains active at the greater of 15 N and the
step's threshold even while using a recording. Earlier hardware or gravity
profiles can invalidate stored passes.

On a moving contact trip the controller first holds the measured pose to
unload the servo. A measurement just past a recorded stop within the noise
band commands the stop itself. It attempts a back-off along the executed
path, then holds until an explicit command. **Back-off** in Program settings
ranges from 1 to 20 mm, initially 5 mm. Rotation counts as the travel of a
point 50 mm from the tool. Back-off stays within the latest direction
reversal and runs at most 20 mm/s. A second trip during back-off stops it
without another retry. Review the result before **Acknowledge**, **Retry**
or another movement. A trip at rest retains a fixed commanded hold. Faults,
watchdog problems, lost feedback or heartbeat and overruns do not initiate
a contact back-off.

The trace includes `guard_force_n`, `guard_ratio`, `guard_baseline_nm` and
`live_progress`. The Live status reports the queue, trip and back-off outcome,
guard reading, history depth, completed steps and recorded IDs.

### Jog with a Nintendo Switch 2 Pro Controller

Install the optional USB reader once with `sh scripts/controller-setup.sh`.
Its pinned HID/USB packages live in `.runtime/controller-venv`, separate from
the live robot environment. macOS also needs libusb (`brew install libusb` if
it is not already installed). No additional server or login service is needed.

Outside a Live session, open **Controller jog** in the header. It connects to the USB
Switch 2 Pro Controller and shows its live inputs and complete mapping. Use
**Reconnect USB** if the cable or controller was disconnected.
USB initialization and button/report decoding use the protocol documented in
[RoboDrop/Switch2Controller_PF400](https://github.com/RoboDrop/Switch2Controller_PF400).
Only Nintendo USB `057e:2069` is opened. Connecting this input device never
connects CAN, enables robot torque, or changes host networking. Initialization
may take several seconds after reconnecting the cable. The reader exits when
the dialog closes or stops polling for five seconds. It is never started on
application launch or import.

For standalone jogging, connect telemetry in the header and select the
physical assembly in **Pose library → Wrist**. Open **Controller jog**,
neutralize all sticks and buttons and choose **Start robot jogging**. This
enables a position hold and accepts velocity commands. Load and TCP stay
fixed for the session. Missing required load data blocks startup. Manual
jogging skips all collision checks, including during preparation. Recorded
joint travel remains active. The operator watches clearance.

Choose **Jog frame** beside the speed setting. It starts with the project's
Live nudge frame, initially **Tool axes**. Select **Base axes** for directions
fixed to the base. This setting affects XYZ translation only. Changing it in
the standalone dialog leaves the Live nudge frame unchanged.

| Control | Default command |
| --- | --- |
| D-pad up / down, left / right | X + / −, Y + / − in the selected frame with fixed orientation |
| Left stick up / down | Z + / − in the selected frame with fixed orientation |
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

**Edit commands & directions** assigns buttons and stick axes, reverses
direction and changes the dead zone. Mappings persist in this browser.
**Restore default mapping** restores the table above, both right-stick
axes reversed and a 15% dead zone. The strongest of translation, joint
rotation and finger movement wins. XYZ directions combine for diagonals.
Wingman never drives J7. C is unavailable on this USB report profile.

The 1–100% standalone speed slider scales requests up to 100 mm/s translation,
45°/s joint rotation or 10 mm/s nominal per-finger travel. Sticks use a
quadratic response outside the dead zone. Polling runs every 25 ms.
Releasing a direction requests immediate braking. Stopping takes time and
distance. B, Home, Escape, closing the dialog, switching away or 350 ms of
lost input also stop jogging. Resume with the inputs neutral. If a direction
would exceed recorded travel or is unreachable, choose another direction.

**Rewind** and **Redo** retrace one completed movement, from rest to rest.
A request while moving first brakes to a settled hold. The selected speed
can slow the original pace. Pause, lost focus or input, or a new direction
interrupts retracing and clears its history. A fresh jog after rewind
replaces the redo branch. Session history retains up to 32 movements in
12,000 spans. An overlong movement resets it. Project undo is separate.

**Save robot point** brakes, waits for a settled hold and saves fresh
measurements in the shared library. Enter a name before capture or rename
the selected point afterward. While paused, **Set selected point as Home**
updates the project's Home. Existing program poses keep their snapshots.

**Return to Home** commands physical motion with one click in a powered
standalone jogging session. Release the sticks and direction buttons first.
Studio brakes to a settled hold, plans to Default Home and executes the
retained route in that session. The route and measured feedback undergo
self-checks. Check workspace clearance yourself. The return uses project ramps
and the lower of program and jog speed, subject to the planner minimum.

Keep the dialog focused and USB connected. Pause, B/Home/Escape, input
loss, closing the dialog or a new direction cancels the return. **Stop
robot** independently requests a powered hold with gravity support and
disables torque otherwise. A completed return holds position until release.
Wait for **Home reached**, verify the actual resting position and support
the arm. Double-click **Release motors** to disable torque. A mapped release
button requires two distinct presses within 0.7 seconds. Release after a
return before starting another jogging session.

## Removable Wingman tools and taught poses

### Select the load and place the holder

- **Settings → Installed tool** chooses the six- or seven-motor assembly
  while disconnected. This is separate from picking up a removable tool.
- **Pose library → Wrist** chooses the editor load for Live, manual
  controller jog, standalone gravity mode and motor-off capture. A library
  pose or Home can save its own tool, mass and TCP. Loading it into the
  editor restores that snapshot. Use **Save tool** to update a pose's
  snapshot or **Use editor tool and load** to copy the current load.
- **Program → Starting tool** declares what the arm already carries. The
  first movement can supply the initial snapshot, including after a pause
  or inside a repeat. Check it once before planning. Each following pose,
  move and push inherits the preceding load until a **Tool change**.
  Replacing or reordering poses never commands a pickup. The editor or
  fresh robot reading supplies the start coordinates.

Save the taught coupling pose. In **Scene → Tool holder**, choose that pose
or a numbered Go to pose step under **Holder location**. Compare the current
and selected angles relative to measured Home and click **Set holder**.
This copies the full-precision reference into the scene, saved Wingman tool
snapshots, starting tool, sequence, repeats and Home in one undoable edit.
No robot command is sent. The holder stays fixed even if the source pose is
edited later. Existing motion targets also stay fixed. Replace old dock
targets explicitly after relocating the holder and replan.

### Insert a change

1. To pick up an assembly, start with **Bare wrist**. To return it, start
   with the **Adapter** or **Pipette** that is physically present.
2. Plan the approach to the taught dock, using **Add step → Go to holder**
   for a copy of the saved dock pose or a suitable stroke ending there.
   Check the actual route for holder and fixture clearance.
3. Choose **Add step → Tool change**. Review **Carry after change**.
   Pickup selects the assembly in the holder. Return selects Bare wrist.
4. Add departure and work steps. Review the inherited tool shown on each
   expanded movement. Plan and preview the complete sequence.

A transfer is stationary and never creates an approach move. The planner
requires the taught coupling transform and checks self-contact before and
after the change. The model supports one fixed holder and one removable
assembly. It rejects a direct switch between two carried assemblies or a
load or tip relabeling in place of a mechanical transfer. Each repeat must
also make sense with the tool left by the preceding iteration.

The controller waits up to five additional seconds at the dock for stable
encoder positions within 0.015 rad of target. Dock lines only need the
position here; a tool change proves its 0.2 s of rest inside its own hold. A push arriving directly at
the transfer must also finish within 1 mm along its stroke axis. While
waiting, trajectory time stops. Gains, gravity support, feedback, tracking,
self-contact monitoring, Stop, lease, watchdog and the run deadline remain
active. Arrival starts a transfer interval of one second, or 0.25 to 1 s on Dock lines. Fresh worker results
for the new load precede departure. Failure requests a fixed powered hold
without automatically retrying. No software check detects a physical latch.

When the first departure after a return is an unassisted straight move
longer than 1 mm, the controller checks measured progress. If blocked for 1.5 seconds it requests
a powered hold because the tool may still be latched. A joint departure
does not have this check. For assisted strokes see [planned push](#planned-push).
The preview, exported trajectory, dynamics and physical workers follow the
same transfer schedule. Trace data includes actual waits and active tool index.

### Tool geometry and load data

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

Under **Settings → Load model & tool tip → Assembly mass properties**,
**Use estimated load** fills the fields. New pose tool selections use
estimates when no saved load is available and retain the selected TCP. Full assumptions and source mesh hashes are in
`docs/hardware/wingman-tool-load-estimates-2026-11-30.json`; runtime values are in
`public/robot/tools/wingman/attachments/load_estimates.json`. Reproduce them with
`.runtime/cad-venv/bin/python scripts/estimate_tool_loads.py` (offline CAD environment
only). Replace estimates with measured values in **Assembly mass properties**, then
review the starting load, pose snapshots and changes and replan.
Existing snapshots keep their previous load until explicitly updated.

For scene-only docking, expand **Scene → Tool holder**, load the docking pose,
then choose **Pick up tool in preview** or **Return tool in preview** while disconnected. The holder stays
fixed and the assembly changes parent between rack and wrist. These preview
transfers only change the current editor tool state.

The supplier's **30 mm assembled stack** places the tool mounting face 6 mm
beyond the existing coupling reference. The holder's separate CAD registration
is provisional: the saved joint pose alone does not measure its mechanical
mount. Source hashes, transforms and limitations are in
`public/robot/tools/wingman/attachments/manifest.json`. The project stores
the active holder location. Dated measurements in `docs/hardware/` document
past setups. The supplied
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

The isolated physics calculation samples static and dynamic effort for
removable-tool scenes. The installed profile uses rated motor loads for
gravity support. Sampled trajectory effort must fit those ratings. Slowing a
path can reduce dynamic effort but cannot resolve a static overload. An
optional sourced project `tool_scene.effort_envelope` supplies additional
per-joint values through six positive `limit_nm` entries and a `source`.
The calculator checks such a declared envelope when present. The estimates
do not include actual contact or certify actuator performance. Powered
gravity support uses static feedforward. It does not run the offline
inverse-dynamics calculator in the motor loop.

Rebuild the source-derived assets with
`./scripts/python.sh scripts/build_wingman_assets.py --attachments`. This leaves
the commissioned robot-side asset manifest intact. The pipette CAD union can
also be rebuilt with `--reconcile-pipette` in the isolated CAD environment,
using the dependencies recorded with its source registration.
The source model includes convex pieces for
the holder (7), tool side (26), saddle (31), cradle (7) and pipette (7).
They enclose the source triangles and can fill concavities up to 3 mm deep
(4 mm on the scanned pipette) and openings narrower than 12 mm. The final
enclosing polytope adds at most 0.25 mm. The robot-side changer, adapter
and wrist rotor use one hull each. Only geometry carried by the arm enters
the removable-tool self-check. The fixed holder and docked parts retain
their visual frames and transfer datum. Check holder registration, physical
fit, strength, latch engagement and actual load separately.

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
The model retains J6 `2-M6-ROTOR` and removes the original `2-M7-STATOR`,
J7 motor and gripper. The nominal TCP is the coupling-face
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

Import and undo never change the installed assembly. If a project's tool
differs, **Settings → Use installed tool** updates the project while idle,
including while connected. Changing the configured physical assembly still
requires disconnection. Check the project targets and tool changes before
planning.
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
mesh cache. Conservative carried-tool hulls enclose the source CAD surfaces. The v2
adapter remains a PLA fit-check prototype with unverified physical fit and load
capacity. Software motion support does not qualify the adapter mechanically.
Offline rigid-body effort calculations support Wingman using the estimated
wrist mass/COM and carried-load data; the CAD/trajectory benchmark supports both tools.

`config/hardware.local.json` is the active profile for this specific arm and its
dedicated UTC-T01 / XCAN-USB adapter. It contains the mapping, command rate,
recorded limits, commissioned gains and ripple feedforward. It is tracked in git
(since 2026-12-06), so its history records every tuning change; its
`tuning_history` block summarises the changes before that.
`config/hardware.rebot.json` keeps the original 2026-11-14 commissioned values.
hardware.py rejects kp/kd outside each drive's MIT range (RS06: kd ≤ 100,
RS00: kd ≤ 5), because motorbridge would otherwise clamp them silently.

For different hardware, begin with `config/hardware.example.json` and verify
its adapter identity, joint mapping, and control profile before enabling motion.
The driver checks adapter USB identity and claims exclusive CAN ownership.
Never run another CAN controller or MotorBridge gateway alongside it.
Launchers are listed in the [README](../README.md#run-and-test).

### Start and stop planned execution

**Connect** opens telemetry. **Capture** updates the idle editor, and
**Settings → Raw encoder angles & torque** shows raw motor readings,
temperatures and reported states. Raw angles need not read zero at measured
Home. Readings within the noise band past a recorded stop (about 0.1°;
0.7° at J2's folded-Home stop, where its released rest varies) project onto
that stop for self-contact geometry. Larger overruns are checked as measured.
Tracking, ordinary holds and traces keep raw readings.
An out-of-travel start can be inspected but blocks planning and execution.

**Program → Plan sequence** creates a server-retained route. Preview it.
Physical execution requires an enabled server, verified profile, matching
tool and fresh start. The start must remain within 0.035 rad on J1–J6 and
1 mm on the gripper. Double-click **Execute ×2** to confirm a single run.
A connection alone never enables torque.

Before enable, Studio checks fresh motor feedback, MIT mode and the 300 ms
watchdog on every installed motor. Self-contact and gravity workers start
concurrently where both are required. Gravity uses a kinematics-only model.
An exact start needs no alignment. For small drift the controller holds
with commissioned gains and smoothly aligns over the time required by
velocity, acceleration and jerk bounds. It checks the line including both
ends before enable and rechecks that the arm has stayed still. If the arm
moves during preparation, replan. See [isolated startup measurements](STATUS.md#program-revision).

With gravity support, **Pause & hold position** requests a fixed powered
hold. With the original gripper, **Stop & disable torque** removes torque.
The gripper configuration also disables torque on heartbeat loss, feedback
fault, temperature cutoff, tracking error or self-contact fault. Support
the arm before stopping any run without gravity support.

### Gravity-assisted teaching and playback

The installed Wingman uses `config/gravity.wingman.json`. Its bare wrist
mass of 210 g and center of mass 22 mm forward of link6's origin are
estimates from published data, CAD and print settings. Select carried
payloads through the removable-tool assembly. Missing or invalid load data
and mismatched assembly geometry block execution. The optional engineering
override is `--gravity-profile /path/to/load-data.json`.
`config/gravity.example.json` is an incomplete template.

Separate workers calculate gravity and check self-contact during playback.
Each holds at most one pending pose with a 250 ms deadline. Gravity also
holds the arm if a joint is more than 0.03 rad, plus two control cycles of
commanded travel, from the pose it was calculated at. Tool transfers require fresh results for the
new tool. Workers start before motor enable and close with the session.

Playback adds rate-limited gravity effort to the commissioned position
gains. The 0.003 rad (0.17°) endpoint accuracy target is informational.
The final error updates while holding the target. Missing the target does
not retime the motion or change stored angles. The arm never returns Home
automatically. Absolute accuracy and repeatability still require measurement.

[Current control tuning](STATUS.md#current-control-tuning) lists the gains
and moving friction and ripple feedforward on J1–J3. Both feedforward
terms drop out at rest, during teaching and in cached hold commands.
Traces record them as `friction_feedforward` and `torque_ripple`.

The gravity profile may also carry `measured_bias_nm` (six values within ±1.5 N·m)
with a required `measured_bias_source`. It is added to model gravity everywhere
support is computed, including holds and teaching, and is still subject to
`max_effort_nm` and the slew limit. Code still supports pose-interpolated
`measured_bias_points`; the installed profile no longer uses them.

Optional physical corrections: `base_up_tilt_rad` ([rx, ry], within ±0.05 rad)
rotates the support direction for a base that is not level, and
`link_moment_corrections` (per link1–link6, kg·m, norm ≤ 0.05) adds a first mass
moment, the same as moving that link's centre of mass without changing its weight.
Either requires `gravity_fit_source`. The installed profile (2026-12-06) uses
link3 and link4 moments plus J2/J3 constants and no base tilt (the fit rejected
it). `scripts/fit_gravity_physics.py` fits these terms to an evidence file's
per-pose residual table with leave-one-pose-group-out scoring and writes a
report and a proposed fragment to `.runtime/analysis/gravity-physics-fit/`; it
never edits the profile.

### Standalone gravity teaching

Use **Settings → Start gravity mode** for teaching with self-contact
monitoring. For an ongoing Live session, use the separate [Live Gravity
and Pause controls](#live-sequencing). The Settings action enables torque.
The half-second transition eases into Kp 15 and Kd 2.5. The target then
follows measured position with gravity support. Wait for hand guidance
before moving the arm. Use **Pause & hold position** to hold, **Save robot
pose** for a named library pose, or **Record pose** in Program for both a
library entry and a pose step. Stable hand-guided readings can also be
captured. **Resume gravity mode** transitions from a stable, resumable
teaching hold without releasing torque. See the [controller source and
adaptations](hardware/gravity-support.md).

In standalone teaching, **Pause & hold position**, the teaching deadline,
heartbeat loss or movement outrunning fresh gravity calculations end hand
guidance. A pause retains full position gains and the last valid gravity
effort. A stable, resumable teaching hold requires an explicit **Resume
gravity mode** from the controlling page. A stopped playback or Live session
requires release before a fresh start.

### Faults and shutdown

With established gravity support, software faults, timing overruns, stale
or missing feedback, geometry failures and failed CAN sends cancel motion
and request a fixed powered hold. Recovery retains the last transmitted
position, zero velocity, commissioned gains and last valid gravity effort.
It attempts to support every joint even if a send fails. Hold attempts use
cached receive data and do not wait for a new encoder packet. A confirmed
drive fault or temperature cutoff sends zero effort once to that joint,
then stops refreshing it. Other joints retain hold attempts.

**Treat unverified support or unavailable joints as a loss of assured
support.** A host, power, drive or communication outage can expire the
300 ms watchdog. Software cannot guarantee support through an outage and
never automatically clears faults, re-enables drives or resumes motion.
Fault holds cannot resume in the same session. Support the arm before
double-clicking **Release motors ×2**. A regular release returns to Ready.
Faults remain visible.

Global disable after a fully enabled supported run happens only on explicit
release, disconnect or shutdown. Interrupted startup and runs without
gravity support retain their torque-off behavior. The initiating cause of
the November 29 stall remains unproven. Fake motors cannot verify physical
support.

Load data is bound to the tool assembly. Model/controller/configuration changes
while a server is running require restart, and traces retain the loaded source
and load-data identities. [Gravity support setup](hardware/gravity-support.md)
records the estimates, limitations and supported checks to perform before relying
on physical repeatability. No motor fault protections are disabled or auto-cleared.

Disconnect continues in the background if CAN shutdown takes longer than five
seconds. Repeated Stop/disconnect requests share that pending shutdown; wait
for `disconnected` before reconnecting. The stop launcher waits up to two minutes.
If disabling fails, the error remains visible even after the adapter is released:
this does not confirm that torque is off. Support the arm and verify robot power
is off before recovering a controller whose motor state cannot be read.

If the CAN adapter is unplugged while the robot is connected and idle, the
connection closes and the Studio shows `CAN adapter unplugged`. Plug it in, then
connect again. A run or powered hold keeps its own fault handling instead.

If the server stops answering, motor state is unknown. Support the arm, switch
off robot power, then run `./stop-rebot.command` and type `OFF`. The start
launcher refuses to start a second server over one that does not answer.

Launchers reuse a running server. For updates, first confirm fresh feedback
with every installed motor off and the controller idle. Preserve the trace,
disconnect, wait for completion, then use the [normal launchers](../README.md#run-and-test)
and reload the page. Restore only the previous telemetry connection.
`/api/status` reports source and profile hashes, mapping, adapter identity and
command rate. Never restart a controller whose motor status is unknown.

### Command rate

**Settings → Command updates** selects 50, 100, 200 or 400 Hz for this
server session. The command rate affects spacing between motor updates.
Planned timing and preview speed stay independent. Connect an idle robot
with fresh feedback showing every installed motor off to change the rate.
No profile or motor parameter is written. Restart restores `control_hz`
from the active hardware profile, currently 200 Hz.

The Live guard keeps its measured 20 ms cadence with smoothing factor
0.3 and three-tick debounce. Live accepts command rates up to 200 Hz.
Measured J2 tracking error at 200 Hz improved by about 15% against 50 Hz,
with no skipped ticks or overruns. The 400 Hz setting is for evaluation.
Six blocking USB sends took about 1.9 ms of a 2.3 ms tick. The arm
delivered 368 Hz with roughly 9% of ticks skipped and no tracking gain.

### Record limits and set up the joints

Open **Settings → Record joint limits**.

1. **Connect**, support the arm and leave all motors off. Choose **Start
   recording** or **New recording**. Move each joint through its full
   physical travel by hand. With the gripper installed, close and open it
   fully while empty. Studio records all installed joints together.
2. **Finish recording → Review limits**. Compare the 3D preview and proposed
   limits with the physical arm. Choose **Confirm full travel and pose**
   (or **Confirm full travel, gripper and pose** with the gripper), then
   **Apply limits and references**.
   This saves the measured limits, gripper mapping and software references
   together without writing motor zeros or commanding motion.
3. Optionally expand **Motor zeros**. Choose **Review J1** through **Review J6**
   (also J7 with the gripper) or **Review all motor zeros**. Check the selected
   motors and preview. Choose **Confirm arm supported and still**, then
   **Write motor zeros**. Keep every joint supported and still throughout.
   This writes internal motor zeros at the current pose and compensates the
   software offsets, preserving the physical meaning of the 3D model, limits,
   and saved poses. Zeroing at a pose does not make all model joint angles zero.
4. Plan from the live robot, preview, then explicitly execute. Setup never
   enables torque or starts a motion automatically.

Recording is passive and provides no powered support. It continues beyond the
current planning limits and through modeled self-contact. It cannot protect an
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

The update immediately changes the travel and mapping used by the editor,
IK, planner, hardware and self-contact workers. Old plans are discarded.
Self-contact at rest is reported but does not prevent saving the recording.
Move the supported arm clear before planning. Sequence execution still rejects blocking self-contact, out-of-bounds starts,
stale feedback, motor faults, and incomplete setup.

The active limits and mapping are saved atomically in the selected local
hardware configuration (`joint_limits` plus the existing mapping fields).
`public/robot/joint_profile.json` remains the commissioned baseline. Simulation
without a hardware profile uses that baseline; loading the local profile without
`--allow-physical-execution` also loads its recorded limits, without connecting
CAN. Existing projects and commissioning evidence are not rewritten.

Recordings and setup receipts, including before/after configuration and each
motor-zero result, stay under `.runtime/joint-surveys/`. Export them from the
same panel. Applying or zeroing requires the hardware launcher, the verified
manufacturer profile, fresh stationary feedback, and a server-retained review
that expires after five minutes. Movement or Stop cancels the review.

Before any motor-zero write, execution is disabled persistently. If a write or
verification fails, every motor is disabled and execution stays locked across
restart. Inspect the receipt and the fault, reconnect, then make and apply a
**new full-travel recording** to restore the references; an old recording cannot
unlock changed motor coordinates. The operation never automatically retries a
zero, clears motor faults, or changes gains, modes, or range flags.

The driver uses MotorBridge 0.6.0 over 1 Mbps CAN with host `0xFD`.
J1–J3 use RS06 motors. J4–J7 use RS00, with J7 absent on Wingman.
`scripts/python.sh` loads the bundled macOS PCBUSB library for this
process only and leaves host networking and system drivers unchanged.

## Motion and physics

The planner tries a direct route first and can use RRT detours around
self-contact for joint moves. The preview and driver evaluate the same
curves. The driver sends matching velocity and skips missed deadlines.
Straight tool strokes use continuous joint splines. A gripper opening saved
with a pose follows the arm move as a separate finger action.

**Program settings → Between poses** selects **Stop** (default) or **Flow
through**. Flow applies to adjacent Go to pose edges, including detours.
A joint continuing in the same direction passes the junction at the smaller
of the two average segment speeds. A reversal or stationary joint still
stops. Waits, transfers, gripper actions, moves and pushes keep their stops.
The seventh-degree curve stays within the rest-to-rest derivative bounds
and is checked again for self-contact. Durations stay fixed. A blended
waypoint error is measured while passing the target. Exports include
`blending.passes_through` and `blend_through`.

**Program settings → Ramps** offers Standard, Gentle and Extra gentle.
Planned speed uses 0.0833–100% (0.05–60 internally). Application maxima
are 15 rad/s for arm joints and 0.06 m/s nominal finger speed. Acceleration
and jerk also constrain timing. These software settings do not establish
physical performance under load.

Above internal speed 10, ordinary motions scale uniformly. Halving the
setting while remaining in that range doubles the movement duration,
halves velocity, quarters acceleration and reduces jerk to one eighth.
Below that range, constraints determine duration. Dock strokes also obey
the transfer profile. Step overrides apply only to arm motion. A wait
retains its specified duration, and fingers use the program speed.
Exported segments report overrides and derivative limits.

### Timing and trace export

On macOS, powered sessions request a temporary latency-critical activity and
give the CAN worker user-interactive thread priority before enabling the
motors. Failure to establish these settings blocks enable. The activity
prevents idle system sleep through powered holds and ends after disable.
It does not change persistent power settings or guarantee scheduling.
Kinematics, self-contact and gravity stay outside the CAN worker. During
manual jog, the approved trajectory and its bounded stop remain available
even while the jog planning and history lock is busy.

**Settings → Export motion trace** retains commanded/measured positions and velocities,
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
alignment, and five seconds settling at any command rate. Numeric columns are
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
A 2026-12-01 controller-jog trace still showed a 242 ms deadline wait with about
3 ms of process CPU and no GC pause: the stall sits in the wait interval and its
trigger is unidentified (see [STATUS.md](STATUS.md#known-issues)). Traces keep the
longest wait slice and report interruption count and maximum command age
separately from normal sample intervals. OS scheduling, interpreter, USB, power
and drive outages can still interrupt control and expire the watchdog. Feedback
is asynchronous; encoder tracking is not a direct vibration measurement.

### Offline calculations

Keep CPU-heavy work off the host whenever any motor may be powered.
Check fresh `/api/status` for an idle session with every installed motor
off before building, testing, running offline analysis or exporting a trace.
The optional physics environment is separate from the live controller.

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
limits the fit. The measurements do not establish
absolute encoder accuracy or agreement with every physical contact.
Evidence and previous references are preserved in
[`docs/hardware/model-home-reference-2026-11-28.json`](hardware/model-home-reference-2026-11-28.json).
The measured home is retained exactly even if a different active limit profile
excludes it. Planning still enforces that profile's limits.

The separate [Wingman pipette harness v3, 1 mm per side](cad/wingman-pipette-harness-v3-1mm/README.md)
is the current dry-fit redesign (raised lower edge, rear finger-rest capture,
thin fit gauges, 2 mm total nominal clearance). It needs a real ejector/fit check
before the full mount is printed; CAD checks do not validate the mechanism.
V2 failed physical fit (ejector interference, looseness, upward slipping), but
its geometry is still the source of the runtime pipette-assembly collision and
load model because v3 has not been fit-checked. V1 keeps the photo-based ejector
estimate and the shared build helpers that v2 imports. The original 0.45 mm v3
was moved to the local archive on 2026-12-06. None of this harness work changes
Motion Studio's bare-Wingman gravity model.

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
Modeled self-contact uses a 0.5 mm overlap threshold, except link2/link5
where the measured folded-Home rest has a 0.7 mm allowance. The
[rest-contact evidence](hardware/folded-home-rest-contact-2026-12-03.json)
documents that pair. Blocking reports retain full penetration depth.
The same tolerances apply to pose checks, planning, startup and supervised
playback. Live and manual controller jog bypass these checks entirely.
Discrete checks and nominal CAD cannot account for unmodeled cables, payloads,
fixtures, or tracking errors. The source geometry and license records remain in
`public/robot/`; `docs/hardware/link2-link5-alignment.json` records the earlier
elbow alignment, and `docs/hardware/model-home-reference-2026-11-28.json`
records the current J2–J4 fit. A changed model reference can make an older saved
pose fail collision checking. Recheck poses and sequences; retain those failures
instead of changing limits or excluding collision pairs to accept old results.
