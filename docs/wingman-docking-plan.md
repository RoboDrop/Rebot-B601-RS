# A straight Wingman tool change on the B601-RS

Engineering basis for Motion Studio · December 2026

**Implementation update.** [Dock line](operator-guide.md#dock-line) is now
implemented and tested offline. References to the previous controller below
describe the baseline used for the design. Ordinary pushes retain that behavior.
The controller uses a servo-equivalent spring on the two lateral and three
rotation axes. It sizes the additional axial spring from signed static
headroom at slowdown onset. The measured feedback age, loop period and
commissioned Kp/Kd determine how much response is immediate. Stroke-local
integrators supply axial pressure and correct transverse drift. All drive gains, gravity
corrections and motor ratings are unchanged.

## Final insertion at W2

On December 18 the [second adapter return](hardware/wingman-redock-2026-12-18.json)
reached W3 and switched support. W2 timed out with 1.45 mm position error,
0.17 mm axial error and 0.00164 rad rotation error in the arrival record.
The 1 mm position check failed throughout the five-second wait. At 55.400 s
the projected position led by 0.023 mm and the previous controller dropped
27.96 N of stored pressure. This happened after the cross-track error had
already exceeded 1 mm. Encoders alone cannot distinguish flex, friction,
slot registration or latch state.

**Current controller.** Use the commissioned springs and damping. Accumulate
signed error independently on the two transverse axes beyond their projected
command and report resolution. Each integral uses the local servo-equivalent
spring and the existing assist rise time, extended if needed for feedback
delay. A reversal clears the corresponding stored correction. A resolved
lead or a resolved step across zero unloads axial pressure. Sub-bin crossings
retain it. There is no offset to the taught pose.

Every tick, allocate the fast alignment springs first, then reserve feasible
stored forward pressure. Within the lateral tolerance, protect the forward
spring too. Fit the transverse integral to the remaining signed feedforward,
estimated total joint and automatic changer limits. Saturation freezes a
still-resisted component, including through brief drive feedback spikes
during a stationary transfer. Recompute the deliverable amount every tick.
Allocate remaining forward demand from that feasible combination. If
opposing torques free a lateral constraint, recheck both allocations in
the same tick. The calculation uses at most two passes.

Outside the existing cross-track or orientation tolerance, pause travel.
While transverse error exceeds 1 mm and dominates forward lag, stop axial
integral growth. A larger backdrive can still build support at the fixed
reference. After verified arrival, only a fresh position miss can build
more transverse correction. The forward integral cannot increase. All
existing arrival, transfer, stall and stop checks remain in force.

**Fixed feedback replay.** Reconstruct as for the earlier W3 replay below.
The prior calculation reproduced the 472 moving and 1,000 waiting commands
to within 1e-12 N·m. The revised calculation first requested a path pause
at 53.805 s. Subsequent samples still use the original path and feedback.

| Command on the recorded W2 wait | Previous | Revised |
| --- | ---: | ---: |
| Minimum axial assist | 0 N | 14.77 N |
| Median transverse assist magnitude | 2.42 N | 23.10 N |
| Median axial assist | 26.37 N | 14.92 N |
| Ticks at a rated constraint in the last second | 0/200 | 198/200 (J4) |

Peak estimated resultant over the 1,472 samples was 47.06 N. Both signed
torque checks stayed within the [rated values](../rebot_planner/force_guard.py)
on all 5,925 assisted samples across the five recorded strokes. Replaying
the earlier W3 wait also reached the available effort on all 1,000 ticks.
These are allocated commands. Replay cannot predict physical forces,
the corrected path or engagement.

**Closed-loop estimate.** The [fixture regression](../tests/test_physics.py)
starts from the measured timeout position, using the W2 inertia, a linear
20 N/mm lateral guide and a constant disturbance chosen to balance the
estimated static torque at that offset. The estimate uses the last second
of command and encoder data. It excludes velocity noise and does not model
the latch. With 10 ms feedback delay at 200 Hz, the simulated arm passed
arrival at 2.495 s and the one-second recheck at 0.997 mm. With position
quantization and alternating velocity noise it passed at 2.405 s and
rechecked at 0.973 mm. Both cases also passed at 50, 100 and 400 Hz.
Another 200 Hz check cycled the final three seconds of recorded velocity
feedback after subtracting the mean, with five different starting offsets.
All five simulated rechecks were between 0.966 and 0.978 mm.
The margin is small. The earlier W3 sudden-release hazard still applies.
Verify independently on an instrumented fixture before contact.

## December 18 return

The [adapter-only sequence](../projects/wingman-undock-show-redock.json)
reached the show pose after pickup. Its W4 → W3 approach returned along
tool +Y 58 mm and +Z 3 mm. The old time-based fade reduced axial assist to
0.55 N on the last moving tick, then to zero during the entire 5 s check.
The coupling fell back to about 2.25 mm from W3. There was no return
weight transfer or W3 → W2 stroke. The [recorded sample](hardware/wingman-prelock-2026-12-18.json)
identifies the original trace by digest and excludes manual intervention.

**Earlier axial-only revision.** The baseline reproduced all 1,436 return-stroke assist vectors.
The revised calculation reused those measured states plus the next 1,000
arrival samples. For each tick, subtract the original extra effort from
the sent feedforward, reconstruct drive PD with the recorded target and
feedback, and match each joint's report to its last sent reference. During
the wait, select the incoming stroke at its final knot. Compare the
resulting signed feedforward and estimated total torque to
[`RATED_NM`](../rebot_planner/force_guard.py) and check the estimated flange resultant.

| Recorded instant | Original axial assist | Revised allocation | Available on that tick |
| --- | ---: | ---: | ---: |
| Old peak request at 51.270 s | 17.07 N | 35.78 N | 35.78 N |
| Last moving tick at 52.035 s | 0.55 N | 37.88 N | 37.88 N |
| First W3 check at 52.040 s | 0 N | 35.48 N | 35.48 N |
| Median over W3 wait | 0 N | 34.74 N | 34.74 N |

All 1,000 waiting commands used the full feasible axial effort. J4
limited 974 samples and J3 the remaining 26. The largest modeled resultant
over all 2,436 ticks was 53.43 N. Replay holds encoder feedback fixed.
It tests the controller's requests and allocation, and cannot predict the
new trajectory, real contact forces or latch state.

**Earlier pressure control.** The projected positive lag drove the immediate
spring. A single integral replaces the old slow filter. Its gain uses
static axial capacity divided by the existing slowdown distance and
delay-aware rise time. Accumulate only when lag exceeds the projected
position resolution of one command bin plus one report bin
([MotorBridge 0.6](https://github.com/motorbridge/motorbridge/blob/v0.6.0/motor_vendors/robstride/src/protocol.rs#L144-L231)).
At W3 this is about 0.38 mm. This suppresses integration of quantization
noise while leaving the spring active. A velocity spike alone cannot erase
pressure. Freeze integration on saturation, trim retained effort to what
fits. The former reset on any measured closure is superseded by the
resolution-aware check above.
Stop, faults, timeouts and guarded withdrawal exclude assist.

**Sudden release.** The [loaded W3 regression](../tests/test_physics.py)
starts at the recorded miss, with a synthetic 40 N opposing load, 3 N
vertical disturbance and a 20 N/mm lateral guide. At 200 Hz with 10 ms
feedback delay the model settled within 0.38 mm of W3 under load. Removing
the disturbance instantaneously produced about 2.9 mm of axial overshoot
before recovery. At 50 Hz with 20 ms delay it reached 7.3 mm. These are
linearized stress tests. Verify physical stopping distance, latch release
and independent force protection before automatic contact.

## Earlier design checks

**Offline verification.** The [round-trip tests](../tests/test_docking.py)
use the December 17 W2 angles and a synthetic tool −Y slot. The isolated
planner returned 47.59 N out and 42.96 N in for the inner strokes with
holder support. Moving the virtual nozzle with unchanged inertials did
not change the coupling Jacobian or gravity. A separate worker check
showed zero gravity change at W2 and approximately −0.313/+0.364 N·m
on J2/J3 at W3 for pickup, with opposite signs on return. A simulated
Stop during the ramp retained the last support command.

The original [delayed-response regression](../tests/test_physics.py) used a
linearized six-joint inertia model, MIT springs and damping, a synthetic
20 N/mm lateral guide, 30 N opposing load and 3 N vertical disturbance.
A related calculation at the inner-stroke midpoints with 200 Hz commands
and 10 ms feedback delay exposed oscillation with immediate full added
stiffness. With the delay-dependent response, maximum axial error over
0.65–0.89 s was 0.96 mm out and 1.04 mm in. Corresponding cross-track
errors were 0.15 and 0.10 mm. These figures describe a stationary
disturbance test after settling. They exclude impact, real friction,
encoder noise, mount flex and latch transitions. They do not predict the
physical arm's accuracy.

**Control the center of the mating face throughout the change.** Advance along the slot only as fast as the face can stay aligned. When the holder resists, use the available joint effort to correct sideways motion and tilt and to overcome the resistance. Transfer the weight at the pre-lock point. Leave the explicit **Tool change** row at the seated pose.

**Two problems need separate tests.** The December 18 pulls show alignment errors with motor capacity still available. The estimated pipette adds a leverage problem. In an offline calculation on the recorded return, changing the force reference from nozzle to coupling recovered **7.8 N** of axial capacity at full load with identical motor ratings. Correct the geometry before increasing stiffness.

Jump to the [Program rows](#how-the-move-should-appear-in-program), [torque estimates](#calculation-and-cross-check), [other controllers](#what-carries-over-from-other-robots) or [verification plan](#smallest-implementation-and-verification-sequence).

## What the previous attempts tell us

| Observation | Implication |
| --- | --- |
| The December 17 adapter return reached the final 12 mm stroke after an outward pass. It stalled at 9.8 mm, 2.1 mm behind its command for 4 s. At the hold, the encoder-derived coupling pose was 2.21 mm from the seat along the slot, 1.46 mm off the line, including 0.74 mm high. | The historical controller estimated J3 at its rating on some ticks. It logged six limited ticks, no dropped assist and no overrun on this run. Peak axial assist was 66% of the 35 N request. Reproduce the last few millimeters in both directions. |
| The two December 18 Live pulls stopped on the old tilt condition at 0.31° and 0.30°. Both logged zero time over rated torque. The slower pull stopped at 3.02 mm of a planned 5 mm. | These stops came from software. The coupling still climbed about 0.67 and 0.52 mm. Removing a tilt threshold cannot straighten the face. |
| The final December 18 planned test stopped after 4.01 s correcting alignment. It reached 1.51 mm cross-track error and 0.55° peak tilt. A 40 N request reached only 30.4% peak assist. The recorded correction peaked at 0.75 N and 0.10 N·m, plus a separate wrist term. | No assist drop or control overrun. Reported motion peaks were 4.89 N·m at J3 and 1.34 N·m at J4. The old alignment behavior could stall with considerable capacity unused. Its plan described the tool side as docked throughout and contained no transfer. Actual latch state is unknown. |
| The [December 3 holder investigation](hardware/wingman-holder-registration-2026-12-03-taught.json) found a 7.7° disagreement in slot direction and approximately 1.2 mm of side displacement over 10 mm with the older direction. | A 7.7° error alone makes two 12 mm lines end about 1.6 mm apart. Verify the current slot independently of CAD and the base axes. Never apply the historical correction to a new holder. |
| In [earlier bare-arm tests](STATUS.md#earlier-hardware-evidence), higher joint gains reduced mean sideways error from 1.21 to 0.81 mm and twist from 0.42° to 0.28°. A separate +1 mm docking height change jammed the mechanism and faulted J4. | The arm responds to stiffness changes, but those free-space results cannot establish a loaded contact setting. Keep the commissioned gains and the taught height. |

**The commanded lines differed.** The December 17 pull used a horizontal base direction of (0.09878, 0.99511, 0). The December 18 planned pull from the same joint reference used (0, 30, −2) mm. Their directions differ by 6.83°, or 1.43 mm cross-track after just 12 mm. This alone is comparable in scale to the alignment errors. Neither record proves the actual slot direction. The old alignment and tilt stops have already been removed from the current Program path.

Local evidence predates the Program revision. Measurements are encoder estimates. The operator also pushed the arm during some December 17 tests. Those peaks cannot identify latch resistance. There is no latch sensor or calibrated flange force measurement.

- `.runtime/analysis/wingman-return-2026-12-17-1925/last.json`, `.runtime/analysis/dock-stiffness-2026-12-17/tracking.txt`
- `.runtime/traces/live-impedance-2026-12-18-{5cfdb933,ed349c9f}.json`, `.runtime/analysis/cartesian-impedance-1218/undock-comparison.svg`
- `.runtime/traces/before-impedance-rollback-ce67ae23.json`

## How the move should appear in Program

Add **Dock line** to the existing XYZ mode menu beside **Move only**, **Push · N** and **Push · N·m** for Wingman. Reuse **Tool axes / Base axes**, **X Y Z**, **From two poses**, **Speed** and the result area. No gain fields or extra panel. Request only the effort needed, up to the physically available amount. Display the predicted weakest point in the existing result area, for example `Available · … N · J…`. Hover or focus gives the location, direction, load and assumptions. Show `Unverified` when the estimate is unavailable.

The operator specifies each stroke. The proposed sequence has three straight rows and one stationary **Tool change** for each direction.

| Pickup from the holder | Return to the holder |
| --- | --- |
| Start at W1 with **Bare wrist** | Start at W4 carrying **Adapter** or **Pipette** |
| **Dock line** W1 → W2 along the mating normal | **Dock line** W4 → W3 along the verified approach |
| **Tool change** → Adapter or Pipette at W2 | **Dock line** W3 → W2 straight into the slot |
| **Dock line** W2 → W3 straight out 12 mm | **Tool change** → Bare wrist at W2 |
| **Dock line** W3 → W4 to clear the holder | **Dock line** W2 → W1 with the existing guarded withdrawal |

**W2** is the hand-taught fully seated coupling pose. Derive W1 on its normal at least 25 mm away. Derive W3 at 12 mm along the verified in-plane slot direction. W4 is at least 70 mm from W2. Reverse the same geometry for return. TripleA recommends a slight incline only on the outer W3–W4 leg. Specify it explicitly if verified on this fixture. On operator direction (2026-12-19, arm flex opening the faces in the slot) each transfer may set an explicit seat tilt, held on all its legs, and a seat push into the face at W2. Use straight segments with a full stop at each waypoint. The manual's 0.5 mm corner radius applies to turns. It gives no tracking tolerance. [Wingman guide §8.1](https://triplea-robotics.com/wp-content/uploads/TripleA-robotics_WINGMAN_User-Guide.pdf#page=24) and [§8.6 for other robots](https://triplea-robotics.com/wp-content/uploads/TripleA-robotics_WINGMAN_User-Guide.pdf#page=48).

Keep the tool face at W2 orientation on every leg. Confirm the slot axis from the actual holder and a second reference along the guide, using the latter to check direction only. A relative displacement begins at the stroke's own start. If its endpoint or orientation misses the frozen W2 reference, identify the mismatch at plan time. Never insert a joint move, silently rotate the wrist or change the recording to make it fit. **Go to holder** alone does not guarantee a straight approach.

## Three changes in the controller

### 1. Use the same physical point for position, effort and progress

[Calculate XYZ](../web/src/coordinates.js) already subtracts coupling positions. [RobotModel](../rebot_planner/model.py) selects the carried tool tip when attached. The [push schedule](../rebot_planner/planning.py) uses that selected point for the force Jacobian and for lag. For a perfect translation at fixed orientation, every rigidly attached point moves by the same displacement. When the wrist tilts or the controller applies force, the choice of point matters.

The [catalogue](../public/robot/tools/wingman/attachments/manifest.json) puts the adapter face 6 mm from the coupling and the estimated pipette tip 142.4 mm away. At the latter offset, 0.3° of rotation can look like 0.75 mm of translation. Its projection onto the stroke can exceed the current 0.5 mm assist onset. A 35 N force applied at the wrong point can add up to 4.99 N·m of moment about the coupling, depending on direction. This is a worst-case lever calculation. The effect is much smaller with the adapter alone.

Use the `wingman_tcp` transform and its full six-row geometric Jacobian for dock path validation, feedback, velocity, assist, arrival and release. Use the mating center as the reference for the resultant wrench, including moments from asymmetric contact. Keep the pipette tip for work away from the holder. Retain the actual carried meshes and load on every applicable check. A regression test should move only the virtual nozzle with the physical load held constant. This must leave docking errors, assist torques and transfer decisions unchanged.

### 2. Separate attachment at W2 from weight transfer at W3

A pose records joint coordinates and a tool snapshot. The recorded load matters for interpreting sag and reproducing a measurement. **Starting tool** and explicit changes determine what the running program carries. **Calculate XYZ** copies displacement only. A bare and a loaded recording may differ through structural flex, gravity error and holder preload. Preserve both. Check any discrepancy against an external reference before treating it as a commanded offset.

[Today's controller](../rebot_planner/hardware.py) selects the new model when arrival at W2 settles. That switches carried geometry and gravity together. TripleA places the payload and center-of-gravity change at **W3**, where the tool is supported by both arm and holder. W4 is the locked waypoint and the place for the working TCP and tool utilities. [Manufacturer procedure, step 15](https://triplea-robotics.com/wp-content/uploads/TripleA-robotics_WINGMAN_User-Guide.pdf#page=48).

| State | Geometry for self-contact | Gravity command |
| --- | --- | --- |
| W1 ↔ W2 | Bare wrist | Permanently installed wrist only |
| W2 ↔ W3 | Include attached assembly on both passes | Holder-supported side of transition |
| W3 ↔ W4 | Include attached assembly | Full measured assembly support |

Only an explicit change at W2 authorizes the paired W3 event. Bind it in the retained plan before execution, including on return when W3 comes first. W3 is a measured waypoint with zero commanded velocity. Keep the position target fixed there. Apply the existing slew limit to the signed difference between the two support vectors at the same measured joint angles. Increase support on pickup, decrease it on return. Verify fresh load results, settled alignment and actual completion of the ramp before advancing. Keep the existing transfer checks and wait deadlines. A missed or ambiguous transition goes to powered hold with the last valid support and explicit operator recovery.

The gravity command is a model of load sharing. The fraction of weight actually supported by the holder is unknown. Compare both predicted support states through the overlap and measure the reaction around W3 before assuming it is correct. Never infer a latch from a torque jump. The fixed wrist estimate of 210 g stays present. The removable [156 g adapter or approximately 470 g complete assembly](../public/robot/tools/wingman/attachments/load_estimates.json) adds about 1.53 or 4.61 N in gravity. The latter already includes the adapter. Weigh the actual assembly and establish its center of mass. The installed gravity fit used bare-wrist holds.

### 3. Make the arm resist drift while it advances

Today's [ForceMoveSchedule](../rebot_planner/planning.py) measures lag in one direction. It starts assisting at 0.5 mm, targets full assist at 2 mm, takes 0.4 s to rise, slows progression at 1.5 mm and pauses it at 3 mm. It fades assistance near the end and can advance plan time at up to twice nominal speed on release. Ordinary joint servos resist other errors. The new dock mode needs a separate response to translation across the line and rotation of the face.

1. **Keep the local servo.** Command the existing checked joint position and velocity. Keep the commissioned RobStride MIT gains, gravity, friction and ripple. Use the last target actually sent and time-aligned encoder feedback. Keep the reference orientation fixed even as the measured tool tips.
2. **Measure the error in the slot frame.** Let `d` be the signed unit vector along the stroke and `P = I − d dᵀ`. Split coupling position error into axial lag and the two components perpendicular to the line. Split orientation error into tilt of the face normal and spin about it. Use rotation vectors in the same base frame as the Jacobian. Keep absolute alignment to the taught datum visible even if there is a starting preload.
3. **Correct all six axes together.** Apply a restoring force across the line and a restoring moment for rotation. Use finite, damped stiffness with priority on face parallelism. Handle ordinary sliding resistance with axial assist that rises with measured lag and closing-speed error. If tilt grows, reduce axial demand enough to recover alignment while keeping the correction active. On breakaway unload assist promptly, with no stored integral, catch-up burst, automatic search or push beyond the endpoint.
4. **Use the remaining torque continuously.** Give gravity and tracking priority, then alignment, then axial assist. Intersect the signed joint inequalities below every tick. A transient reduction can clear within an uninterrupted healthy stroke. A stop, fault, unverified load, loss of control or real stall still latches the existing powered hold. No automatic retry. Keep the withdrawal after return unassisted and guarded against a still-latched tool.

For implementation, the small-error approximation at the coupling is

```text
[ep, eR] ≈ Jc(qref) (qref − qmeas)
eSide    = P ep
Fside    = P (Kside eSide + Dside P (vref − vmeas))
Mface    = Krot eR + Drot (ωref − ωmeas)
τextra   = Jcᵀ [Fside + d f, Mface]
```

Here `f` is the requested incremental assistance after accounting for the drive's own response. For small errors the sign of the command must oppose deviation. At a stationary reference the added damping must dissipate energy. Check both signs against independent forward kinematics (FK), including around reversals. An off-center contact creates a moment, so a three-axis force estimate alone is insufficient.

**How to choose stiffness.** Estimate the existing servo compliance `C = Jc diag(1/Kp) Jcᵀ` at each point. Measure the actual change in face height, sideways displacement and tilt under a known force and moment with an instrumented fixture. Use the measured guide clearance and engagement span to set the permitted translation and angle. Size the *additional* stiffness from disturbance divided by allowable deflection after accounting for the existing coupled response. Verify the result with delayed feedback and real contact. Keep most damping in the drives. Add only the damping justified by measured decay, noise and phase lag. A fixed axis correction of 0.75 N or a universal tilt trip derived from a previous experiment would repeat the earlier problem.

## Available torque in the recorded pose

The [Seeed drive mapping](https://wiki.seeedstudio.com/rebot_arm_b601_rs_mit_control/), [RS06 manual](https://files.seeedstudio.com/products/RobStride/Product%20Literature/RS06/RS06User%20Manual251112.pdf#page=3), [RS00 manual](https://files.seeedstudio.com/products/RobStride/Product%20Literature/RS00/RS00User%20Manual251112.pdf#page=3), [MotorBridge 0.6.0 source](https://github.com/motorbridge/motorbridge/blob/v0.6.0/motor_vendors/robstride/src/motor.rs#L159-L164) and [commissioned profile](../config/hardware.local.json) establish different limits.

| Joints | Drive / reduction | Rated / peak torque | Installed Kp / Kd | Encodable Kp / Kd maxima |
| --- | --- | --- | --- | --- |
| J1–J3 | RS06 · 9:1 | 11 / 36 N·m | 150 / 8.3, 10, 10 | 5000 / 100 |
| J4–J6 | RS00 · 10:1 | 5 / 14 N·m | 100 / 5 each | 500 / 5 |

The [stored drive audit](hardware/current-motor-profile-audit.json) reports 36 and 14 N·m for `limitTorque`. That is historical register evidence. The wrist is already at the packet's damping ceiling. The drive internally adds position and velocity feedback to feedforward in [operation control mode](https://files.seeedstudio.com/products/RobStride/Product%20Literature/RS06/RS06User%20Manual251112.pdf#page=31). Command range, rated operation and transient overload are different quantities. The cited overload curves specify 24 rpm and 25 °C ambient. They cannot establish a repeated near-zero-speed stall allowance on this assembled arm. Keep [RATED_NM](../rebot_planner/force_guard.py) as the effort reference. On operator direction (2026-12-19, return insertion stopping at J4's rating) a Dock line may explicitly select `PEAK_NM` for that line only. Do not change drive parameters or assume continuous rated torque is available indefinitely at stall.

### Calculation and cross-check

For the December 17 trace, use the first transfer's W2 joint angles and the recorded outward and return directions. Sample each of the two inner strokes at the planner's 25 knots. At each, calculate the motor torque per newton `u = Jvᵀ d` and the signed support `g` with the [installed gravity profile](../config/gravity.wingman.json), bias and estimated load. Solve `−rated ≤ g + u f ≤ rated` for positive force. Take the smallest upper bound across joints and samples. Repeating this for the nozzle, adapter tip and coupling isolates the effect of moving the force reference.

| Weight supported by arm | Force point | Pickup W2 → W3 | Return W3 → W2 |
| --- | --- | ---: | ---: |
| Fixed wrist only | Coupling | 47.6 N · J4 | 43.0 N · J4 |
| Wrist + adapter | Adapter tip | 46.1 N · J4 | 41.4 N · J4 |
| Wrist + adapter | Coupling | 47.7 N · J4 | 42.9 N · J4 |
| Wrist + pipette assembly | Nozzle | 36.1 N · J4 | 30.0 N · J3 |
| Wrist + pipette assembly | Coupling | 48.6 N · J4 | 37.8 N · J3 |

These are **static estimates**, with both extreme support states shown. The pipette cases are hypothetical on the recorded adapter path. The calculation excludes tracking, friction, ripple, acceleration, corrective moments, fixture reaction and structural flex. It does not validate clearance, guarantee delivered force or define a new limit. The [WM1-P-03-01 datasheet](https://triplea-robotics.com/wp-content/uploads/TripleA-robotics_WINGMAN_Brochure.pdf#page=30) gives about **30–40 N** automatic-change resistance. At W2 a 40 N inward force with full pipette support would require about **11.33 N·m on J3** even at the coupling. A different approach posture or reduced binding may be necessary.

Three more checks show why the proposed changes matter.

- **Planner rejection.** For the same loaded 12 mm return, the existing scheduler rejects 35 N referenced to the nozzle because J4 assist alone reaches 5.21 N·m. Referencing the coupling raises the assist-only calculation from 33.6 to 45.3 N. The signed gravity calculation above gives the more useful estimate.
- **Runtime loss of assist.** In an offline call to the current scheduler at the return midpoint, a 32 N request, sustained synthetic 2 mm lag, gravity only and 5 ms updates caused J3 feedforward to cross 11 N·m. All assistance was then suppressed even when lag fell to 0.8 mm. With the coupling reference the same calculation reached 32 N and J3 totaled 10.03 N·m. This tests software arithmetic only.
- **Load handoff.** At W2 the modeled adapter changes J2/J3 support by −0.324/+0.363 N·m. The estimated pipette changes it by −1.065/+1.184 N·m. If the rack bears all the weight while the arm supplies full compensation, the unconstrained joint-spring estimate gives roughly 1.03 mm rise and 0.27° tilt for the adapter, 3.38 mm and 0.92° for the pipette. Contact can convert that motion into force. The similarity to earlier errors suggests a testable hypothesis.

### How to allocate the effort

At this W2 the current joint springs alone give about 1.94 N/mm along the recorded slot. At 1 mm lag the current 35 N assist setting targets just 11.7 N before ramping and fading. Even with the joint springs the simple static sum is only about 13.6 N. That helps explain why stiffening joints alone cannot overcome 30–40 N with little deflection.

Today's runtime compares the signed feedforward sum to each motor rating, omitting the drive's internal position and velocity feedback. If any joint exceeds its rating, `ForceMoveSchedule.effort` records a drop and returns no assistance for the rest of that stroke. Replace this behavior for **Dock line**. Preserve the evidence when a joint restricts the request, including its identity, duration, requested and delivered effort, cross-track error and tilt.

For the dock mode, derive the axial response from measured breakaway force and admissible elastic travel. A first test model is `f = max(0, Kextra × lag + Dextra × lag_rate)`. Size the added spring from the missing effort at the allowed lag. Confirm its rise time, decay on breakaway and stability in an instrumented compliant fixture. Do not preload empty space. Keep correction active through final progress, then unload smoothly at zero speed while still inside the checked stroke. Require measured arrival with settled alignment before the next state. If assistance cannot be removed without losing the seat, hold and report that failure. Do not add a seating press or extend the path.

For each control sample, estimate the signed base torque `b` from actual gravity support, friction, ripple, anticipated drive PD and the feasible alignment correction. Maintain a separate check on the transmitted feedforward. For the axial request, find the intersection over all six joints of

```text
−Rᵢ ≤ bᵢ + uᵢ f ≤ Rᵢ       0 ≤ f ≤ requested assist
```

Handle zero leverage and both signs directly. Scale the axial wrench as a unit so the direction stays correct. If an alignment term itself cannot fit, scale it coherently and withhold forward progress. Never reduce gravity to free effort. Never use assist to hide a base overload. Check the predicted full command as well as feedforward, keeping drive-side PD uncertainty explicit. At plan time include the trajectory dynamics without counting gravity twice. At runtime avoid adding both inverse-dynamics tracking effort and the PD torque that supplies it. Preserve any sourced project envelope in its existing scope.

TripleA requires a **100 N maximum flange force** during automatic changes. It covers the physical result, including feedback, impact and off-axis load. Clipping a requested feedforward number to 100 N cannot demonstrate compliance. The [guide §9.7](https://triplea-robotics.com/wp-content/uploads/TripleA-robotics_WINGMAN_User-Guide.pdf#page=53) and [troubleshooting instructions](https://triplea-robotics.com/wp-content/uploads/TripleA-robotics_WINGMAN_User-Guide.pdf#page=60) require effective force limiting and stopping performance. Establish that protection independently before automatic contact. A powered hold can sustain contact force. It is not by itself a flange force limiter.

Retain the current 20 mm/s change profile across the entire marked path, including runtime progression. It is [TripleA's adjustable default](https://triplea-robotics.com/wp-content/uploads/TripleA-robotics_WINGMAN_User-Guide.pdf#page=42). Check imbalance from gravity and acceleration against the [holder's directional moment ratings](https://triplea-robotics.com/wp-content/uploads/TripleA-robotics_WINGMAN_Brochure.pdf#page=31) separately from axial assist. The 5 kg holder load rating and 1 N·m balance specification do not describe insertion force.

## What carries over from other robots

| Reference | Application to this arm |
| --- | --- |
| [Seeed B601-RS gravity controller](https://github.com/Seeed-Projects/reBotArm_control_py/blob/131dcf2c252802be54903e3f14c3222e16ce4125/reBotArm_control_py/controllers/gravity_compensation.py) | Keep support in MIT feedforward. Teaching follows measured position, which would let the reference drift during docking. Track a fixed line instead. |
| [Franka Cartesian impedance example](https://github.com/frankarobotics/libfranka/blob/main/examples/cartesian_impedance_control.cpp) and [Mayr controller](https://github.com/matthias-mayr/Cartesian-Impedance-Controller) | Use the Jacobian transpose and separate translation, rotation and commanded wrench. The RobStrides already provide joint springs and damping. Adding a complete second set would double count stiffness. Six joints controlling six coordinates leave no general spare posture axis. |
| [UR force mode](https://www.universal-robots.com/manuals/EN/HTML/SW5_19/Content/prod-scriptmanual/G5/force_mode_task_frame_selection_vector.htm) and [payload transitions](https://www.universal-robots.com/manuals/EN/HTML/SW10_15/Content/prod-scriptmanual/all_scripts/set_target_payload.htm) | Use a task frame and a smooth payload change. With no calibrated flange feedback, describe this implementation as position-based impedance with axial assist. It cannot regulate an exact contact force. |
| [ROS 2 admittance controller](https://control.ros.org/rolling/doc/ros2_controllers/admittance_controller/doc/userdoc.html) and [Linderoth et al. on low-speed friction](https://lucris.lub.lu.se/ws/files/2503573/4191949.pdf) | A measured wrench can drive compliant motion. Drive torque residuals include friction, support error and load-dependent reporting bias. The [known J2/J3 and J5 residuals](STATUS.md#known-issues) make a high-gain force integrator unsuitable here. |
| [MIT manipulation notes on insertion](https://manipulation.mit.edu/force.html) and [Modern Robotics on separating constrained directions](https://modernrobotics.northwestern.edu/nu-gm-book-resource/11-6-hybrid-motion-force-control/) | A tilted contact can wedge and increase friction. Keep the pose reference stiff but allow finite compliance at the interface. Worsening side load with no progress calls for a geometry check. |
| [Zhao et al. on delay in distributed impedance](https://arxiv.org/abs/1501.02854) | Delayed damping feedback can destabilize stiff contact. Leave fast damping on the drives, keep the host at the measured 200 Hz and test the added correction against recorded delays and noise. |

## Smallest implementation and verification sequence

1. **Measure the baseline.** Inspect holder rigidity, horizontal mounting, lever symmetry, the printed adapter, cable loads and slot drag. Check cleaning and lubrication per [TripleA §§10–11](https://triplea-robotics.com/wp-content/uploads/TripleA-robotics_WINGMAN_User-Guide.pdf#page=58). Measure slot direction, engagement clearance and actual assembly weight and balance. Obtain two-sided free-space holds with bare wrist and each known load near W1, W3 and W4, clear of contact. Verify physical face motion externally. Encoders cannot see bracket flex. Do not retune from hand-disturbed measurements.
2. **Fix the point and load schedule first.** In [planning](../rebot_planner/planning.py) use the coupling for the marked lines, pair W3 with each explicit W2 transfer after expanding repeats, and validate both directions. Keep [geometry](../rebot_planner/tool_loads.py) and gravity selection distinct in [the existing workers](../rebot_planner/collision_monitor.py). Carry the same schedule into preview, dynamics, trace and retained execution. No implicit transfers or automatic approach. Compare command discontinuities and drift before adding stiffness.
3. **Add the correction and continuous allocation.** Precompute coupling Jacobians in the planner. Bound interpolation error against dense FK. Use fresh isolated worker results for validation and exact waypoint checks. Keep only small vector operations and lookups in [the CAN owner](../rebot_planner/hardware.py). Preserve the existing stall checks, measured travel, self-contact, watchdog, timing, temperature, feedback, lease, Stop and Release behavior. Strip all extra effort from cached holds. Preserve the active support state on every exit, including an interrupted W3 ramp.
4. **Expose one choice.** In [StepFields](../web/src/panels/StepFields.jsx) use a planned-only variant of `force_xyz` with automatic effort allocation. Validate it end to end in [Program](program.md), project import, [sequence serialization](../web/src/sequence.js), server capabilities and plan retention. Refuse ambiguous paths or unsupported versions. Keep previous pushes and saved projects unchanged. [Live](../web/src/live.js) continues to stop at pushes and transfers. Its trip value remains independent.
5. **Test without motors.** Replay the two historical directions and a common corrected line. Test sign reversals, payload snapshots, an offset nozzle, saturation and recovery, zero leverage, a jam, sudden release, delayed feedback and interrupted handoffs. Compare against independent FK and a fixture model with friction and contact stiffness. Old traces verify calculations only. They cannot demonstrate how a new feedback loop would move the arm. Run the repository suites, build and simulation-only UI checks once fresh telemetry confirms all motors off.
6. **Verify with supervised hardware only after independent protection is established.** Begin in free space, then on an instrumented fixture, then with the adapter and finally the weighed pipette. Keep people clear and pass-through energy isolated. Use an independent force and moment measurement with adequate bandwidth to verify transients and stopping. Confirm physical engagement and release separately. Test both directions under identical geometry and log every attempt, including failures. Export traces only after supported Release.

**Acceptance** requires lateral error plus edge displacement from tilt to fit within measured engagement clearance, corroborated by external metrology. At contact span radius `r`, a conservative first check is `cross-track error + r × |tilt in radians|` plus measurement uncertainty. Verify seating, latch, withdrawal and W3 load transfer on repeated cycles, with no force overshoot beyond the validated envelope, no unexplained assistance loss and no change to fault handling. Report worst values and successes per attempt for each load and direction. A consistent bind at the same position with available effort calls for checking alignment and friction. If the measured force exceeds what the limiting joint can provide while holding the face straight, change the fixture posture or reduce resistance before further gain work.
