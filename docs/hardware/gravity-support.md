# Wingman gravity support: estimated setup and supported checks

The normal server loads `config/gravity.wingman.json` for the bare Wingman.
It uses explicit load estimates and Seeed basic gravity control, without requiring a
manual `qualified` flag or certificate file. Loading does not enable motors.
Physical accuracy and fall prevention have not been established by the fake-motor
tests. One click on **Start gravity mode** explicitly powers the arm and starts
the transition; there is no sling checkbox or separate acknowledgement.

## Installed mass evidence

TripleA's [Wingman WM1-P datasheet](https://triplea-robotics.com/wp-content/uploads/TripleA-robotics_WINGMAN_Brochure_Datasheet_WM1-P-.pdf),
pages E-2/E-3 (PDF pages 3/4), lists approximately 280 g for the installed pair,
including bolts, and separately labels the robot-side part 126 g and tool-side
part 156 g. The separate figures are nominal and do not sum exactly to the
rounded pair specification. The drawings do not give the parts' centers of mass.

The current runtime assembly has only the robot-side changer. Its `link6` also
includes the retained rotor, custom printed v2 adapter, and installed fasteners.
The adapter design calls for M6×20 hardware, whereas the standard changer drawing
specifies M6×12. On November 28 the operator confirmed PLA, 20% infill, six walls,
eight top and eight bottom layers, and 0.15 resolution (interpreted as mm layer
height). The CAD README's 100% infill suggestion and 82.7 g solid-PLA calculation
do not describe that print. Neither 126 g nor 280 g is a valid
substitute for this whole assembly. Do not estimate a homogeneous density from
the collision hull or reuse the gripper's `link6` inertial.

An offline Bambu Studio reconstruction estimates the adapter itself at about
49 g with those settings, assuming a 0.4 mm nozzle, 0.42/0.45 mm outer/inner
line widths, grid infill, and PLA density 1.24 g/cm³. It excludes removable
support, brim, plate priming and fasteners. This is an estimated print mass,
not the original slicer job or a measured installed load.

The workspace's [component source inventory](wingman-gravity-sources-2026-11-28.json)
also records CAD-based rotor/adapter estimates and a changer centroid surrogate.
Those estimates remain distinct from measured installed values; the inventory
explicitly leaves combined mass/COM and live qualification incomplete.

The built-in combined estimate is **0.21 kg at [0.0001, 0, 0.022] m in link6**.
It combines the 126 g nominal changer, 48.6 g reconstructed print, 8.6 g rotor
estimate, and roughly 20–30 g allowance for replacement/additional fasteners.
COM is rounded from the component estimates with hardware near z=15 mm.
Fastener accounting, print mass and material distribution remain uncertain;
the combined estimate is deliberately not represented as a measurement.
Measured assembly mass and supported static tests can refine it later.

Supply any override's complete assembly mass and center of mass in **link6 coordinates**.
The payload entry uses **wingman_tcp coordinates** and must explicitly be zero
for this implementation's bare robot-side configuration. Nonzero payloads are
blocked because they also require corresponding collision geometry. Record
measurement/source and uncertainty. Static gravity support needs mass and center of mass; it does
not require a full inertia tensor. This does not qualify the PLA prototype's
mechanical strength or enable the separate Wingman rigid-body physics solver.

## Control behavior

`gravity.py` uses the existing FK frames, joint axes and CAD-origin corrections
to compute the gradient of gravitational potential energy. Existing arm-link
URDF masses remain assumptions to check against physical behavior. Complete Wingman
`link6` and payload values replace the absent Wingman inertials. Calculation runs
in the existing isolated collision worker. The CAN owner only validates, bounds,
rate-limits and applies the six results, with the commissioned motor signs.
No physics dependency is added to the live environment.

Before enable, the worker checks the measured pose; the controller requires
fresh sequenced feedback and valid bounded gravity effort. It preloads gravity
plus the commissioned holding gains, then follows Seeed example 9's transition
and measured-position control behavior.

### Seeed source and local adaptations

Source revision: `131dcf2c252802be54903e3f14c3222e16ce4125`:

- [Example 9 entry point](https://github.com/Seeed-Projects/reBotArm_control_py/blob/131dcf2c252802be54903e3f14c3222e16ce4125/example/9_gravity_compensation.py)
- [GravityCompensation controller](https://github.com/Seeed-Projects/reBotArm_control_py/blob/131dcf2c252802be54903e3f14c3222e16ce4125/reBotArm_control_py/controllers/gravity_compensation.py)
- [RS basic configuration](https://github.com/Seeed-Projects/reBotArm_control_py/blob/131dcf2c252802be54903e3f14c3222e16ce4125/config/rebotarm_rs.yaml)

The current example selects `profiles.basic`: Kp=15, Kd=2.5, torque scale=1,
and a 0.5-second cubic smoothstep transition. This differs from the older wiki
and controller class defaults. Target position blends from the captured start
towards live feedback during the transition; thereafter it follows measured
position on every cycle, with zero desired velocity. Gains blend from the
existing hold settings to the basic values. There is no integral term or
fixed-position lock. `TeachingTransition` implements this behavior locally;
it does not import another controller or open another CAN owner.

The added 0.01-rad Home drift gate and 0.1-rad/s hand-motion latch have been
removed. Recorded failures showed those gates restored full position stiffness
before guidance began. Joint travel, collision, feedback, watchdog, temperature,
CAN/drive and playback tracking protections remain unchanged.

The local implementation runs at the session command rate (200 Hz by default,
at most 400 Hz) instead of copying the upstream 500 Hz setting, and uses the Wingman load/model instead
of upstream gripper inertials. Gravity remains bounded and rate-limited in the
existing isolated-worker path. The example's automatic homing is not used:
Pause holds, and explicit Release turns all installed motors off. These are
software adaptations, not evidence of physical float quality or repeatability.

Playback retains normal gains and uses static feedforward, without an integral
term. It follows planned sequence timing. The former 0.003 rad arrival gate
prevented an observed run from advancing past time zero with about 0.0073 rad
of shoulder offset; it has been replaced by informational accuracy reports at
the operator's request. The 0.003 rad accuracy target is unchanged. Intermediate
waypoint reports use the first feedback sampled at that planned endpoint; the
final report refreshes while the arm holds, including whether the encoder window
is settled. All six joint errors are retained in the trace. The UI distinguishes
sequence playback from teaching and reports the largest waypoint error.
No claim of TCP millimeter accuracy follows from an angular error report.
Fresh-start, tracking-fault, bounds, collision, temperature and watchdog checks
still govern execution; the accuracy report does not change their thresholds.

| Event during a fully enabled gravity run | Response |
| --- | --- |
| Pause, browser heartbeat loss, teaching deadline, gravity effort outside the configured envelope, motion outrunning a fresh valid gravity result | Cancel guidance/sequence; latch powered hold at the last target |
| Powered hold | Restore commissioned position gains; retain last valid feedforward; keep fresh-feedback, collision, bounds, tracking, drive, temperature, send and loop-timing checks |
| Control-loop timing overrun, software/geometry failure, delayed or missing feedback, exhausted watchdog margin | Cancel motion; latch the cached last commanded position with zero velocity and last valid feedforward. No freshness gate may release torque. Record health as unverified when appropriate; never resume this session or re-enable a motor. |
| Explicit Release, disconnect, shutdown | Attempt to disable every installed motor |
| Confirmed drive fault or temperature cutoff | Send zero effort once and stop refreshing only that joint; retain fixed hold attempts on the remaining joints. Report the unavailable joint; never auto-enable it. |
| Failed hold send | Record the joint and failure; continue fixed hold attempts on other joints and retry on subsequent ticks without clearing faults or enabling motors |
| Interruption during startup before all motors are enabled | Abort startup; attempt to disable every installed motor |

The control loop reads the existing receive cache. MotorBridge 0.6.0's
[`poll_feedback_once` implementation](https://github.com/motorbridge/motorbridge/blob/v0.6.0/motor_core/src/controller.rs#L80)
locks the receive path and drains until the queue is empty; it is not a bounded
cache refresh. The
[`disable` implementation](https://github.com/motorbridge/motorbridge/blob/v0.6.0/motor_vendors/robstride/src/motor.rs#L429)
waits for status acknowledgement with a 240 ms timeout per host-ID attempt.
Neither belongs in recovery while other joints need hold refreshes. A protected
joint instead receives one zero-effort command and no further refresh; its
existing drive protection/watchdog remains active. A failed zero-effort send is
reported and does not prevent attempts on other joints.

Power retention is a software interruption behavior, not a fall-prevention
guarantee. A drive that turns itself off, lost electrical power, lost CAN, or a
process failure can defeat it. The existing 300 ms motor watchdog is unchanged.
On macOS, an execution-scoped `NSProcessInfo` user-initiated/latency-critical
activity and CAN-thread user-interactive QoS request reduce avoidable scheduling
throttling. They start after worker warmup, before motor enable, and remain until
motors are disabled. No persistent host setting is changed. They are scheduling
hints, not real-time guarantees. See Apple's
[activity API](https://developer.apple.com/documentation/foundation/processinfo?language=objc)
and [thread QoS guidance](https://developer.apple.com/library/archive/documentation/Performance/Conceptual/power_efficiency_guidelines_osx/PrioritizeWorkAtTheTaskLevel.html).
Powered hold has no automatic resume or unchecked Home recovery. A fault hold
also blocks explicit resume for that session; support the arm before deliberate
release. During an ordinary teaching pause,
**Save robot pose** captures the stable measured held position. **Resume gravity
mode** explicitly returns to hand guidance on the same CAN worker and lease,
without disabling/re-enabling motors. It starts the half-second transition from
fresh held feedback and renews the teaching interval. The worker rechecks the
held generation, owner, heartbeat, stable feedback and running motors; Stop or
Release cancels a queued resume. Collision and gravity checks run before any
resumed guidance command. Playback holds still require release and replanning;
existing plan continuation is unavailable in gravity mode.
The UI labels this **Pause & hold position**, separately from the double-click
**Release motors** action. Both are available in floating controls on every tab.
Pause reasons are reported separately from faults; releasing a normal pause
returns to Ready, while genuine faults remain recorded and are not auto-cleared.

## First use and physical limitations

The UI/API require an explicit motor-enable action before starting the powered
teaching transition. They do not require a physical-restraint acknowledgement. A
physical catch/support is protection against a fall when torque disappears;
starting from Home does not provide that protection after the arm moves away.
A gravity model alone does not prove support throughout the workspace or
certify torque sign/scale under load.
The numerical limits are conservative application bounds, not certified safe values.

With explicit authorization for attended hardware commissioning, retain evidence
of startup, gentle hand guidance, stationary capture, slow playback, measured
Home/Boxtop arrival and repeatability, operator Stop and deliberate Release.
Exercise interruption handling with support in place; do not reproduce a hard
bump on an unrestrained arm. Record why the earlier motor shutdown occurred from
drive fault/status/trace evidence if available. A report that motors switched
off alone cannot distinguish an application stop from a drive protection trip.

No manual qualification fields are required or consulted. Geometry compatibility,
finite load values, explicit enable, and existing runtime
fault handling remain enforced. The read-only `gravity.identity(config)` helper
records controller/model/configuration identity; a source change requires restart
to avoid mixing loaded code with newly written files. It does not certify hardware.

The normal server selects the built-in Wingman estimate automatically. The optional
`--gravity-profile` overrides load data, not execution permissions or safety checks.
Use the normal supported shutdown procedure before controller updates. Never restart
a powered arm merely to apply source changes. Neither startup nor tool selection
opens CAN or enables motors.
