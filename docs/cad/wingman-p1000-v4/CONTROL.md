# Control design and qualification

This package includes an offline [timing model](control/flow.py), [tests](control/test_flow.py) and an interface design based on the supplied api_proposal.py. There is no motor firmware, transport or physical test result. Everything starts inhibited. Control belongs to a dedicated tool controller, with no added work in the robot CAN thread.

## Metering

Keep the instrument dial fixed at 1,000 µL. With a dial indicator, mark the free plunger, the first stop, and the end of the usable blowout range **under load**. Positive carriage displacement presses the button. Use separate coordinates for clearance, first contact, first stop, held blowout, and the independent eject actuator. The CAD sweep lengths are not commands. At this stage every action involving a held blowout must maintain it until a separate verified release. Do not find the limits by driving the motors into the donor. A calibrated command inside that travel replaces turning the dial.

- Move to the first stop before the pickup stroke at a known location. That preparation can expel air. Make it an explicit operation at an arm boundary. Releasing a controlled portion of travel draws liquid in. Pressing back toward the first stop dispenses it. Partial strokes keep the piston engaged against its spring. Preserve explicit air gaps and any reverse reserve in the capacity check. Reserve is included in the 1,000 µL maximum.
- The first-stop position is a measured transfer datum. A second push beyond it is a separate blowout. If requested, hold there until explicit release after withdrawal. A purge is also explicit. For repeat mixing keep the slide in contact through each reversal. A fast return that outruns the donor spring loses control of the piston. Determine a separate return-speed limit.
- Disposal is a distinct command. After blowout, hold the plunger at its established depressed position. Withdraw and move over waste. With the plunger motor still holding, extend and retract only the separate ejector. Retain the plunger hold until actual tip loss is independently confirmed. Require explicit release_blowout afterward. A jam, ambiguous reply, failed reference or retained tip leaves release inhibited. A home switch reports only the slide position. A power failure may still permit spring return. Exclude automatic release or replay after reconnect. Automatic pickup uses a fixed rack and a controlled, qualified axial seating force supplied by the arm. No automatic arm motion is implemented here.

## Sizing and low-volume limit

The [specified drive](https://files.omc-stepperonline.com/11N13S0754AA4-100RS_Full_Datasheet.pdf) advances 2 mm per revolution and 0.01 mm per full step. Sixteen microsteps give 1,600 requested pulses/mm. For measured working stroke S mm, a linear first estimate is 1000/S µL per mm. At an **illustrative** S = 16 mm, 10 µL spans 0.16 mm or just 16 full steps. Losing 0.05 mm to compliance or free play could then cost about 3.1 µL. The 1/16-step command increment is not an accuracy claim. Fit a monotonic volume-versus-position curve from measured data and check hysteresis for each direction, tip lot and rate. A partial stroke of a 1,000 µL setting can have a different air cushion from a manually selected volume.

At 300 rpm the screw moves 10 mm/s. With S = 16 that would correspond to 625 µL/s before ramps. Use **T = F × lead / (2π × efficiency)** to screen thrust. For example, 20 N and an assumed 25% screw efficiency need 0.0255 N·m at operating speed, about 42% of the 0.06 N·m static rating. The motor listing supplies no running thrust curve. Treat both the 20 N load and the efficiency as examples. Measure loaded force over travel, spring return, ejection peaks, lost steps, warming and rail flex. Qualify at least 1.5× measured peaks against a separate fixture before installing the donor at that speed. Do not overload the donor itself. If thrust falls short, reduce acceleration or redesign the transmission. Do not increase current beyond rating.

## Human-like flow

The model joins bounded segments of instantaneous rate with a fifth-order smoothstep. Acceleration starts and ends at zero at each join. Stroke duration is calculated from the area under the curve. The output is a trajectory for the **actuator**. It cannot predict exactly when liquid exits a tip.

| Profile | Behavior |
|---|---|
| gentle | Longer acceleration and braking, suited to characterizing the mechanism |
| snap | Short onset and firm finish for rapid repeat mixing |
| rush | Starts at a quarter-rate plateau, then rises to the requested peak within the same stroke |

Use different profiles in the two directions. Precompute position crossings or use a bounded timer/PIO interpolator on the Pico. Reject requests exceeding the measured volume, acceleration, pulse, force and speed bounds. The offline model accepts a requested peak. The host must declare that meaning because the proposal's requested rate could also be interpreted as a mean. Return the resolved profile, peak, duration and effective mean. Do not change the meaning silently. A live joystick-like rate command would need online replanning from current position and rate, remaining-volume braking distance and fault tests. Keep that extension disabled for the first bench build.

## API handoff

| Host operation | Proposed device behavior |
|---|---|
| connect, capabilities, clock, claim/renew | Identify the exact board, boot, calibration, qualified volume/rate ranges and current tip epoch. Require a valid lease. Use monotonic device time. Advertise no liquid verification or pressure sensor. |
| initialize | Explicit bounded, unloaded homing at a known location. Check the Hall edge from a consistent direction. Validate two edges and hysteresis on the fixture. A missing edge, implausible travel or unknown starting side of a magnet requires manual inspection. Never continue to a hard stop. |
| prepare → ready → start | Lock immutable method and named steps. Check every occupancy, current, travel, timing, lease and journal constraint. Validate again on start. Reject late starts. No motor movement at prepare. Enable concurrent arm motion only after measuring clock error, worst-case jitter and stop latency. |
| aspirate, dispense, mix, wait, purge, blow_out, release_blowout | Use the measured map and explicit spatial boundaries. Wait locally. A held blowout persists until deliberate release or a reported fault. |
| plan_batch, aspirate_batch, dispense_aliquot | Include air and reserve in the volume ledger. Each index has at most one attempt, bound to device, batch, method and tip. Stop a batch on partial or uncertain delivery. |
| events, get_command, get_snapshot | Report accepted, started, partial, complete or unknown. Deduplicate request IDs before motion. Acknowledgment, estimated displacement and observed liquid are distinct. A missing record after power loss means unknown. |
| pause, resume, stop | Pause only at completed strokes or cycles. Explicit resume uses a fresh guard and single-use token. A bounded stop interrupts, discards future work and preserves uncertainty. Lease loss, link loss, local abort and reset inhibit replay. |
| eject_tip, note_tip_change, prepare_for_swap | Invalidate the old tip epoch. Require fresh evidence for pickup and ejection. Empty and tip-free before parking. A park receipt alone establishes neither latch nor isolation. |

## Bench acceptance sheet

1. **Mechanical baseline.** Confirm a clean, intact donor. Check leakage and free travel, pickup and ejection by hand following the ONiLAB instructions supplied with your unit. Record button position and force at rest, first stop, blowout, eject and release. Record tip projection and pickup/eject force for the exact rack. Confirm the captive grip cannot move axially or rotate in either direction. Inspect witness lines after cycling.
2. **Dry actuator tests.** First use a separate spring and load cell. Check motor current, polarity, free travel and retention, including power loss, rebound and repeated homing. Measure travel with an indicator, including the loaded plunger, not just the screw. Check both Hall sensors independently with motors on. Do not connect to the robot for these tests.
3. **Water-only screen.** Begin with the intact donor manually at 1,000, 500 and 100 µL. Then test the motorized donor at the same points with one qualified tip family and fixed dial. Run at least 10 repeats per point. Use a suitable calibrated balance and evaporation control. Use water temperature and the appropriate mass-to-volume conversion for your conditions. Record mean, bias, sample SD, CV and individual failures. Repeat with a new tip and the faster profile. This is an engineering screen, not an ISO certificate.
4. **Experimental region.** Check 50, 20 and 10 µL separately. A 10 µL water dispense is about 10 mg. A balance displaying only whole milligrams is too coarse for small errors at this level. Use resolution appropriate to the desired error, preferably 0.01 mg for the 10 µL screen. Pooling doses can estimate a mean but hides single-dose variability. Report the smallest volume meeting your bias and repeatability criteria. If individual tiny dispenses fail, use a smaller-range tool for that work.
5. **Failure tests.** Test deliberate lost replies, duplicate commands, loss of control during a simulated stroke, missed deadlines, wrong tip epoch, power interruption, jam and interrupted ejection. Never infer successful delivery from motor completion or retry an uncertain dose. Record the physical device identity, tip, command, timing and method with each result.
6. **Before arm use.** Weigh the actual assembled tool, determine COM and inertia and measure the real tip position and deflection. Model the complete swept envelope, including contacts, cable, wood, installed tools, tip racks and waste. Check loaded gravity and dynamics separately. Do not assume that pickup force can be safely generated with the existing prototype adapter. Keep existing robot and tool safety checks independent.

## Rehearsing disposal offline

[disposal.py](control/disposal.py) models one disposal after a confirmed dispense. Every transition requires the current epoch and an independently verified plunger hold. Starting ejection invalidates the old tip epoch. The next two checks are distinct, first the ejector return, then actual tip absence. An explicit release follows. The present mechanics have slide references only, so a bench operator must supply the independent observations. A communications timeout, power interruption, unconfirmed hold or jam needs an inspection. Recreating the state machine cannot clear that uncertainty.

Run `python -m unittest discover -s control` from the package root with the arm off. Tests cover flow integration, acceleration and capacity bounds, failed disposal, stale observations, replay and early release. They cannot verify the instrument itself.
