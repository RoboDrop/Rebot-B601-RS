# Wingman P1000 V3 · independent ejector

![Two-drive housing on the printable Wingman adapter](compact.png)

[Assembly STEP](compact.step) · [Shopping list](BUY.md) · [Wiring](WIRING.md) · [Mechanism](inside.png) · [CAD results](validation.json)

**Order one [ONiLAB 7010101014, 100–1,000 µL](https://www.amazon.com/dp/B07HPJQD5H) first.** This is a fit prototype. Its geometry is based on an estimated cartridge envelope. The product listing gives no usable mechanical drawing. The design needs a real unit with an independently moving side button. Check by hand that the ejector operates while the plunger stays depressed before printing the case or buying the drives.

The motors lie alongside the handle. This keeps the housing short while leaving the pipette's own cone and ejector in service. Both slides move toward the nozzle to press their controls. There is no linkage between the two. The graphic uses teal for the plunger slide and orange for the eject slide. The tip collar shown in teal is part of the purchased pipette.

![Separate slides, buttons and linear motors with the housing removed](inside.png)

## Preventing a return stroke before tip disposal

The shared actuator in V2 required a plunger return before ejection. That could draw residual liquid or aerosols upward. V3 removes that commanded return. It cannot guarantee freedom from contamination. Use suitable filter tips where appropriate, keep liquid away from the barrel and check the instrument after any suspected ingress. See the [Gilson guide on aerosol protection](https://www.gilson.com/pub/media/docs/2021_Guide_to_Pipetting_merge_LT800550_G.pdf#page=32).

| Explicit operation | Plunger motor | Eject motor | Condition for the next step |
|---|---|---|---|
| Finish dispensing and request `blow_out(hold=True)` | Press and maintain the characterized position | Parked | Plunger stays down under load |
| Withdraw and position over waste | Hold without a return stroke | Parked | Clear of liquid and rack, over waste |
| `eject_tip` | Maintain the same position | Press only the side button, then retreat | Eject slide back at its verified reference |
| Confirm tip absent | Remain held | Parked | Operator observation or independent evidence of actual tip loss |
| Separate `release_blowout` | Controlled return | Parked | Empty, released and clear before a tool swap |

Never infer tip loss from an ejector home signal. A retained tip, jam, lost reply, reset or uncertain state must block automatic plunger release, cycle replay and the next pickup. A loss of power can allow spring backdrive. This prototype has no passive lock or independent tip sensor. Verify actual held position throughout ejection with an indicator under load, including both motor currents and supply transients. Supervise initial trials on a fixture. Do not rely on this design for unattended protection.

The proposed API can keep separate aspiration and dispense rates, a gentle or sharp onset, rate changes within a stroke, repeat mixing and indexed aliquots. Use a local controller with measured spring-return speed and acceleration limits. Require fresh command IDs, leases, timing checks, separate blowout and release, and no automatic retry of ambiguous doses. The package contains CAD and control requirements. There is no firmware, robot motion or autonomous tip detection.

## Fit first on the MK3S

All plates are 1:1 geometry in mm without slicer settings. Inspect with the MK3S profile, 0.4 mm nozzle and 0.20 mm layers. PLA works for gauges. PETG, 5 perimeters, 6 solid top/bottom layers and 35% gyroid are starting points for functional parts. Support the neck, rounded shell undersides, fastener bosses, slider bridges and horizontal bores as needed. Keep seats and bores free of scars. A brim helps the long shells. Individual STLs are bed-oriented, STEP parts remain in assembly coordinates.

1. **[01 Fit](01_fit_MK3S.3mf)** includes the actual adapter, an open handle cradle and a small bore coupon. Start with the free button touching the end wall of the cradle. Place the stationary hook up and the eject button down. The side scale is marked every 5 mm from the free button with longer marks at 10 mm. The short step under the button should sit 1.5 mm behind its free face. Confirm that neither button is pressed by the gauge. Measure both strokes, the fully seated tip, the moving collar, shaft shoulder and insertion and removal forces. From the notched end the bore coupon tests Ø8.14 bearing seat, Ø4.16 rod, Ø4.2 M3 insert and Ø5.7 M4 insert. Check the heat-set manufacturer's dimensions.
2. **[01b Parking outline](01b_park_MK3S.3mf)** bolts to 01 with the same M4×25 screws as the body. Assemble the flange on the loose metal tool plate first. Put the gauge neck against the flange, long end toward the motors, short end toward the nozzle. Its flat rectangle traces the full upper footprint, including conservative square corners. Tape on a light 76 mm deep cardboard dummy beneath it and a 72 mm nozzle extension at Y +18, 38 mm below the top surface. Include the actual M8 module and cable bend. Support by hand and check the entire insertion and withdrawal in the unpowered holder. The gauge carries no working load.
3. **[02 Upper](02_upper_MK3S.3mf)** and **[03 Lower](03_lower_MK3S.3mf)** print individually. Correct [the input estimates](compact.json) and local contours before printing if the sample differs. The optional three paint-filled grooves mark the nozzle end.
4. **[04 Drive](04_drive_MK3S.3mf)** includes two frames and two distinct slides. Ream holes to the measured fit and trial assemble each drive outside the case. Test both slides for free motion and positive retention under reversing load. Test the complete stroke on a dummy load first.

### Geometry that needs confirmation

| Reference from the free plunger face | First model |
|---|---:|
| Unloaded length without tip | 260 mm |
| Fixed barrel stations and diameters | 132 mm at Ø26, 94 mm at Ø30 |
| Radial shim room | 0.8 mm |
| Stationary hook rear face | 35 mm |
| Eject button setback and offset from centerline | 37 mm and 22 mm |
| Clearance before each press | 1.5 mm |
| Nominal slide sweeps, including gap | 26 mm plunger and 14 mm ejector |

The sweep values describe space reservations only. Do not use them as commands. The hook, grip shape, dial, collar stroke and side-button contact angle are approximate. Verify that the moving collar clears the front aperture for its full stroke and that the ejector carries no load from the grip supports. The real button travel through blowout and ejection must fit inside the reserved travel with margin. If the hook or handle can shift, revise the grip before loading it. Keep the dial fixed against accidental rotation.

## Placement and clearance

X points from the nozzle toward the drives, Y toward the wooden beam and Z toward the table. The origin is the center of the tool-side mounting face, 6 mm beyond the coupling plane. The 224 × 94 × 76 mm housing spans X −63 to +161. The estimated bare cone ends at (−135, 18, 84), giving 296 mm overall. Its actual length is the measured bare pipette length plus 36 mm. Measure additional seated tip projection separately. Pick up and store empty and tip-free, horizontal and parallel to the folded arm. Rotate tip-down for use.

- [Recorded-pose check](parking.json) with −8.64° clocking gives 3.341° stored azimuth and 3.342° folded-arm azimuth. The assembly slopes −0.014° in this model. Static folded-arm separation is 23.5 mm. Lowest point is 26.0 mm above the robot base datum. The assembly extends 128 mm below the coupling. At 135–155 mm above the table that leaves about 7–27 mm.
- The [beam screen](validation.json) uses a long slab at 4.526° relative to the coupling and the actual shell and adapter solids. With its near edge 45 mm from center, depths of 40, 45 and 50 mm below the mounting plane give **6, 1 and 0 mm** of separation respectively. Zero includes interference. The 40 mm depth and 45 mm edge are photo estimates. Check the ends, plywood supports, harness and opening through the full slot. Stop at resistance. Tight clearances require revision before use.
- No powered motion was tested. Check mounting strength, lever access, payload, balance, flex and the complete swept path separately. The static figures do not cover fastener heads, electronics modules, cables, the mounted disposable tip or movement. Do not run an existing bare-tool or INTEGRA sequence with this load.

## Assembly and qualification

1. Install inserts in 01, 02, 04 and 06 off the robot. Verify projection of the M6 screws on the loose 8412 plate, locate the pilot and index correctly, then fasten the upper shell through its two inside M4 counterbores. See [parts](BUY.md).
2. Bolt the motors to 04 and 06 using the through access channels. Seat the bearings in slides 05 and 07. Feed rods through the frame, bearings and opposite end. Capture the translating screws in the blind slide pockets and secure the radial set screws. Confirm the leads engage throughout the sweep without bottoming. Position the magnet and sensor pairs after polarity and repeatability checks.
3. Bolt 04 and 05 into the upper shell. Mount 06 and 07 in the lower shell. Check the 1.5 mm gaps with the controls free. Shim the fixed grip at both saddles and seat the stationary finger hook. Route and restrain wiring outside every moving path. Verify board height, capacitors and connectors before fitting the seven closure screws. [Wiring](WIRING.md) specifies an independent 24 V supply and RS-485 through the existing modules. Cold exchange only.
4. Measure each axis on a load fixture. Compare actual displacement against commanded travel while reversing, under sustained spring force and during ejection. Verify no positive return of the plunger during disposal to the limit of the measurement. Test stuck tips and interrupted ejection with the arm off. If a real tip stays on, keep release inhibited and recover manually.
5. Dial to 1,000 µL and characterize the first stop and blowout. For variable volume the actuator meters partial travel with the dial fixed. The maker's manual adjustment range is 100–1,000 µL. Every robotic volume needs calibration. Characterize water delivery by mass at 1,000, 500 and 100 µL, then test 50, 20 and 10 µL separately with a suitable calibrated balance and evaporation control. Compare individual bias and scatter over at least ten repetitions per condition, direction, speed and tip lot. The smallest usable volume is unknown. A 2 mm lead and 200 full steps/rev give 0.01 mm per full step. That figure describes screw motion only.

## Rebuild

Use an isolated Python 3.12 environment with [requirements.txt](requirements.txt). Keep the arm powered off. From this directory run `python compact.py`, `python plates.py`, `python check.py` and `python preview.py`. The check compares every 0.5 mm combination of both axes, re-imports STEP files and checks closed print meshes. It omits internal donor linkage, tolerance, loads and wiring. The optional 8412 intersection uses the local supplier file and is null outside this checkout. Run `python parking.py` only in the repository containing the URDF, meshes and saved poses. No script communicates with hardware.
