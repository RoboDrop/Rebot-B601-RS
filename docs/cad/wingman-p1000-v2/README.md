# Wingman P1000 compact · V2

![Compact parked tool with a charcoal lower shell and teal ejector](compact.png)

[Open the assembly](compact.step) · [Buy list](BUY.md) · [Wiring](WIRING.md) · [First fit plate](01_fit_MK3S.3mf) · [Mechanism](inside.png)

**Build status** — This is a fit prototype. Get the 130 mm mini first and check it with the first plate. The actual donor shoulders, button stroke, cone, tip engagement, drive force and assembled electronics have not been measured. No accuracy range has been established, and no device firmware or robot integration is included.

| Quantity | Earlier design | Compact V2 |
|---|---:|---:|
| Overall length, untipped | 389.5 mm | 251 mm |
| Lowest part below coupling | 126 mm | 108 mm |
| Single-channel motors and drivers | 2 + 2 | 1 + 1 |
| Functional printed parts | 10 | 7 |
| Core parts, USD | $213.11 | $95.41 |
| Budget with existing power and leads | $243–278 | about $120–145 |

The shell doubles as the chassis. The 222 × 58 × 60 mm body hides the motor, guides and ejector. Its rounded ends, recessed seam and underside fasteners leave a continuous upper surface. The overall width at the mounting disk is 68 mm. The three teal marks are optional paint in the molded recesses. Use two filament colors or print the whole tool in one color with no impact on fit.

## Placement

In the assembly STEP, X increases toward the motor, Y points toward the beam and Z points down. The origin is centered on the tool-side mounting face, 6 mm beyond the coupling plane. The pipette extends from X −130 to +121. The nozzle is at (−130, 0, 72) before the mounting rotation. Measure the seated tip projection and add it toward negative X for the working position. Pick up horizontally without a disposable tip. Turn tip-down for use. Avoid returning a loaded pipette to horizontal.

- The coupling is clocked −8.64°. The [saved-pose check](parking.json) puts the stored axis at 3.341° horizontal azimuth versus 3.342° for the folded upper arm. The stored axis slopes −0.014° in the model. Projecting the parked assembly and folded arm onto the same horizontal normal gives a 35.8 mm gap. The modeled low point sits 46.2 mm above the base datum.
- The photo suggests a beam about 40 mm deep with its near edge about 45 mm from the tool center. A long slab aligned with the body at Y=45 leaves 11 mm to the disk, 16 mm to the body. At Y=35 those gaps shrink to 1 and 6 mm. The main shell starts 42 mm below the mounting face, so do not depend on sliding under the beam. A 135–155 mm coupling height above a level tabletop would leave roughly 27–47 mm below the tool.
- These are static estimates. No physical survey, slot traversal, swept path, cable, electrical module or plywood cheek is included. Make a cardboard envelope matching the body and neck. On the unpowered, supported fixture, check the whole pickup path by hand with the actual module and pigtail. Check the wooden ends, screw heads and harness. Leave space for drift and sag. Aim for 10 mm to other obstacles throughout. Stop at any resistance.
- The [mechanism check](validation.json) found no interference above 0.002 mm³ in 61 nominal carriage positions at 0.5 mm spacing. The flange has zero calculated overlap with the local 8412 STEP. Checking closed meshes and solid volumes does not establish sliding fit, alignment, fastening strength, latch compatibility or safe dynamic clearance. Weigh the assembled load and check its center of mass, inertia, tip location, cable and swept envelope before planning motion. Do not reuse an existing INTEGRA payload or move sequence.

## Print in stages

Use the MK3S profile in PrusaSlicer. The 3MFs contain geometry only, with 1 mm units and no printer commands. Individual STL files are oriented for the bed and STEP parts use assembly coordinates. Check orientations and support in the slicer. PETG, 0.4 mm nozzle, 0.20 mm layers, 5 walls and 35% gyroid are starting points. Use solid material at fasteners. Keep support scars off mating surfaces and chase bores after printing. The tall neck and unsupported areas of the upper shell need support in the supplied orientation. A brim can help the long shell and narrow fork. Inspect overhangs on 04–07.

1. **[Fit plate](01_fit_MK3S.3mf)** — Three objects. Check the flange pilot (Ø31.2, 2.5 deep) and Ø6.4 indexing pocket against the existing metal plate. Seat it without force. The other two objects are disposable gauges. Lay the mini in the open cradle with its free button just touching the end wall. The assumed Ø20 fixed barrel spans 32–75 mm from that face. The groove near the nose marks the assumed seated rim 118 mm away. The one-, two- and three-notch holes are Ø8.4, 8.8 and 9.2. Use them on the bare cone to check sliding clearance. Separately verify the seated tip has a continuous shoulder that the Ø12.2 collar can push without scraping the cone. Test the exact tips and rack. Do not force a tip through a gauge.
2. **Adjust geometry first.** [compact.json](compact.json) gives the starting barrel, cone and tip estimates. Measure with calipers. The donor in the STEP is an envelope. Its assumed nose-to-shoulder transition is at X −109, button diameter 12 and shaft diameter 6. Update those contours in [compact.py](compact.py) if different. The two 8 mm saddle stations have 0.7 mm radial shim room. Check that the fixed shoulders take axial force in both directions. Do not clamp a moving surface. Verify button travel through blowout fits the 18 mm mechanical allowance. Recheck all clearances after changes.
3. **[Shell plate](02_shell_MK3S.3mf)** — Upper and lower halves. Split the job by object for two colors. Check the through holes, inserts, shoulder fit and cable bend before building the drive. The upper neck contains two counterbores accessible from inside.
4. **[Drive plate](03_drive_MK3S.3mf)** — Carrier, slide, rocker and fork. Ream to a clean slip fit on the moving rods and pivot. Check that the fork stays square under load and returns without catching. The short bearing in 05 and long printed lever in 07 are the main places to check for rocking or flex.

## Bench assembly

![Slide, rocker and fork with the shells removed](inside.png)

1. Fit inserts into 01 and 02 off the robot. Bolt 01 to the loose Wingman plate first. Fit 02 using the two M4 screws through its inner recesses before installing electronics. Verify head clearance, pilot seating, insert grip and projection. See the [hardware table](BUY.md).
2. Fit the motor to 04 from the front. Fix both polished rods in the carrier, keeping the slide ends free. Fit 05 over both rods, insert the translating screw to the bottom of its pocket and secure it via the tapped radial hole. The offset finger points toward the lower case on the +Y side. Bond the magnet flush on the −Y side after checking polarity. Check free travel on the bench, with no donor installed.
3. Seat 07 in 03. Guide the spring pin from the motor end through the clearance in the carrier support. Capture the spring between the fixed front lug and moving fork tab. Pin both fixed lugs and secure the pin against migration. Fit the two M2 washer keepers loosely enough for free movement. Add rocker 06 at X=19 with its long input pad toward +Y. Make sure its pivot cannot loosen or clamp the rocker. The orange cylinder in the cutaway represents the spring envelope.
4. Install the motor carrier between its locating ribs and lay the stationary donor in the shimmed seats. Check the shaft, collar, button and both return springs with the lid loosely fitted. Verify slide grip, driver heat, switch repeatability, ejection force and tip clearance separately. Restrain electronics, insulate terminals and secure strain relief before closing the eight lower screws. The green STEP blocks reserve space only. Check actual terminals, capacitors and cables. [Electrical design](WIRING.md) uses a dedicated 24 V feed and RS-485 through the existing modules. Isolate and discharge every circuit before changing tools.
5. First exercise the mechanism on a fixture with a dummy spring and measurable load. Work by hand before any powered bench trials. Do not attach the prototype to a moving robot until the mount, load, wiring, thermal behavior, force capability and full path have been qualified.

## One motor, two functions

Carriage displacement u is in mm toward the motor from neutral. The following numbers describe geometric design space only. Measure the actual limits, margins and forces on a fixture. Never home by driving to a hard stop.

| Mode | Nominal CAD geometry | Function |
|---|---|---|
| Rest | u = 0 | 2 mm clearance on each side before contact |
| Meter and blow out | −20 ≤ u ≤ −2 | Pushes the plunger by up to 18 mm. Follow its spring on return. Stop the normal return at the measured free button position. |
| Eject | +2 < u ≤ +10 | The slide clears the button, then rotates 06 to push 07 forward by up to 8 mm. The 2 mm initial rim gap leaves 6 mm of nominal tip displacement. |
| Reset after ejection | Return to neutral | The fork spring returns the rocker. Verify physical return and tip absence separately. |

The arms have equal nominal 13 mm radii. Expect approximately equal input and output travel, with no force multiplication. Measure breakaway and return force with several seated tips. Check motor thrust at operating speed, including spring and friction, and check screw retention and flex. A holding torque figure does not establish available thrust during a fast stroke.

**API design.** The motion profiles and command semantics in the earlier design still apply to metering. Use a fixed first-stop reference and a measured displacement map. Release toward the free button for aspiration and press toward the first stop for dispense. Limit return speed so the plunger follows. Use separate bounded curves for aspiration and dispense, quick reversals for mix and a slow onset followed by a burst for a changing rate. Account for air and reserve in every batch. Hold blowout only on an explicit request. Never enter the eject region from a mix, pause, error or ordinary return. Allow a separate eject command only when empty, released from blowout and over waste. A single Hall switch cannot establish the direction to home after unknown motion. Require manual recovery when position is uncertain. Preserve lease, deadline, deduplication, unknown result and no-replay behavior from the proposal. This is a design for a future controller.

**Volume limits.** The mini is fixed at 1,000 µL. All smaller volumes depend on experimentally characterized partial travel. A 2 mm lead and 200 full steps per revolution give 0.01 mm per full step. If the measured first stop were 12 mm from contact, 10 µL would span only 0.12 mm under a linear assumption. At that scale 0.05 mm of flex or backlash would represent about 4 µL. Microstepping cannot guarantee delivered volume. Start with the manual 1,000 µL baseline. Check motorized water delivery individually at 1,000, 500 and 100 µL, then 50, 20 and 10 µL. Use at least 10 repeats at each point with a suitable calibrated balance, temperature correction and evaporation control. Compare bias and scatter for slow and fast profiles and fresh tips. Only advertise ranges that pass your acceptance criteria.

## Rebuild offline

Use an isolated Python 3.12 environment with [requirements.txt](requirements.txt). Keep the arm off during CAD work. Run these commands from this directory.

```sh
python compact.py
python plates.py
python check.py
python preview.py
```

[parking.py](parking.py) additionally needs the repository's URDF, meshes and recorded poses. The 8412 intersection in check.py runs when the supplier STEP is present in the project. A standalone rerun reports null for that step. [validation.json](validation.json) and [parking.json](parking.json) record the original repository run. Neither script connects to hardware.
