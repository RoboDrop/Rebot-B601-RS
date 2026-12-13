# Wingman V4 · ONiLAB 100–1,000 µL

**Print [00 CHECK DONOR](MK3S/00_CHECK_DONOR.3mf) first.** It takes about 2 h 45 min in the reference slice. Leave the ONiLAB assembled. If it fails the fit check, stop before buying the drives or printing the shell.

[Buy list](BUY.md) · [Wiring](WIRING.md) · [Control and qualification](CONTROL.md) · [Editable assembly STEP](Wingman_ONiLAB_V4.step) · [Color model GLB](Wingman_ONiLAB_V4.glb) · [Measurements](measurements.csv)

![V4, horizontal, stored without a tip](assembly.png)

The complete mechanical prototype holds the intact [ONiLAB 7010101014](https://www.amazon.com/dp/B07HPJQD5H?th=1) below the Wingman. Two non-captive linear drives lie alongside it. The upper slide meters the piston. The lower slide independently presses the factory eject button. The printed parts stay outside the air and liquid path. The three front marks are optional paint fills.

**Why the handle stays intact.** The [Jubilee drive](https://github.com/zlite/Jubilee-drive/tree/c1dcc9846488e1d2ca3e23593f210ae45a7ee021) recommends a P1000, but [its disassembly photo](https://github.com/zlite/Jubilee-drive/blob/c1dcc9846488e1d2ca3e23593f210ae45a7ee021/assembly3.jpg) shows 10–100 µL. The reference does not establish that the larger piston fits its housing or can complete a 1,000 µL cycle with 13.5 mm of travel. Keep your ONiLAB’s original cone, seals, dial, barrel, spring, hook and ejector. No printed piston or barrel modification.

## Print order for the Original Prusa i3 MK3S

Open each 3MF as geometry in your slicer, retain the separate objects and supplied orientations, and verify 100% scale. Select the MK3S and 0.4 mm nozzle. Start at 0.20 mm layers. Use the material profile for your spool and sheet. For 01, 03, 04 and 05 use PETG, five perimeters, six top and bottom layers and 35% gyroid as starting values. Use PLA or PETG for gauges. Print the bore coupon again in the structural material if you change from PLA. Keep the full plates free of large skirts or rafts. The 225 mm parts leave 12.5 mm per end on a centered bed before brims.

| Plate | Contents, one of each listed object | Reference time · filament |
|---|---|---:|
| [00 · Check donor](MK3S/00_CHECK_DONOR.3mf) | A bore coupon, B cradle. No supports needed. | 2 h 45 · 9.5 m |
| [01 · Mount](MK3S/01_MOUNT.3mf) | 01 flange, 02 neck, 04 front and rear saddles, 05 front and rear caps. Support under the flange overhang from the bed. | 10 h · 36.3 m |
| [02 · Park check](MK3S/02_PARK_CHECK.3mf) | C rim, D nose blade, E tail blade. Flat, without supports. | 3 h 15 · 12.5 m |
| [03 · Chassis](MK3S/03_CHASSIS.3mf) | 03 deck, 06 and 07 hook stops, 11 electronics carrier. Inspect the carrier’s inside roof and horizontal passages for support. | 15 h 30 · 57.3 m |
| [04 · Drives](MK3S/04_DRIVES.3mf) | 08 drive cage, 09 plunger slide, 10 ejector slide. Support the cage’s large horizontal openings. Keep slide bores clean. | 8 h 15 · 28.2 m |
| [05 · Cover](MK3S/05_COVER.3mf) | 12 guard, opening up. Support around the nozzle aperture and window where needed. Inspect all posts. | 18 h 10 · 63.8 m |

These are unsliced files. A reference CuraEngine slice of the six plate geometries with the Prusa i3 Mk3/Mk3s definition, 0.2 mm layers, 0.4 nozzle, 45 mm/s nominal, five walls, 35% infill setting and supports enabled produced about 59 hours and 208 m total. These are rough estimates. [Slice checks](slicing.json) include measured extrusion bounds. No generated G-code is provided. Check each preview, bridges, unsupported islands, support access, layer adhesion and first layer in your own profile. The 14 [part STLs](parts/) duplicate the functional objects on the plates. Five [gauge STLs](checks/) are temporary. Print each once.

## 00 · Does the donor fit?

![The loose donor on B, finger hook down, eject button up](check_donor.png)

1. With the disposable tip removed and the dial set within its specified range at 1,000 µL, place the stationary handle in B's two V rests. As pictured, the fixed hook points down through the open base, the moving eject button faces up, and the free plunger just touches the end wall. Do not compress either button. The installed orientation is inverted relative to this bench check. The cradle only locates the handle for measurement. Keep it unloaded.
2. The two V centers sit **138 and 75 mm** from the free plunger face. Confirm both lands are stationary and clear of the dial and moving sleeve. The nominal axis is 34.2 mm above the underside of B. Check height at both stations. The short scale marks are at 5 mm, longer ones at 10 mm, with gaps at the supports. The three opposite-edge marks show the nominal eject face and the two sides of the fixed hook. Use calipers for final values.
3. Measure from the free plunger face toward the nozzle and fill in [measurements.csv](measurements.csv). Hold the instrument in your hand to measure strokes. Check a dry tip by holding the plunger depressed and pressing the eject button separately. Confirm actual release, including with the intended universal tips. A jam, coupled motion or body displacement requires revision.
4. On A, from the notched end, the bores check Ø4.20 rod seat, Ø8.16 LM4UU pocket, Ø4.20 M3 insert pilot, Ø5.70 M4 insert pilot and Ø5.20 screw pocket. Test each component in scrap first. Fit by reaming or changing pilots. Do not force bushings or scale an entire plate to fix one fit.

### Measurements and adjustment

The coordinates in [design.json](source/design.json) are starting assumptions. X increases from nozzle to rear, Y toward the beam and Z toward the table. Origin is the center of the Wingman metal tool mounting face. The nominal main axis is Y19 Z87 mm. Nominal bare length is 260 mm. Use the actual barrel as the reference when setting the V liners. The mock-up approximates the stationary grip by Ø25.4. Thin firm shims at each V contact take up differences. Adjust each station separately, keeping the axis parallel and preventing rotation. If a large or asymmetric handle forces the center off axis, change the saddle before clamping.

| Item | Nominal CAD | Check |
|---|---|---|
| Hook faces, from free plunger | 33 and 54 mm | With 8 mm stops, slot centers X38–54 and X69–83 allow the two faces to fall at setbacks of 49–65 and 28–42 mm respectively. Leave a small gap, then shim at both faces. |
| Eject face setback / transverse offset | 28 / 18 mm | M4 contact screw can adjust approximately 22–40 mm setback, subject to 5 mm thread engagement, locknut and stroke. Confirm the head stays centered and straight throughout. |
| Plunger / eject rest gaps | 1.5 / 1.5 mm | Set slide references from the measured faces. Verify the plunger is unloaded when parked. |
| Plunger clearance sweep | 25 mm including gap | Require measured blowout travel plus gap **under 24 mm** for a 1 mm prototype margin. |
| Eject clearance sweep | 16 mm including gap | Require measured release travel plus gap **under 15 mm** with the same margin. |

Clearance sweeps are geometric checks only. Establish independent limits with a dummy load before operating the donor. A changed button angle, grip station, plunger position, fit or contact projection requires repeating the checks. Mark both grip interfaces to detect any slip between strokes.

## 01 and 02 · Check pickup before printing the deck

- Install two M4 inserts in the foot of 01. Fit its Ø31.2 × 2.5 pilot and clearance for the index pin to the **loose, unpowered** metal part. Fit four M6×16 and 1 mm washers from the underside before the neck. Nominal screw projection 5 mm. Check the real stack including any compression. [TripleA limits insertion to 6.5 mm](https://triplea-robotics.com/wp-content/uploads/TripleA-robotics_WINGMAN_Brochure_Datasheet_WM1-P-.pdf#page=4). Do not assume a metal-joint tightening torque is suitable for a printed flange.
- Seat the narrow end of 02 against 01. Mount C’s crossbar to its wider end using the two M4×35 screws with extra 1 mm washers for the 3 mm rim. Fit D at the short end of C, E at the long end. Both blades point down toward the table. Tape the tabs temporarily. D's Ø8.4 hole takes a light 8 mm dowel. Project it 77 mm from D’s center toward the nozzle for the nominal donor, or use the measured length minus 183 mm. Add a paper sleeve to represent the collar. Use cardboard between the blades to represent the full box if checking the plywood edges.
- Fit the M8 module and route the real pigtail. Support the entire mock-up by hand with the arm off. Check both directions through the holder, including latch clearance, wood, plywood, cable bend and table. Do not force a snag. Aim for 10 mm free space where practical and record the measured minimum. The rim carries no working load. Remove C, D, E, the dowel and both temporary washers afterward.

The 225 × 96 × 73 mm case spans X −82 to +143 and Z49–122. Estimated total untipped length is 296 mm, equal to actual bare length plus 36 mm. Store empty with the tip removed. At pickup the long axis is parallel to the table and folded upper arm. The [static model](parking.json) gives azimuth 3.341° vs 3.342°, elevation −0.014°, 18.5 mm separation from the folded arm and a low point 26.1 mm above the base datum. At a beam edge 45 mm from center the [photo-based slab check](validation.json) gives 9, 4 and 0 mm at depths of 40, 45 and 50 mm below the mounting face. Zero includes interference. These checks exclude cables, exposed heads, electrical modules, deflection, the actual timber profile and motion. The base datum is not a survey of the table.

## 03 and 04 · Bench assembly

![Underside, deck and outer cover removed](mechanism.png)

1. Fit M3 inserts flush at the four saddle stations in the deck from below, both hook blocks from above, three cage pads, the four carrier pads and the seven guard posts. Use the M4 × 5 mm long insert at the ejector nose. Fit M3 studs so about 5 mm is engaged in the deck. Verify no projections beneath the neck.
2. Install and test the two perfboards separately per [WIRING](WIRING.md). Fit the carrier first with four recessed M3×8 button heads. The neck covers one of these heads. Fit strain relief and ensure nothing stands proud beneath the neck. Use M4×35 from the underside of the deck to attach it through 02 to 01. Remove the temporary gauge washers. Use M3×12 with washers through the slots into the two lightly tightened hook stops.
3. Bolt the two motors to 08 facing toward the rear, using four M2.5×8 screws per motor. Pass the driver through the four corresponding end-wall tunnels per motor before loading the rails. Check the 3 mm engagement. Route leads toward the open side. The **upper motor is P**, nearest the deck. The lower motor is E. Ream each rod socket for a free straight fit. Seat a pair of LM4UUs centrally in each slide, 2 mm in from each face. Secure their outer shells without contaminating the races. Tap the two radial Ø2.5 holes M3×0.5.
4. Dry-fit 10 on the lower pair first, then 09 above. The button pads face the nozzle and both slides reach across toward the pipette. Feed the non-captive screws from the nozzle side through their motors into the blind pockets, with the donor absent. Seat 10 mm into each slide. At the nominal reference the slide front faces are 108.5 and 93 mm in X, 51.5 and 36 mm past the motor mounting plane. Mark the screw-end flats at the radial locks, work off the mechanism and remove burrs. Keep altered ends out of the motor nut. Use an M3×4 flat-point set screw in each slide and prove axial retention and anti-rotation on the bench. Load Ø4 × 80 rods through the end wall and bearings. Keep them flush at the rear, with 2 mm beyond the motor plate. Retain the rod ends after checking free parallel travel.
5. Fit the M4×30 eject contact head toward the nozzle. Run a nut up to the front insert as a locknut. Set approximately 12.5 mm projection to the outer face of the head, then tune on the donor. The button head must bear on the eject button alone. Verify through both full strokes. Bond the slide magnets flush only after testing polarity, clearance and switching. Fix the sensors inside their wall slots with no projection into the slide path. Test with a dummy spring before installing the pipette.
6. Attach the loaded cage to the deck with three recessed M3×8 screws from above. Keep the lead loops out of the exposed screw ends. Slide the two 04 upper saddles against the deck on the studs. Fit the handle and 05 caps with washers and slim locking nuts. Shim the stationary surfaces gently and secure the finger hook between the adjustable stops. Keep the moving sleeve, display, dial and ejector free. Check actual rest gaps and travel by hand, including the casing opening. Do not rotate a lead screw with a powered motor.

![Drive side with back wall sectioned. Teal meters the plunger. Orange drives the ejector.](drives.png)

## 05 · Close only after dry testing

Fit the removable guard with seven M3×8 from above. Check the cover cannot press on the wiring, board screws or sensor leads. Check both slides for freedom over the whole measured range and repeat the load, temperature and fit checks with the cover on. Keep the tip down during liquid handling. Do not put a filled or tipped instrument in the dock.

**Eject with the piston down.** Hold the established blowout position, withdraw, move over waste, operate only the orange slide, confirm the tip is gone, then explicitly release the plunger. The ejector's home signal cannot verify tip loss. Block release on a jam or uncertainty. A gap, stall, power loss or flex can allow return and contamination despite the two drives. See [control design and test plan](CONTROL.md). Only 100–1,000 µL is within the manual donor's nominal range. All robotic settings require measurement, including rapid changes of speed. Treat 10 µL as experimental.

## Verification and scope

The assembly is a **bench prototype**. The CAD check reimported all 14 STEP parts and the assembly, compared the flange to the 8412 tool part and screened 1,683 independent slide combinations at 0.5 mm spacing, including full plunger hold through ejection. There were no modeled intersections over 0.002 mm³. Reference surfaces include estimates. These results do not establish physical performance, strength, dynamic clearance, electrical fit or accuracy. A printed pilot and flange can creep. Do not suspend an untested assembly from the arm. Determine the actual mass, center of mass, tip coordinates and complete motion envelope, and independently qualify retention and loads before any powered arm use.

The package includes offline timing code, interface requirements and wiring. No motor firmware, controller deployment, automatic tip detector, autonomous exchange interlock or live robot commands are included. Existing Motion Studio paths and payloads are unchanged. Do not run old motions with this load.

For a rebuild, use the separate CAD environment with [pinned packages](source/requirements.txt) and a powered-off arm. From this folder run `python source/build.py`, `python source/plates.py`, `python source/validate.py`, `python source/model3d.py` and `python source/preview.py`. The optional `python source/parking.py` requires the original repository layout, measured profiles and robot meshes. The 8412 comparison is skipped outside the checkout. Slice estimates apply only to the supplied files. The tool-side STEP and its licensing stay in the existing local supplier archive.
