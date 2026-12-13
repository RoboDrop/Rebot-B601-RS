# Wingman V5.2 · ONiLAB 7010101014

**Start with the [03 receiver STL](parts/03_receiver.stl) for a hand fit, or [plate 01](MK3S/01_receiver.3mf) for the receiver, ram and ejector finger together.** Print thread opening up at 100% scale. The [receiver alone](evidence/receiver-alone.json) takes about 4 h 33 min and 12.8 m of PETG using the plate 01 settings. Count it once if splitting that plate. The 13.5 mm ring and approximately 13.5 mm spring have 0.30 mm nominal clearance per side in the revised 14.10 mm opening. The shoulder-to-ram distance remains 83 mm. Printed fit and spring return still need a dry bench check.

**Only the 03 receiver print changed from V5.1.** The two other plates and six other part STLs are unchanged. If upgrading from the original V5, use the revised 06 finger as well. The extended seat keeps the motors and Wingman mount in place. Defer hardware purchases and any screw machining until the donor interfaces and spring support are confirmed. Keep all donor parts intact.

[Interactive assembly](Explorer.html) · [Assembled STEP](Wingman_V5.step) · [GLB](Wingman_V5.glb) · [Print plates](MK3S/) · [Part STLs and STEP files](parts/) · [Parameters](source/design.json)

![V5 modeled horizontally, with the untipped donor clearance envelope](assembly.png)

|Design item|Result|
|---|---|
|Layout|Direct four-bolt Wingman mount, horizontal at pickup. Seven permanent prints, two identical independently driven linear screws, one soldered perfboard.|
|Size|179 × 78 × 70 mm case including spine. Space reserved for a 303 mm overall untipped length. Depth below mounting face 121 mm.|
|Additional cost|About **$159** with donor, Wingman hardware, leads, current-limited supply and tools already available. [Order checklist](Order.html) · [Parts and prices](BUY.md)|
|Weight|About **891 g** including removable metal plate and M8 module. Estimated center 55.7 mm below the face. [Mass assumptions](evidence/mass.json)|
|Clearance|31.5 mm modeled separation from folded Home. Timber and plug clearance pending physical check. [Geometry and measurements](INTERFACES.md)|
|Printing|About **28 h 34 min**, 94.6 m PETG at the reference settings. No disposable fixtures.|
|Electronics|Dedicated 12 V, RS-485 and two magnetic references. [Diagram](wiring.png) and [net list](WIRING.md)|
|Qualification|[API coverage, calibration and independent ejection](CONTROL.md). Offline calculations only. No motor firmware or arm commands.|

## 1 · Check the interfaces

[Jubilee-drive](https://github.com/zlite/Jubilee-drive) provides a viable threaded lower and adjacent ejector guide. Photo 2 shows 100–1000 µL and photo 3 shows 10–100 µL. Neither verifies that every component is interchangeable. The first 12.3 mm of the STL is a helical socket. Its plain bore farther back would be misleading as a thread diameter. The new design keeps the lower precision parts and factory tip cone. A centered, spring-following ram replaces the cut-tube connector. The second motor pushes and returns the factory sleeve through a removable printed finger in place of the long donor eject button.

![C is measured to the end of the intact white tube. D1 and D2 are separate diameters.](check-C.png)

1. **Check passage first, off the arm and without the motors.** Inspect the printed thread for loose material before bringing the donor near it. Support the parts in line. With the white end leading, offer the intact assembly to the threaded opening. The spring and black ring should pass freely before the male thread reaches the socket. Stop at any resistance. Never twist a coil through the threads, squeeze the spring or cut the tube. The [measurement record](measurements.csv) and [fit notes](INTERFACES.md) distinguish reported dimensions from assumptions.
2. **Check seating and return.** Engage the barrel by hand. The flat shoulder should meet the receiver without rocking, skipping, binding or bottoming early. Reject a loose fit. Confirm all spring seats remain captive with the original handle removed. If a seat is missing, keep the assembly unloaded until a matching retainer is designed. Otherwise check for repeatable gentle return to the same free position. The ram relies on the donor springs.
3. **Check the finger independently.** The [finger drawing](measure-ejector.png) shows a 3.5 × 1.5 mm opening starting 5 mm from the end. Its web thickness and placement relative to the shoulder are provisional. Try the sleeve hook in the loose 06 first. Slide 06 through 03 and confirm capture and return without preloading the sleeve. Verify dry tip release with the ram held still. Keep the original rod, handle, dial and button for restoration.

## 2 · Print settings and plates

Original Prusa i3 MK3S, 0.4 mm nozzle and 1.75 mm PETG. Import each arranged geometry-only 3MF at 100% in millimeters, separate objects in supplied positions. Use a PETG material preset matched to your spool and sheet. Start at 0.20 mm first layer, 0.45 mm nominal width, 30% gyroid, five top and bottom layers, 45 mm/s nominal and 27 mm/s outer wall. Inspect the first layer and account for elephant foot on openings. Do not rescale the whole part to fit a bore.

|Plate and parts|Layer / walls|Support and orientation|Reference estimate|
|---|---|---|---:|
|[01 · Receiver](MK3S/01_receiver.3mf) · 03 receiver, 05 ram, 06 finger|0.15 / 5|Rear face down, thread opening up, blade flat. No supports inside bores or latch. Check thread overhang and first-layer flare.|6 h 24 · 17.60 m|
|[02 · Structure](MK3S/02_structure.3mf) · 01 mount, 02 spine, 04 bridge|0.20 / 5|Support the flange annulus over the pilot from the bed. Check the stalk window bridge. Keep rail and pilot bores clear. Bridge prints motor-face down.|11 h 11 · 38.83 m|
|[03 · Cover](MK3S/03_cover.3mf) · 07|0.20 / 3|Open side up. No support in reference slice. Verify slots and post walls. Add a brim if corners lift.|10 h 59 · 38.15 m|

[Slice estimates](evidence/slice.csv) come from CuraEngine using the Prusa i3 Mk3/Mk3s definition and the supplied orientations. They use the elapsed-time markers and summed filament at resets. Keep the printer's actual speed, material and thermal limits in your own slicer. Inspect every layer before printing. No G-code is supplied. The seven individual STLs are in print coordinates, STEP parts in assembly coordinates.

## 3 · Bench assembly

![Exploded parts and hardware](explode-key.png)

1. Remove burrs and loose strands. Inspect the thin slot web, bearing lands, flange and thread under magnification. Verify 4.15 mm shaft pilots, 8.16 mm bearing pockets and the actual insert maker's pilot sizes. A heat-set insert should be straight, flush, retained and clear of the bores. Install two M4 inserts in 01, then the nine M3 inserts in 03, 04 and 07. Use the smaller pilot holes for the board screws and slide locks only.
2. **Direct mount.** Hand-fit 01 to the loose tool-side metal plate with its pin aligned. Verify pilot and index depth. Fasten from the stalk side using four M6×16 and 1 mm washers. Check that actual bolt protrusion is below 6.5 mm. Support by hand. No metal-joint torque is specified for printed plastic. Inspect face seating, load spread and creep. Keep all four heads accessible until fitted.
3. **Electrics.** Solder the board and test the inhibit circuits per [WIRING](WIRING.md). Fit the M8 pigtail through the Ø8 top port with edge protection, tie it through the two adjacent slots, then lead it sideways immediately below the deck. The P and E screw tails sweep below this area. Dry-fit Hall switches in the two underside pockets in 02 facing the magnets, leaving their leads in the side exits. Confirm no lead can enter the shuttles or reach the motors' hot surfaces.
4. **Bridge.** Bolt both motors to the flat rear face of 04, pilots facing into the plate, using eight M2.5×10 screws from the nozzle side. Verify 3 mm engagement. P is at Y +14. E is at Y −17. The two small forward bosses carry the rods. Mount 04 on 02 with two M3×8 from the top. Use the two M4×16 screws from below 02 into 01 before loading the slides, maintaining access with the case removed.
5. **Shuttles.** With the donor out, tap each radial lock hole M3×0.5. Seat one LM4UU centrally in each 19 mm shuttle, 3.5 mm inset each side. Retain outer shells without contaminating bearings. Fit the two Ø3 × 2 magnets flush, testing the switching pole and reference position first. Keep the locking screw side accessible from below. Rails go through the bushings toward the matching bores in 04. The longer printed blade passes through the narrow channel of 03.
6. **Screws.** Feed each non-captive leadscrew through its unpowered motor. Seat the nozzle-facing end 14 mm into the blind shuttle pocket, square against the floor. The front faces of the P and E shuttles sit 83 and 80 mm behind the new shoulder seat (s = 65 and 62 from the receiver block front). Mark each lock location 5 mm from the screw end. Prove fit, orientation, stroke, contact and donor compatibility first. Only then, on the separate motor screws off the assembly, prepare local 0.5 mm-deep flats about 6 mm long and deburr. Keep this altered end out of the motor nut at all times. Fit the M3×6 flat-point locks flush and witness-mark. Prove anti-rotation and retention under test load. If either lock slips, withhold the device. No pipette cutting is required.
7. **Receiver.** Bring 03 from the nozzle side over the E finger and both rail ends. The rail ends lie 7 mm inside 03 and 4 mm into 04 at s = 23 and 103. Seat both without bending or preloading the rails. Secure the receiver to 02 with three M3×8. Verify free parallel sliding, then retain the rail ends in the fixed parts. Keep adhesive out of rolling surfaces. Test with the donor removed and limited power, then isolate the harness before fitting the lower barrel and sleeve as in step 1.
8. **Cover.** Tap the four Ø2.1 board posts M2.5×0.45 and fit the board component-side inward with four M2.5×5 screws. Protect the solder side and check all spacings. Keep service loops clear of the mechanism through both entire strokes. Close 07 around the assembly with the nozzle opening toward 03, using the final four M3×8 from above. Recheck operation and temperature after closure. The slotted cover provides no liquid ingress rating.

![Inside the drive, showing the two independent slides](drive-key.png)

## 4 · Qualify before use

The first water trials require confirmed force, travel, reliable tip retention, measured piston return and a qualified controller. Keep the tip down during liquid handling. Keep P powered and physically down while E cycles. Do not release P until withdrawal, waste positioning and actual tip loss have been verified. E returning home cannot verify tip loss. A power interruption or mechanical slip can still allow spring return. [Full test sequence and acceptance checks](CONTROL.md).

For storage use no tip and no liquid. Measure [K–O](measure-clearance.png). Try the loose supported assembly at the holder by hand only, with contacts isolated, actual cable arc installed and wood clearance established. Do not lift the tool using the robot, use old Motion Studio payloads, replay existing sequences or energize the pass-through during a swap. The supplier metal models remain in [the existing archive](../triplea-wingman/) under its license. The STEP contains the V5 attachment and hardware envelopes ending at the supplier mounting face.

## Reproduction

With the arm powered off, in the checkout's separate CAD environment, run from this directory using Python 3.12 and [the CAD packages](source/requirements.txt).

```sh
PY=../../../.runtime/cad-venv/bin/python
"$PY" source/build.py
"$PY" source/plates.py
"$PY" source/validate.py
"$PY" source/parking.py
"$PY" source/visuals.py
node source/bundle.mjs
```

The source of dimensions is [design.json](source/design.json) plus the feature definitions in [build.py](source/build.py). Run in an experimental copy if retaining the issued files. Recheck physical clearances and reslice after changes. The mass script uses rounded reference slice estimates until updated. The entry check in validate.py reads D1 and D2 from design.json. A positive ideal gap still requires a check of the printed part. Parking requires the repository's static model and taught records. Assembly validation compares to the 8412 file when present. The viewer bundle uses the repo's Three.js and Rolldown packages. Open Explorer.html directly with a current WebGL2 browser. The viewer contains all model data and does not connect to the arm. For the upstream survey pass the extracted Jubilee directory to [survey.py](source/survey.py). The labeled drawings use fixed cameras and require fresh exports after a revision.
