# Engineering checks · V5.3

All dimensions are in mm. Static CAD and reference slicing support the first hand fit. The powered configuration is provisional. No physical test, robot operation, or transfer of a calibrated volume has been verified.

## Geometry ownership

* [Jubilee-drive revision c1dcc98](https://github.com/zlite/Jubilee-drive/tree/c1dcc9846488e1d2ca3e23593f210ae45a7ee021) by zlite supplies the two original STLs. The [survey](evidence/Jubilee.json) records the hashes and measured sections. The upstream design is credited to its author. No additional redistribution rights are implied. Retain upstream terms and check permission before public distribution.
* [design.json](source/design.json) sets the custom deck, orientation, insert pilots and provisional budgets. There is no thread generator. The build reads the upstream triangles and checks both hashes. The STEP uses sewn triangular faces for those parts and analytic solids for custom parts. Use the originals for slicing. The holder's narrow diameter is about 14.90, grooves 17.50, fitted right-hand pitch 1.5005, return bore about 18.01. The original offsets, entry and runout are preserved.
* With Jubilee coordinates u, v, w the adapter frame uses X = w − 90, Y = 3.925 − u, Z = 76 − v, positive Z away from the coupling. The deck contacts the flat v = 17 back. The original ear centers are at X station w = 6.908, Y ≈ ±25.982. The cheek pins engage the blind sockets at station 40.91. The throat for the ejector changes at station 35. The drawing of the rod is a 6 × 2.4 straight placeholder through the common free portion, with no attempt to recreate the stepped section, hook or spring. Confirm the factory part itself moves freely.
* The [actuator](https://www.omc-stepperonline.com/25-2x15mm-pm-captive-linear-stepper-motor-0-5a-lead-1-22mm-0-048-travel-13-5mm-25ln48l01-334) is specified at Ø25.2, 7.5° per full step, 1.22 lead, 0.5 A per phase and 13.5 travel. The envelope reserves 15 for the can, an additional 7 for the rear hub and Ø14 × 9.5 at the nose. Ear spacing near 35 follows the actual Jubilee pilots. The front projection, flange shape, alignment adjustment, screw engagement and 10 mm gap from the motor face to the connector back are **assumptions**. Only the smooth moving portion of the shaft is represented. The original holder has small pilot holes, so purchase in the actual print has to be checked.
* The powered layout assumes the original connector reaches into a compatible shortened piston assembly. The bare cone, sleeve and button in CAD reserve space only. The uncut white tube, latch, spring seats, piston stops, switch mounts, electrical leads and rear solder joints remain unresolved. The original universal cone stays in service.

## Travel and interference

[The STEP check](evidence/fit.json) reopened 62 valid solids. The quick collision model uses the original triangles for the body and both connectors. It evaluates 28 positions on each drive including independent P holds and E sweeps, with repeated relative distances counted once. There were 11,171 distinct pair placements. Reporting threshold 0.002 mm³. At the illustrated E mount, the only reported intrusion was the P connector entering the reserved solid barrel volume.

|Check|Result and consequence|
|---|---|
|P connector|At home its nose sits 60.91 − 10 − 40 = 10.91 behind the entrance plane. The first sampled intrusion occurs at 11.0. At 13.5 travel the nose would be 2.59 into the barrel envelope. Actual internal clearance is unknown. Even a shorter travel needs a measured stop margin.|
|E button|Illustration assumes a Ø18 × 8 button ending at 103, E face at 154 and the same 10 mm projection allowance. That leaves a 1 mm approach gap. A nominal 13.5 mm extension would move the button 12.5 mm. The viewer links these with the same gap. The full range is illustrative.|
|Slide adjustment|Motor face from 142 to 166, with housing back wall at 195. The collision screen uses the center position. Sliding E forward can bring the button into the P motor before it releases the tip. Check the as-built gap, stroke, button flex and return. Verify actual extension independently for both motors.|
|Limitations|Zero reported overlap elsewhere applies to the modeled shapes at sample points. Friction, shoulder clearance, real actuator alignment, manufacturing tolerance, missed steps and tip release are unverified. The rough caliper readings never set the thread or motor position.|

![Manual travel and timber clearance reference](measure-clearance.png)

Use the diagram for dry stroke comparisons and the two beam reference planes if those checks become necessary. Whole-millimetre observations can screen obvious mismatches. Precise stop margins need a suitable indicator, not estimates from the manual calipers.

## Horizontal pickup

* [Parking calculation](evidence/parking.json) uses the recorded dock pose, folded Home, local URDF meshes and the separate tool-side and holder models. The yaw is −8.64° at the adapter. Nozzle points toward negative local X. The parked axis azimuth is 3.341° versus 3.342° folded, elevation −0.014°. The folded arm separation is 31.41 and the lowest modeled point sits 18.13 above the base datum. The table could be higher.
* A separate Boolean check of the registered 8412 STEP against the printed adapter gave zero volume intersection. The added parts including nominal M6 tips have 4.53 axial separation from the holder mesh. The check excludes intended metal mating contact. It does not prove latch engagement or entry along the entire approach.
* The chosen direction reduces projected extent toward timber from 62.35 to 59.16. For the diagram's N = 65 and O = 55 the conservative gap is 5.84, versus 2.65 reversed. N = 45 and O = 50 gives no guaranteed gap. These are scenarios. Check actual timber, fasteners, module, free cable loop and beam with the loose tool supported. No measured wood geometry, flex, motion, electrical module or cable bend is included.
* [Mass budget](evidence/mass.json) is about 734 g including metal tool side, hardware, electrical and donor allowances. Estimated empty center of mass (−2.7, −1.3, 54.3) relative to the adapter face. Corresponding gravity moment up to about 0.39 N·m for that model. Reweigh and check balance before load assessment. These estimates are unsuitable as commissioned robot parameters.

## Rebuild

Use the repository's separate offline CAD environment with [requirements](source/requirements.txt). Follow repository motor-state precautions before running CAD, tests or builds. Run from this directory in a copy. A rebuild replaces generated exports.

```sh
python source/build.py --step
python source/plates.py
python source/validate.py --verify
python source/parking.py
python source/visuals.py
node source/bundle.mjs
(cd control && python -m unittest discover -v)
```

The optional survey takes an extracted upstream directory as its argument. The optional sections script also needs the archived V5.2 receiver. The parking check needs the repo. The 8412 check runs if that STEP is available. The HTML build uses the repo's Three.js and Rolldown packages. After changes reslice and run `python source/estimate.py PATH_TO_REFERENCE_GCODE` before visuals, using the same plate basenames and Cura absolute E mode. Refresh drawings, screenshots and hashes separately. The viewer itself is self-contained and runs locally in a current WebGL2 browser.
