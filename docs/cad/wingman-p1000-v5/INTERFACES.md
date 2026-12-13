# V5.2 interface record

## What the photographs establish

I downloaded both STL files, the README and all seven photographs from [zlite/Jubilee-drive at c1dcc98](https://github.com/zlite/Jubilee-drive/tree/c1dcc9846488e1d2ca3e23593f210ae45a7ee021). [Asset hashes and measured sections](evidence/Jubilee.json) and [repeatable extraction](source/survey.py) accompany this design. No source images or meshes are required by V5.

* [Photo 1](https://github.com/zlite/Jubilee-drive/blob/c1dcc9846488e1d2ca3e23593f210ae45a7ee021/assembly1.jpg) shows the service wrench. The black shaft removal in [photo 2](https://github.com/zlite/Jubilee-drive/blob/c1dcc9846488e1d2ca3e23593f210ae45a7ee021/assembly2.jpg) clearly shows **100–1000 µL**. The sleeve release in [photo 3](https://github.com/zlite/Jubilee-drive/blob/c1dcc9846488e1d2ca3e23593f210ae45a7ee021/assembly3.jpg) clearly shows **10–100 µL**. This supports the author's use of more than one size. Neither label identifies the complete internals in the later photos.
* [Photo 5](https://github.com/zlite/Jubilee-drive/blob/c1dcc9846488e1d2ca3e23593f210ae45a7ee021/assembly5.jpg) shows the black threaded lower, springs, moving sleeve hook and rectangular catch in the rod. [Photo 4](https://github.com/zlite/Jubilee-drive/blob/c1dcc9846488e1d2ca3e23593f210ae45a7ee021/assembly4.jpg) and [photo 6](https://github.com/zlite/Jubilee-drive/blob/c1dcc9846488e1d2ca3e23593f210ae45a7ee021/assembly6.jpg) show the cut tube and split snap connector. [Comparison](https://github.com/zlite/Jubilee-drive/blob/c1dcc9846488e1d2ca3e23593f210ae45a7ee021/comparison.jpg) shows the retained manual ejector beside the small captive actuator. No calibrated full P1000 stroke is documented.
* The [requested listing](https://www.amazon.com/dp/B07HPJQD5H?th=1) and [model reference](https://www.algopix.com/products/B07HPJQD5H-onilab-1001000ul-highaccurate-pipettor-singlechannel-manual-adjustable-variable) identify 7010101014. [ONiLAB](https://onilabus.com/products/onilab-lab-micropipette-adjustable-volume-single-channel-pipettors) describes a universal tip cone. I found no manufacturer dimensioned drawing proving interchangeable lower units. Prior work under [references](../wingman-p1000-references/README.md) identifies the same donor. The FOUR E'S opening and V4 handle assumptions were discarded.

## Geometry from the STLs

All dimensions below are millimetres in the original mesh axes. These are **printed part dimensions** including clearance. They cannot substitute for the mating donor dimensions.

|Feature|Measured or derived|V5 decision|
|---|---|---|
|Body|64.15 × 40.30 × 60.909, axis along Z|Rebuild only the functional socket and narrow guide. Eliminate Jubilee carriage ears.|
|Thread|Axis (3.700, −3.600), fitted minor Ø14.900, root Ø17.504. Right-hand pitch about 1.5005 over seven crest groups. Wall changes to clearance at Z 12.298.|Use the reported Ø15 × 6 with a 1.5 pitch helix and lead-in. The Jubilee thread diameter would leave little purchase. Flank fit is still provisional.|
|Return bore|Ø18.006 at Z 12.5 and 18.375 centered on (4, −4). It is offset by 0.50 from the thread.|Concentric with the thread in 03 to align the pusher. Check free spring passage and return.|
|Guide|8.006 × 4.005 around (3.600, −17.8005). Offset magnitude ≈14.201 from thread, ≈13.806 from return bore.|Use **14.2005** along transverse Y and 0.10 on Z. Narrow passage continues through the 48 mm receiver.|
|Upper channel|10.006 × 5.505 above Z ≈35|Omitted. The donor rod with its long button and return spring is stored intact.|
|Connector|25.90 × 8 × 40, Ø5 nose, split stem, widened snap region, nominal Ø8 boss and side flag|Use independent rail-constrained push ram and magnetic reference. An uncut donor with a captive spring stack must return under its own spring force.|
|Original drive|[25LN48L01-334](https://www.omc-stepperonline.com/25-2x15mm-pm-captive-linear-stepper-motor-0-5a-lead-1-22mm-0-048-travel-13-5mm-25ln48l01-334), 13.5 stroke|The listing showed backorder and the stroke is unproven for this donor. V5 uses two readily listed identical 2 mm-lead drives. More mass, but larger travel and finer full-step displacement.|

The original Jubilee thread fit used 1,863 vertices. Its worst radial residual was 0.0062 mm. The first V5 receiver allowed about 15.06 mm between internal crests. A 15 mm male thread could pass through without engaging. Supersede that receiver.

## Donor measurements and fit decisions

[Measurement record](measurements.csv) · [CAD parameters](source/design.json) · [Export checks](evidence/fit.json)

![Shoulder to free end of pusher and the two larger diameters](check-C.png)

**C · 83 mm.** From the flat face on the threaded side of the black flange to the far end of the intact white pusher. On the supplied 1946 × 1106 photo, those faces fall around columns 1007 and 1731. The 4 and 7 inch marks fall near columns 971 and 1635. The ratio gives about 83 mm. Perspective, the tape's curve and different heights limit this check. The input remains the operator's caliper value. This is the exposed length in the photographed state. A stable powered zero, safe stroke and any preload still need bench checks.

**D1 and D2 · black ring and spring.** The operator corrected D to the black ring's 13.5 mm outside diameter. The large coil is approximately the same diameter. No separate diameter was supplied for the white tube. The gray P cylinder reserves the larger of D1 and D2 for the moving parts. Its swept volume covers the space between the male thread end and the free ram. Individual ring positions, coil behavior, spring seats and sealing surfaces remain unmodeled.

**Entry check.** The V5.1 opening would leave only about 0.12 mm on each side of a centered 13.5 mm ring. In V5.2 the printed thread crests are shortened by 0.175 mm radially. The helix, flanks, groove diameter, entry length and shoulder position are retained. This trades some radial thread overlap for easier insertion. The Ø18.006 relief behind the thread is wider than the entry.

|Check|Clear diameter|Gap per side at Ø13.5|
|---|---:|---:|
|V5.2 nominal CAD|14.100 mm|0.300 mm|
|[STL and plate 01, entire straight insertion path](evidence/fit.json)|14.096 mm|0.298 mm|
|[Reference slice, assuming 0.45 mm bead width](evidence/receiver-slice.json)|14.028 mm|0.264 mm|

The mesh check projects every receiver triangle normal to the bore and finds the closest point to the centerline. The slice estimate uses the closest extrusion path over 320 layers. These are ideal centered values. An off-center ring, spring bow, seam bulge, strings, print shrinkage or a larger actual coil can consume the gap. Try the intact parts by hand. Stop if either catches. Check thread engagement and full shoulder seating separately. Confirm the spring supports are present before loading the stack.

![Barrel thread measurements and counting convention](measure-barrel.png)

**A, B, E · thread.** The reported dimensions are Ø15 and 6 mm axial length. Four pitch intervals across 6 mm imply 1.50 mm, consistent with the fitted Jubilee lead. The photo alone cannot verify the count. V5.2 retains the right-hand assumption. The receiver has Ø14.10 lands, Ø15.40 grooves and a 0.85 mm lead-in. Relief begins 6.60 mm from the shoulder. Nominal radial overlap with the male thread is 0.45 mm and groove clearance over the male crest is 0.20 mm per side. The printed profile, male minor diameter and actual flank contact remain unverified. Three STL slices at depths 1.05, 3.20 and 5.90 measured about Ø14.097 to Ø15.400. The median pitch in the mesh is 1.4999 mm.

![Finger dimensions and the assumed web](measure-ejector.png)

**F–J · ejector.** The 7.2 × 3.0 mm tip leaves 0.806 × 1.005 mm total clearance in the modeled guide. G was taken at the narrow end. The 3.5 × 1.5 opening begins 5 mm from the tip, so its center is 6.75 mm from that end. The finger has full-depth side rails, each 1 mm wide, and an assumed 1.2 mm web facing the sleeve. The barb must clear the web and remain positively engaged on the return stroke.

J locates the opening on the blade. The **assembled** opening center is provisionally 6 mm toward the nozzle from the shoulder. In design.json, `unverified.window_center_from_seat` is negative toward the nozzle. Check the unmodified sleeve against 06 first, then dry-fit the assembled receiver at rest. The hook should latch without pulling the sleeve away from its natural position. If the sleeve is preloaded or has slack, correct this station and recheck travel. Confirm that the blade and sleeve clear the shoulder at both limits. Never rely on friction for return.

![Travel and beam diagram](measure-clearance.png)

K, L and M establish starting manual stroke requirements before calibrating the actual handle-free assembly. If the donor is already apart, defer these checks until a safe temporary reassembly or a supported manual evaluation. Keep the actual untipped length and sleeve OD within the measured holder envelope. The assembly reserves 110 mm from seat to bare cone and 96 mm to sleeve end, with Ø22 near the collar. These are clearance budgets. No TCP is defined by these surfaces.

## Wingman geometry and clearance

Origin is the center of the **tool mounting face**, 6 mm beyond the frozen coupling datum. X runs from nozzle to tail, Z points down in the dock. Stations s = X + 92. The main receiver block begins at s = 0. The extended shoulder is at s = −18 (X = −110). The ram face remains at s = 65 (X = −27), giving 83 mm seat to face. The blade starts at s = −30.75 and its opening centers at −24. The Y14, Z79 axis points toward negative X at the nozzle. With mounting yaw 171.36° relative to the coupling, nozzle azimuth is 3.341° and elevation −0.014°. The folded upper arm azimuth is 3.342°. The supplied flange key relief is clocked to this choice. Do not rotate a printed part against its index pin.

* [TripleA mechanical drawing, p. 27](https://triplea-robotics.com/wp-content/uploads/TripleA-robotics_WINGMAN_Brochure.pdf#page=27) and the local 8412 STEP give the interface. 01 has a Ø31.2 × 2.5 pilot, four Ø6.7 holes at Ø50 PCD and index-pin relief Ø6.5 × 5.5. M6×16 through 10 mm plus 1 mm washer leaves 5 mm nominal. Measure the actual projection and index pin. Stay within the **6.5 mm maximum insertion**, including compressed plastic. Reject a long pin, bottomed screw, poor seating, excessive play or rotational slip.
* [Fit report](evidence/fit.json) found zero common volume between 01 and the registered supplier STEP. All 74 modeled solids reimported. The two axes were sampled independently every 0.5 mm through 23 and 16 mm. No sampled solid pair exceeded 0.002 mm³ overlap. Fitted threads, fastener cores, donor space budgets and idealized component blocks simplify contact. There is no dynamic proof.
* [Offline dock calculation](evidence/parking.json) uses the taught Dec 3 pose and saved Home, URDF, corrected joint origins, robot-side adapter v2 and registered holder mesh. The static folded robot and parked tool separate by a conservative plane gap of 31.51 mm. Lowest point is 27.13 mm above the base datum. The highest holder mesh vertex is Z −3.528 in coupling coordinates. Even the M6 tips are at +1.0, giving ≥4.528 mm axial separation from the holder for a pure XY slide. This excludes existing mating metal contact and tilted or vertical motion. The operator's holder registration remains provisional. No latch or absolute clearance is certified.
* For a long wooden slab parallel to the registered holder, measure N and O from the diagram. The chosen orientation reduces the maximum projected envelope toward wood from 73.48 to 56.88 mm. At N = 45, geometric lower bounds for O = 40, 45, 50 and 55 are 11, 6, 1 and 0 mm. **Zero means clearance cannot be established.** At N = 65 and O = 55 the selected orientation yields 8.12 versus 5.16 mm for the reverse. No timber survey was available. These scenarios omit the electrical module, cable bend, flex and tolerance. Allow for the local module envelope 26 × 21.8 × 31.6 mm from [8422 metadata](../triplea-wingman/stl/WM1-A-01-02-01_electrical-tool-side-M8-male.json), the plug and free cable loop. Check both levers, bolts, plywood, beam and table through the entire path by hand with the loose off-arm assembly supported. Seek at least 10 mm clear after allowances. Rework on any uncertainty.
* [Mass budget](evidence/mass.json) for the untipped assembly is 891 g, including the 156 g metal tool side and 24 g electrical module. Estimate without the two modules is 711 g. Estimated centroid X −2.2, Y −0.28, Z +55.71 mm from the metal mounting face. Worst gravity-only moment about that face ≈0.487 N·m. Printed PETG mass uses the reference slice, 1.27 g/cm³, apportioned within each plate by solid CAD volume. Motor mass comes from the listing. Donor, board, wiring and hardware are allowances. The [arm rating](https://wiki.seeedstudio.com/rebot_arm_b601_rs_mit_control/) does not qualify this flange, wrist moments or a new payload. Weigh, balance, check retention and measure the actual TCP with the selected tip before considering arm use. No Motion Studio assets, loads, plans or settings were changed.
