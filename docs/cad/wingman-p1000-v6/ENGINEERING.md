# Verification report · Wingman P1000 V6 R5

[What changed from R4](CHANGES.md)

**R5 prototype selection.** Use the installed lower assembly with two independently referenced axes. The thumb handle and its two stops stay off the tool. A fixed count table takes their place. The original receiver has been fitted. The drives, controller and housing have been modeled only.

## Identity and evidence

* **Operator verified.** ONiLAB 7010101014. Original printed Jubilee female thread fits, ejector latches and returns. Tube intact, OD 8.5, projection 22.8. On the installed donor the ejector pressing face at rod level projects **22.5 beyond the tube**, hence 45.3 beyond the same rear datum. The [photo record](Bench.pdf) and [raw view](installed.png) document the distinction. The operator confirmed that **the stops belong to the removed thumb mechanism**. The ejector return was observed. Plunger spring return is assumed. The two electrical modules are on hand without cables. There is no 12 V supply or scale. No powered validation.
* **Reported at other interfaces.** Earlier [A–J readings](../wingman-p1000-v5/measurements.csv) describe the dismantled donor. Original thumb button K 17, L 21.5 total, additional 4.5. Tip ejection M 3.5. No measured relationship from button to installed tube. C 83 and 60.909 + 22.8 = 83.709 differ by 0.709. Datum, seating and rest state may all contribute. Use the installed reading for the study. Never average these two dimensions to manufacture a stop.
* **Known geometry.** [Jubilee c1dcc98](https://github.com/zlite/Jubilee-drive/tree/c1dcc9846488e1d2ca3e23593f210ae45a7ee021) body copied unchanged, SHA-256 89b9b1e7150e9b39504b8208450891d69e6798096ab9fd8bd60c16177f5435fd. Its [instructions](https://github.com/zlite/Jubilee-drive) cut the piston tube and connect the actuator directly. The V6 shoe leaves the donor reversible. The published build cannot prove return or available travel after this change. The old custom receiver and short P motor have no role here.
* **Photo estimates.** [Single-view fit](evidence/photo.json) uses ten picked landmarks on the supplied 2016 × 962 picture, the existing mesh and a centered pinhole camera. RMS about 1.63 pixels per coordinate. Reprojecting the visible outer blue corner at depth Y=0 and Y=8 moves its inferred axial station from about 108 to 104.2. This is why the new direct 22.5 reading sets the position. Tube axis follows the surveyed thread, Y 0.225 and height 20.6. E uses the upper channel center, Y 0.325 and height 35.5505. The actual button slope, face width, lateral center, internal seal, retainer and web profile are unmeasured.
* **Placeholders.** Photo-inspired 18 wide × 20 high outer paddle and long open channel, conditional 2.4 mm rod web under the bridge, simplified tip cone, sleeve and moving 8.5 tube. The exposed spring occupies reserved space. The 3 mm reading applies at the rod tip. Extending a uniform 7.2 × 3 rod through the entire receiver produced 18.20 mm³ overlap at stations 38–51 in the first screen. The observed latching is useful evidence. It does not establish wall thickness or a free full sweep. A narrower web represents a possible geometry only. No clearance was machined into the stock mesh.

## Datums and the two independent axes

All dimensions in mm. Station s increases away from the nozzle, X = s − 90 at the adapter. Y = 3.925 − Jubilee u, height h = 17 − Jubilee v, global tool Z = h + 59. For installation the face is rotated −8.64° in the coupling and offset 6 along its normal. The overall untipped review model is approximately 326 × 78 × 138.4 including modeled fastener projection. The closed case spans 219 × 78 × 83 including the deck. No wrist or physical cable is included in these numbers.

| Quantity | P | E |
|---|---:|---:|
|Measured or derived nominal contact station|83.709|106.209|
|Free pusher station|85.709|107.209|
|Parked air gap|2|1|
|CAD travel including approach|23.5|4.5|
|End station under transfer assumption|62.209|102.709|
|Motor mounting station|121|179|
|Nominal scale, full steps/mm|39.3701|78.7402|
|Nominal full step, µm|25.40|12.70|
|Nominal 1/16 increment, µm|1.59|0.79|
|Equivalent speed at 100 full steps/s, mm/s|2.54|1.27|

The **22.5 tab offset** is a rest dimension. The P sweep uses 2 mm approach plus 21.5 mm of assumed clearance demand. It does not establish an operating position. The previous photo-only E estimate s 105 would have put the parked foot at 106, preloading the real face by 0.209. The revised foot is 1.209 shorter, its sensor follows it, and the front of the guide moves back to s 116.5.

* **P** · [35 mm non-captive NC35-120](https://www.ebay.com/itm/327118434514), bought. Dimensions come from the [35BYZ-80 drawing](https://www.robotdigg.com/product/1147/12V-35-captive-or-non-captive-linear-pm-stepper-motor) that another seller, RobotDigg, publishes for the same model. Non-captive, Tr3.5, 0.61 double start, 0.0254 mm per full step, 12 V, 35 Ω ±10%, 0.34 A at 12 V, 80 travel. Can Ø35 × 21 behind a 1.2 plate. Two Ø4.1 ears on 42 centers, set at 40°. Ø16.5 × 4.5 boss and Ø9 × 6.5 nose at each end. The drawing does not dimension the wire block, so the modeled 13.3 × 11.5 block reaching 22.3 from the axis is scaled from it. The screw is 120 long **plus** a 5.5 M3 tip. Turn it so the factory-plain end enters the 5 mm blind seat and cut the tip off the other end. The M3 split clamp transmits return and reaction torque. The 8 mm tongue runs between fixed rails with 0.25 per side. The solid tongue is 11 long. It spans s 91.709–102.709 parked and 68.209–79.209 at the end of the clearance study. Both extremes are within the s 63.5–104 rails. The M4 counterbore nicks the inner edge of the negative-side rail by up to 0.175 locally, increasing play. No screw torque is intentionally reacted through the pipette.
* **E** · [Haydon Kerk 25443-12-905](https://www.ebay.com/itm/287382605909), bought used as a lot of four. One is used. [Datasheet](https://www.wexon.fi/media/hexaattachment/products/attachments/616f82f2-252b-11ed-923e-00155d0f0200.pdf). Captive, 0.0127 mm per full step, 13 stroke, 12 V, 0.16 A per phase, 72 Ω, 49 g. Ø3.7 ears on 35.0 centers, 1.0 plate, Ø17 × 6 boss. The datasheet reach is to the **shaft shoulder**, 19.99 ±0.64 retracted and 33.76 ±0.38 extended, with a 5.0 M3 thread beyond it. The shoulder sits at 25.0 parked and 29.5 at the assumed end, near the middle of the stroke. The ears sit at −30° so the connector points down and toward −Y, clear of the P screw. 9 square stem on a 51.7 high centerline. The 25 long closed guide is integral to 03. Two 4 mm bearing lands are centered 21 mm apart. Independent E extension and withdrawal give P zero additional displacement in the kinematic model.
* Neither motor came with a STEP file. External envelopes are reconstructed from the drawings. A 0.6 deep relief in 03 clears the plastic tabs around the P boss. Internal screw fits, true connector bodies and harness bends, corner radii, flange ribs, screw head recesses, terminal retention, thread fits and lead sag are excluded. See [fastener access](ASSEMBLY.md). All electrical blocks are placement budgets.

## Software travel limits

[Fixed count table](source/positions.h) · [Pusher close-up](pusher.png)

The pusher transmits compression. The software defines both positions previously set by the thumb handle. The donor's retained piston spring is assumed to seat and restore the white tube to a repeatable rest. A missing spring seat would be a separate mechanical fault that no software could correct. The tube remains intact. There is no adjustment screw, stop nut, blocking key or ejector shoulder.

The Pico stores five absolute positions in signed microsteps. P park, first and second share one Hall origin. E park and end share the other. Count toward the nozzle as positive. Use the same retracting transition each time, allowing a signed offset between that transition and park. Magnet center and switching edge are different positions. Re-reference after power loss or a missed step. Hold P by preserving its target, enable, reset state and current while E moves in either direction. A Hall reference is not continuous position feedback.

|Distance used in the CAD study|Assumed drive displacement from park|Nearest 1/16 step count from park|
|---|---:|---:|
|P contact|2.0|1,260|
|P first position if direct transfer|19.0|11,969|
|P second position if direct transfer|23.5|14,803|
|E contact|1.0|1,260|
|E end if direct transfer|4.5|5,669|

P uses 16/0.0254 = 629.92 microsteps/mm. E uses 16/0.0127 = 1,259.84. The table sizes travel. The header leaves the five measured constants unset. It accepts in-range position pairs only after both references are known and the table is populated. No sensor search, GPIO, motor program or volumetric calibration is included. The R4 header was compiled as C11 and exercised over 6,720 synthetic position pairs plus missing-reference and invalid-table cases. R5 changes only its comments and include guard. It was recompiled and spot-checked. The calibration is a one-time setting for a particular assembly. If the donor, guide, motor or reference location changes, the associated offsets may change.

## Interference tests

[STEP readback and sampled offsets](evidence/fit.json) · [Continuous sweep](evidence/sweep.json) · [Assembly access](evidence/assembly.json) · [Solid rib test](evidence/rib_check.json)

The assembled STEP reopened as **80 valid solids**. All seven new printable STEP parts reopened individually. The sampled test covered 246,240 relative offsets with spacing at most 0.05 mm. The continuous sweep covered 865 pairs with different movement functions. Both counts include broad-phase separations. No modeled common volume exceeded 0.001 mm³. The mount also returned zero intrusion against the registered 8412 STEP. The scope excludes actual wire paths, donor internals and dimensional variation.

All driven geometry translates on X. For each pair the relative offset extrema occur at corners of the independent advance ranges subdivided at the 2 mm P and 1 mm E contact transitions where applicable. The difference is continuous so every intermediate shift is included. The second test sweeps a mesh over that whole interval with a Minkowski sum using a prism extended 0.001 on either side in Y and Z. Swept pair counts include broad-phase separations for bodies with different motion. It includes P held at any position through the E round trip. Threshold as above. This is a nominal mesh calculation with tessellation error. It assumes immediate follower return without jam or slip. The tiny internal shaft clearances only allow moving representations inside the motor envelopes.

| Critical observation | Nominal mm | Interpretation |
|---|---:|---|
|P clamp to filled blue paddle and rib volume|3.899|The sensitivity check fills the open channel across the entire assumed paddle width.|
|E slider to P motor including wire block|4.025|E centerline at h 51.7.|
|P lead exit to nearest frame, 100 µF part|5.205 / 6.992|The first 10 mm of the leads. Later bends remain open.|
|Rear bearing to P motor / lead exit / regulator|3.605 / 5.205 / 2.300|Fixed guide tail from s 134.5. The R4 chamfer is gone. The board is 68 above deck.|
|P can to deck|3.09|35 can on the unchanged 20.6 axis.|
|E shoe heel to front of guide|2.791|116.5 − (107.209 + 6.5).|
|P and E guides per side|0.25|This is running fit, not a general obstacle clearance.|
|Magnet to Hall face / shoe to sensor|1.50 / 1.40|Pole, switching field, adhesive and tape still need checks.|
|P shoe back to motor nose|7.291|121 − 11 − 102.709.|
|Screw to inside rear wall at park|3.291|214 − (85.709 + 5 + 120). **Only with the 5.5 mm M3 tip cut off.** Untrimmed it reaches s 216.2, through the wall.|
|Worst E retract / extension reserve|4.37 / 3.88|Shaft shoulder at 25.0 parked and 29.5 at the end, against 20.63 and 33.38 inside the datasheet tolerances.|
|Tube remaining above nominal rear plane|1.30|Only if L transfers one-to-one.|
|Shoe to nearest actual receiver mesh at assumed P end|3.323|The contact nose can enter the opening before its wider shoulder strikes the print. Does not prove any safe extra donor travel.|

**Tolerance sensitivity.** The quoted gaps are CAD values. For the 3.61 fixed guide gap, 0.20 print error, 0.20 registration, 0.20 motor profile and 0.25 deflection would leave 2.76 mm. The same allowances plus 0.25 of moving slide float on the 4.02 gap leave 2.92. On the separate 2.30 regulator gap, 0.25 post error, 0.20 guide error, 0.25 board warp and 0.35 excess header height leave 1.25. These are example allowances. Actual print error is unknown. Excess header height directly reduces the space under the regulator.

* Both guides have 0.50 total running clearance. Channel undersize and stem oversize of 0.15 each would leave 0.10 per side before skew. Allow for first-layer flare. The P rails have a short local relief around the M4 cap. Verify axial contact across the tube rim. The nominal 1.30 tube projection at the assumed endpoint has only 0.30 allowance if 1.0 must remain exposed. Software positions should follow actual contact and return.
* The flange holes no longer locate the motors. M3 screws have 0.55 radial play in the P ears and 0.35 in the E ears. The bosses locate them with 0.25 radial play, 16.5 in 17.0 on P and 17.0 in 17.5 on E. Center each motor before tightening. The printed nut pockets and fastener stacks are detailed in [assembly](ASSEMBLY.md#fastener-fit). The rear E guide ends at 141.5. The nut opening starts at 149 + 0.95 − 4.5 = 145.45 at full model extension. The 3.95 axial separation keeps the nut opening off the bearing.
* Assembly checks cover front-loading 07 through the guide, lowering both frames, lowering the cover, loading 12 nut pockets, and space for a rotating E motor body during attachment. These are isolated path checks. Captive thread engagement, real connector seating and wires are outside the geometry. The E plug block assumes the connector opens outward. Haydon does not draw the plug.

## Force assumptions and motor choice

The [TopPette catalog](https://ultrassay.com/wp-content/uploads/2025/07/TopPette-Pipette.pdf) lists the 100–1000 µL family. I found no numerical ONiLAB 7010101014 spring curve or ejection force for the stripped donor. The following figures size the prototype without a new gauge or fixture.

* In a [study of an instrumented Gilson P-1000](https://stacks.cdc.gov/view/cdc/188381/cdc_188381_DS1.pdf), the first position required 8.7 N and the second 20–35 N. The original handle contributes to these loads.
* [Eppendorf application note 197, page 2, figures 3 and 4](https://www.eppendorf.com/media/MAIN/01-Lab-Academy/countonit/Application-Note_197_Research-plus_The-Eppendorf-Resear_eng.pdf#page=2) reports 13.4 and 14.2 N totals for two 100–1000 µL models. Its separate ejection comparison spans roughly 16–47 N with different cones and seating conditions. A spring-loaded cone limits seating force on the lighter example. Neither number predicts this donor exactly.

|Mechanical load case|Assumed at donor|Estimated drive demand|Published thrust|About 71% of it, for 1/16 stepping|
|---|---:|---:|---:|---:|
|P first|9 N|9 N plus guide drag|50 N at 200 steps/s|35 N|
|P second and hold|25 N|25 N plus guide drag|50 N at 200 steps/s, holding unspecified|35 N|
|E normal estimate|17 N|22.23 N|48 N at 200, 57 N at 100 steps/s|34 N, 40 N|
|E tight fit sensitivity|30 N|39.23 N|48 N at 200, 57 N at 100 steps/s|34 N, 40 N|

P has a coaxial load path. A fully bearing 3.5 mm plain screw end at 25 N averages 2.60 MPa against the shoe. The contact area may be smaller. For E the offset is 51.7 − 35.5505 = 16.1495. At 17 N this gives 274.54 N·mm, or about 2.26 MPa nominal bending stress in a solid 9 mm square. Actual stress rises at the foot and nut slot. The guide reactions form a couple. At an assumed sliding coefficient of 0.20, axial demand is F × (1 + 2 × 0.20 × 16.1495 / 21). At 0.10–0.30 friction, the 17 N example requires about 19.6–24.8 N.

**E is still the limiting axis, with more reserve than R4.** Published thrust assumes both coils at full current. In 1/16 stepping the A4988 limits the combined current to one coil’s setting, about 71% of that, so the last column scales by 0.71. At the assumed friction, E would then support roughly 26 N at the button at 200 steps/s, or 31 N at 100 steps/s. The same scaling gave about 16 N in R4. A 4.5 mm stroke takes 1.8 s at 200 steps/s and 3.5 s at 100. Use the slower rate for ejection. P keeps about 35 N against the assumed 25 N plus drag, or 31 N at the suggested 0.30 A. Both figures assume the used Haydon motors still meet their datasheet and that the eBay P motor matches the drawing. The [current budget](ELECTRICAL.md#electrical-feasibility) does not prove torque. Software cannot increase thrust or recover an unobserved lost step. This layout is unsuitable for a high-force tip fit. No force sensor, gauge, extra limiter or test fixture is on the parts list.

## Horizontal pickup, mass and workcell

[Static check](evidence/parking.json) · [Local translations](evidence/approach.json) · [Mass and power](evidence/budget.json)

The saved taught dock and folded Home put the shaft at azimuth 3.341° and elevation −0.014°. Against the folded arm's visual meshes, the parked bounding volumes have 31.37 mm projected separation. The lowest modeled point is 14.12 mm above the base datum at the seat. That datum does not establish the tabletop or the physical tool height.

For a separate check the seven local pickup and return translations were read numerically from the saved December 3 project. No project was executed. For each segment, bound the entire displacement by endpoint projections in holder coordinates. Compare the added parts with the holder including a 33 radius upper bound around the round adapter and screws, triangle boxes of the holder and a rotation allowance for the saved starting pose. The minimum calculated separation is 4.006 mm on return and the lowest bounding corner is 12.024 above the base datum. This excludes the intended mating metal, cable, electrical modules, timber, the rest of the arm path, deflection and registration error. The approach result cannot certify latch seating or pickup. The current Motion Studio pipette attachment has different geometry and load.

On the selected side the case can project 59.16 toward wood. For a hypothetical 65 setback and 55 depth the static bound is just 5.84 mm. At 45 setback and 50 depth the calculation cannot guarantee clearance. [N/O reference](../wingman-p1000-v5-jubilee/measure-clearance.png) shows both measurements. Add the actual module, strain relief, bend loop, timber, hardware and table before any release.

The PLA-reference empty untipped estimate is **893.8 g**, including 156 g metal tool side, 144 g motors, a 43.6 g existing print estimate and 343.2 g of new material including support. The E motor is 49 g on its datasheet. The P drawing gives no mass, so 95 g is assumed. Weigh it. Other contributions are assumptions itemized in the JSON. At estimated COM (+10.55, −0.97, +61.63) mm the maximum static gravity moment about the mounting face is about 0.55 N·m. This is neither wrist torque nor a robot payload rating. No acceleration or cable loads included. Actual mass, balance, loaded torque and clearance remain to be established. The shell alone consumes about 159 g of the slice estimate. It remains solid around the translating screw. Weight reduction must preserve that guard.

## Reproducibility

Use the isolated CAD environment in the repository with [pinned dependencies](source/requirements.txt), the existing Three.js and Rolldown installation and the original geometry records. Rebuild from a clean git tree or in a separate output copy under the same CAD parent, because the commands overwrite their outputs. These are offline calculations.

```sh
PY=../../../.runtime/cad-venv/bin/python
"$PY" source/survey.py
"$PY" source/build.py --step
"$PY" source/plates.py
"$PY" source/parking.py
"$PY" source/approach.py
"$PY" source/validate.py --verify
"$PY" source/sweep.py
"$PY" source/assembly_check.py
"$PY" source/survey_check.py
"$PY" source/visuals.py
node source/bundle.mjs
node source/review.cjs
"$PY" source/budget.py
"$PY" source/board.py
"$PY" source/pads.py
"$PY" source/bom.py
"$PY" source/cost.py
"$PY" source/quote.py
```

The Playwright screenshot check uses local headless Chrome and an existing Playwright package. Point NODE_PATH at its node_modules folder. The HTML viewer itself needs no connection or browser extension. The reference slice estimates are specific to these STLs. For R5, plates 02 and 03 were sliced old and new with one CuraEngine setup, and the recorded R4 figures were scaled by the ratio. Plates 01 and 04 did not change. For revised geometry re-slice each plate using the same basename in a disposable folder, then use source/estimate.py with the folder as argument for Cura absolute E output before running budget.py. Recheck assumptions in all drawings, viewport travel and board placement after edits. Bench.pdf is a print of Bench.html. The public CAD mockups of the metal parts remain separate under [supplier restrictions](../triplea-wingman/Licensing%20and%20limitations%20of%20use.txt). The Jubilee body is retained for this local review with upstream attribution. Check permissions before redistribution.
