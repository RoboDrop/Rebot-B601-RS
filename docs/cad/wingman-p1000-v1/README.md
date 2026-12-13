# Wingman P1000 · fit prototype 01

A horizontal, single-channel, removable pipette for the B601-RS. **Print the flange and gauges first.** This is an offline engineering prototype. The flange has been checked against the supplier STEP. The donor interfaces are adjustable estimates. No hardware was operated and no accuracy, latch, strength or powered trajectory has been qualified.

![Assembly from the wood side, nose toward the elbow, drive toward the wrist](overview.png)

Teal parts stay fixed. The orange slides press the two yellow buttons. The blue shape is a simplified intact Gilson Classic P1000. The silver spine is a stock 2020 extrusion. The controller tray faces the arm, behind the pipette in this view. The top pilot attaches to the **underside** of the existing tool plate. Metal changer, cables and most fasteners are omitted.

[Parts and ordering](BUY.md) · [Wiring](WIRING.md) · [Controls and calibration](CONTROL.md) · [Assembly STEP](parked_assembly.step) · [Fit parameters](parameters.json) · [Print files](print/) · [Gauges](gauges/)

## What the design achieves

Leave the donor intact. Its existing spring maintains contact with the main slide during the working stroke. Its cone, seal, piston, cylinder and factory ejector stay together. One motor pushes the plunger directly. The second uses a short offset finger to press the eject button independently, including after a partial dispense. The separated approach preserves a manual baseline and allows a failed donor to be replaced. The cost is length and moving mass. There is no custom air path, printed piston or custom circuit board.

The robot turns the pipette tip down for use. Park without a disposable tip. The stored long axis points toward the elbow at the nozzle end. In this CAD frame X increases toward the motors, Y toward the wood and Z down toward the table. Origin is the center of the **tool mounting face**, 6 mm past the studio coupling reference. The overall untipped envelope extends from X −224 to +165.5 mm. Budget about 390 mm plus wiring. A tip with 80 mm added length would put the working end at X −304, Y 0, Z 74 mm before the rotation into coupling coordinates. Measure the actual seated tip. This is a preview datum only.

| Question | Model result and limit |
|---|---|
| Parking angle | The rail is clocked −8.64° about coupling Z. Using the December 3 taught dock and recorded folded Home, the two horizontal azimuths agree within 0.01° in the model. The parked axis is within 0.02° of level. Physical alignment is less certain. |
| Folded arm | [Static check](parking.json) gives 13.93 mm separating-plane clearance between visual arm surfaces and parked part envelopes, limited by the electronics space and base. This excludes wire loops, added electrical modules, bolt heads and movement. |
| Wood | The photo suggests a beam about 40 mm thick. Use 45 mm center-to-near-edge for layout, with a **35–65 mm sensitivity range**. A beam represented as a long slab from the mounting plane to 40 mm below it leaves 1/11/21/31 mm for edge distances 35/45/55/65 mm. The flange limits this check. A lower apron, plywood end cheek or taller beam can catch the nose, clamps or wiring. |
| Table | Lowest nominal part is 126 mm below coupling. A 135–155 mm height gives 9–29 mm clearance. The modeled coupling is 154.58 mm above the robot base datum. The base datum is not a survey of the tabletop. |
| Stroke | Clear envelopes in [validation.json](validation.json) cover 26 mm total main travel and 14 mm total eject travel including the 1.5 mm initial gaps. These are geometry reservations, **never command limits**. Both controls must reach their needed positions before these bounds and without bottoming. |
| Payload | Catalogue masses for the donor and two drives total 364 g. Add about 156 g for the metal tool plate and 24 g for the assumed male electrical module. Before counting the rail, prints, steel shafts, board or fasteners that is already 544 g. Allow roughly 0.9–1.2 kg assembled for planning. Weigh the real tool and measure its balance before modeling loads. The old 470 g INTEGRA estimate is unsuitable. |

A 13.93 mm projected gap is a single-pose model result, not a clearance guarantee. The full exchange, arm sweep, bent cable, clamps, fasteners, tip rack, wood cheeks and installed M8 orientation still require a physical check and a separate collision/load model before a powered trial. Do not run an existing bare-tool or INTEGRA trajectory with this assembly. The MK3S prints carry an unqualified load and the current wrist adapter is itself a prototype.

## Print first · unpowered fit only

Open [the MK3S fit plate](first_fit_MK3S.3mf) as three separate objects in PrusaSlicer. It contains geometry only. Select the MK3S profile and inspect supports before slicing. Use a standard 0.4 mm nozzle, 0.20 mm layers, correctly dried PETG and 100% scale in millimeters. PLA is suitable for checking shapes. Start with five perimeters, six top/bottom layers and 35% gyroid on functional parts, three perimeters on gauges. Use solid regions around fasteners. Verify bridging, layer orientation and support manually in PrusaSlicer. The supplied STL files are separated and pre-oriented. STEP parts use assembly coordinates. Never scale the whole file to change one bore.

1. Print [01 flange](print/01_flange.stl), [nose gauge](gauges/gauge_nose.stl) and [drive gauge](gauges/gauge_drive.stl). Support the underside of the flange around its raised rail shoe, leave bearing faces and bores clean, and ensure the pilot seats flat without force. Use a brim where the gauge foot is narrow. Verify actual screw projection on a bench. The Ø31.2 × 2.5 pilot fits the nominal Ø31.5 recess. The Ø6.4 index pocket is at radius 25, 5.5 mm deep. Only use a correctly seated locating pin. Preserve the metal-side indexing.
2. Use 240 mm of 20 mm square aluminum extrusion. Put coupling center **100 mm from the nozzle-side cut end**. Fit the gauges in the underside slot at 16 and 206 mm from that end using M5×10 and a T nut each. Their lower edges check the clamp and drive depths. They replace those parts during the test. Do not load the gauges.
3. Mock up the nose with a light dowel extending 124 mm past the nose end of the rail, 74 mm below the metal mounting face. Mark 25.5 mm of extra screw projection past the motor end of the rail. Tape a lightweight cardboard block on the arm side representing the board at X −95 to +9, Y −57 to −37, Z 40 to 83. Include the actual module and right-angle cable. Keep the plate, body and cable supported by hand, with power removed, while checking insertion along the complete holder slot and removal. Stop at resistance. Check all wood surfaces, not just its top edge.
4. Aim for at least 10 mm free space from stationary obstacles throughout this hand check as a prototype target. Record the closest point and leave margin for sag, routing, drift and manufacturing variation. If tight, reposition or re-clock the tool and re-check all the way through. Keep the commissioned robot settings untouched.

## Measure the donor before the fitted prints

Set the dial to 1,000 µL within its normal range and leave it there. Turn the eject button toward the bottom and the fixed finger rest toward the rail. Use the free plunger face as the axial reference. These are **starting assumptions** in [parameters.json](parameters.json). Measure with calipers and the donor unloaded.

| Geometry | Starting value | Adjustment |
|---|---:|---|
| Stations toward nozzle | 137, 85 mm | Slide the two saddles to straight fixed surfaces. Allow 18 mm width each. |
| Handle diameters at stations | 26, 30 mm | Bores include 1 mm radial room for liner. Fit only the stationary barrel. For strongly noncircular surfaces, revise the seat profile before loading. |
| Fixed hook rear offset, hook reach toward rail | 33, 26 mm | Move stop 06 along the slot. Require firm axial bearing on the root without tilting the donor. |
| Eject button axial setback, radial drop | 37, 21 mm | Changes part 09. A curved or angled button may need a shaped contact pad. |
| Free clearance at each button | 1.5 mm | Set independently at the retract reference. Measure both stop depths and eject travel separately. |

The reduced handle model omits the actual display, dial, moving ejector rail and fine contours. The two 15 mm underside slots in the straps are local reliefs. Verify that the entire ejection mechanism clears with and without tips. If the fixed finger rest cannot seat, the collar slips, or a moving surface is trapped, do not tighten harder. Revise only the relevant grip parts. Mark witness lines on the donor and rail for slip checks. Add positive restraint in both axial directions if the clamps cannot resist plunger force without deformation.

## Assemble on the bench

![Close view of direct plunger slide and the lower offset ejector](drive.png)

1. **Mount the flange.** Use four M6×16 caps on the Ø50 pattern. Preload screws and 1 mm washers from underneath before installing the rail, as the rail can trap the heads. The nominal thread projection is 16 − 10 − 1 = 5 mm. Verify the actual stack against the [TripleA tool part drawing](https://triplea-robotics.com/wp-content/uploads/TripleA-robotics_WINGMAN_Brochure.pdf) and stay within the 6.5 mm limit. Fit the rail to the flange with two M5×12 screws from the pilot side at X ±19 before mating to the metal. The M6 keys fit alongside the rail. Fit all required T nuts first.
2. **Fit clamps and stop.** Parts 02/03 and 04/05 pair up. Saddle locations are 23 and 75 mm from rail nose end. Bolt each saddle to the underside slot through the open jaw with one M5×10. Seat the M4 nuts in the flats above the ears. Fit the liners, donor and straps with M4×35 from below. Close the 3 mm split gaps evenly without distorting the body. The leading face of part 06 starts at 127 mm from rail nose end. Its bolt enters from below. Set it against the stationary finger rest for tip-pickup reaction.
3. **Fit the motor bridge.** Print 07 on the rail shoe with support under lateral arms and sensor fin. Dry-ream its four sockets for 4 mm shafts. Mount to the lower slot with two M5×12 screws before the motors. Its front face starts at 188 mm from rail nose end. Fit the two motors facing the donor with the eight M2.5×8 caps. Route leads clear of the moving screw ends. Bond four 75 mm rods parallel in the rear sockets with the back ends at X 105, front at X 30. Keep adhesive out of slides. Align using both loose sliders and let cure, unloaded.
4. **Fit slides.** Print 08 with its screw pocket up. Support the offset finger of 09 and keep the guide bores clear. Slide bores are nominally 4.32 mm. Confirm free movement without binding or significant rocking. Thread the unpowered motor screws through per the supplier instructions. Seat each screw against the blind floor in its slider. A tapped M3×0.5 radial hole takes a soft-point M3×5 set screw to prevent rotation and pullout. Check retention under load and reversals before fitting donor. The plain end belongs against the floor. Never force a screw past a stop. Protect projecting rear ends.
5. **Set sensing.** Fit the two 3×2 magnets flush on the negative Y side of the moving slides. Attach each Hall sensor to the inside of the stationary fin, head facing the matching magnet. Slots accept light retention ties. Check physical clearance, field polarity, cross-talk and trigger repeatability over the full range. Adjust before bonding. Use the same approach direction each time. These references establish position only after an explicit successful homing cycle.
6. **Tray.** Fit 10 to the open side of the rail using two M5×10 fasteners. Its mounting centers are 15 and 95 mm from the nozzle end. Use a 90 × 33 mm M3 hole pattern on perfboard. Reserve 104 × 43 × 20 mm for the populated board, including solder. Low-profile wiring may be needed. Check M8 bend and cable restraint with the plug installed. Keep the cables inside the verified envelope. [Electrical design](WIRING.md) covers the bench harness.
7. Remove the donor before checking motor direction, homing or stall behavior on a test fixture. Measure the actual button forces, mechanical compliance and stroke before setting limits. Keep fingers clear of the moving slides. Proceed with [bench qualification](CONTROL.md) before considering integrated operation.

## Rebuild

The complete project has the measured pose files, URDF, robot meshes and supplier tool-side STEP. They are used read-only. They are excluded from the standalone kit. The standalone build and print checks run without them, but the supplier check will show null and parking.py requires the project. Keep the arm off for CPU-intensive work. Run from this directory in a separate Python 3.12 environment with [requirements.txt](requirements.txt) installed.

```sh
python build.py
python plate.py
python verify.py
python parking.py
python preview.py
python test_flow.py
```

Rebuilding overwrites the exported parts and illustrations. Preserve a copy of the original parameters. After changing a station, also update its hand-gauge placement and fitting notes. The validation report checks closed printable meshes, STEP solids, sizes, nominal overlaps and actuator envelopes. It cannot validate the real donor, structural loads, cable fit or dose. No files here change Motion Studio, its controller or its stored calibrations.
