# Rebot to WINGMAN adapter — v2 prototype

V2 attaches the WINGMAN WM1-P-01-01-01 robot-side changer to the **existing metal motor-to-motor connector on the arm**. The metal `2-M6-ROTOR` stays on J6. The gripper, J7 motor, and their metal `2-M7-STATOR` receiver are removed together by releasing the three radial connector screws. The printed adapter replaces that female receiver. **No J6 or J7 motor mounting screws need to be removed.**

This is a PLA fit-check prototype. Dimensions are derived from published CAD and drawings; the user's hardware has not been measured. No structural analysis, physical load test, tightening-torque rating, payload rating, or repeatability qualification has been performed. The previous direct-motor v1 design is retained as history; use the v2 files for this mounting method.

The exported adapter and fit-test piece each pass single-solid CAD and closed-manifold STL checks. The adapter has no positive-volume interference with the retained metal rotor or WINGMAN in the nominal CAD assembly, and its minimum clearance to the nominal motor mesh is approximately 0.67 mm. All four nut insertion paths clear the adapter; the electrical module must be fitted afterward. These geometric checks are recorded in `validation.json`, `connector_fit_check.json`, and `wingman_fit_check.json`; they do not establish printed strength or actual hardware fit.

| File | Purpose |
| --- | --- |
| `connector_fit_test.stl` / `.step` | Small fit-test piece, previously called a coupon. Print this first to check the retained connector, keys, seating, and radial screws. |
| `rebot_wingman_adapter_v2_PROTOTYPE.stl` / `.step` | Full adapter after the fit test passes. |
| `adapter_preview.png`, `assembly_preview.png` | Orientation and assembly references. |
| `dimensions.svg` | Dimensioned model reference. |
| `parameters.json`, `build_adapter.py` | Editable parameters and reproducible geometry. |
| `bill_of_materials.csv` | Printed parts and hardware. |

The receiver barrel is Ø56.8 mm, the flange is Ø74 mm, and the printed part is 22.2 mm tall. The socket is 6.2 mm deep, with a **Ø36.2 mm circular mouth relief for its first 1 mm** and 5.2 mm of keyed engagement above that. This relief clears the motor's Ø35 mm output disk; the fit-test piece includes the same feature. In the installed wrist frame, the socket seats on the retained rotor's face at z = 6 mm, the adapter's rear is z = −0.2 mm, and its WINGMAN mounting face is z = 22 mm. Three radial screw axes are at local z = 3.2 mm, corresponding to wrist z = 3 mm. The central clearance is Ø14 mm. The socket follows the asymmetric rotor keys with printable clearance; it is not a plain circular clamp.

**Print and fit first.** Import the STL at 100% scale in millimeters. Starting settings for the PLA prototype are a 0.4 mm nozzle, 0.2 mm layers, six perimeters, eight top/bottom layers, and 100% infill, using the filament maker's temperature settings. Put the rear face, local z = 0, on the bed with the WINGMAN face upward.

Use supports inside the rear socket and beneath the flange overhang. The side-entry nut tunnels have a 10.4 mm-wide roof: use a suitable bridge setting or removable support accessible through their side openings. Build-plate-only support cannot reach those roofs through their solid floors. Remove all support and burrs from seating surfaces, radial passages, and nut tunnels; preserve the modeled keys and flat seating faces.

With robot power disconnected and the arm supported, release the three radial screws and remove the gripper/J7 assembly with its metal receiver still attached. Leave the motor-face screw groups untouched. Hand-fit `connector_fit_test` onto the retained metal rotor in the keyed orientation. It must seat fully, align all three radial screws, and clear the stationary motor housing. Do not use the screws to pull a misfitting socket into place. If it fails, record the actual connector dimensions and exposed-interface photos before revising the model.

The radial fastener choice is **three M3 × 10 ISO 4762 socket-head screws**, measured under the head, with **three small-series M3 washers, 3.2 mm ID × 6 mm OD × 0.5 mm thick** (ISO 7092 / DIN 433). The model gives approximately 4 mm engagement into the existing metal connector with these washers. Verify the actual existing screw lengths before reusing them. The 7 mm-OD washers specified for v1 do not fit v2's Ø6.4 mm radial counterbores.

For the WINGMAN, use four **M6 × 20 ISO 10642 countersunk screws**, four full M6 hex nuts, and the supplied Ø6 h6 × 10 mm locating dowel. The nuts should be 10 mm across flats; the model allows nominal 5.2 mm nut thickness in 5.6 mm-high tunnels. Measure the actual nuts, including DIN 934 variants. The changer's supplied M6 × 12 screws are too short for this adapter.

Assemble the full print in this order:

1. Check the print against the successful fit-test piece. Verify all three radial screw passages and all four nut tunnels are clear.
2. Seat the receiver on the retained rotor. Install the three M3 × 10 screws and small washers. Tighten evenly and gently, checking seating and housing clearance. No torque value is established for PLA; normal metal-joint torque values do not qualify this print.
3. **Insert all four M6 nuts before mounting the WINGMAN and electrical module.** The module blocks the insertion path for one nut once installed. Slide the nuts into their side-entry tunnels, with flats parallel to the channel walls. Confirm each reaches its seat. The pockets limit nut rotation but remain open at the side; hold the nuts in place until their bolts engage.
4. Fit the WINGMAN pilot and locating dowel. Insert the M6 × 20 screws from the changer's coupling side into the nuts. The changer must seat flat without force. Nominal M6 tips end at local z = 8.1 mm, 0.9 mm above the clearance-hole bottom; inspect actual screw protrusion before tightening.
5. Connect the electrical cable last. Check connector, cable, and stationary-housing clearance across the intended wrist range before enabling motion. The cable can occupy more space than the bare pass-through module.

Metal fasteners retain their threads, but the receiver's clamping and bearing loads still pass through PLA. Begin with supported fit and clearance checks. Neither a light pipette nor a successful hand fit establishes capacity for the gripper/motor assembly or automatic docking forces. The robot application's tool geometry, collision model, TCP, payload, and center of mass have not been updated by this design work and must match the installed assembly before operation.

To regenerate the geometry, retain **both v1 and v2 directories** in their current sibling arrangement: the v2 builder imports shared geometry helpers from v1. The builder requires `cadquery-ocp` and `numpy`. The static previews were generated separately using `Pillow`; the preview-generation script is not included. Printed use of the supplied STL does not require running any scripts. Check `parameters.json` for the current dimensions; preview images are explanatory, not manufacturing drawings.

Sources: official Rebot [retained rotor CAD](https://github.com/Seeed-Projects/reBot-DevArm/blob/main/hardware/reBot_B601_RS/Metal_Parts/2-M6-ROTOR.step) and [original receiver CAD](https://github.com/Seeed-Projects/reBot-DevArm/blob/main/hardware/reBot_B601_RS/Metal_Parts/2-M7-STATOR.step); [WINGMAN drawings E-3, E-9 and F-2](https://triplea-robotics.com/wp-content/uploads/TripleA-robotics_WINGMAN_Brochure.pdf) and [installation guide §6.3](https://triplea-robotics.com/wp-content/uploads/TripleA-robotics_WINGMAN_User-Guide.pdf); [small-series M3 washer dimensions](https://www.accu.co.uk/metric-flat-washers/404942-HRDW-M3-A4-BL).
