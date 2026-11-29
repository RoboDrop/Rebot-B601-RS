# Rebot J6 to WINGMAN adapter — v1 prototype

This new adapter connects the bare Rebot B601-RS J6 RobStride 00 rotating output to the TripleA WINGMAN WM1-P-01-01-01 robot-side changer. It is a **PLA fit-check prototype**. CAD validity and closed meshes have been checked; physical fit, tightening torque, payload capacity, and repeatability have not been validated. Metal nuts provide durable threads, but clamping loads still pass through PLA.

The adapter is Ø74 × 16 mm, with a Ø34 mm wrist contact pad, 2 mm clearance under the outer plate, and a Ø12 mm central opening. The six recessed M3 mounting holes are on Ø27 mm PCD. The four M6 changer holes are on Ø50 mm PCD. The WINGMAN pilot socket is Ø31.9 × 2.8 mm deep with a 0.5 mm entry chamfer; the index-pin pocket is Ø6.3 × 4.5 mm deep. The counterbores intentionally interrupt portions of the pilot socket wall.

The retained interface is the **rotating J6 output flange**. Remove the gripper, gripper motor J7, and both stock gripper connector pieces (`2-M6-ROTOR` and `2-M7-STATOR`). J6 remains installed. Its six M3 output holes on Ø27 mm PCD are distinct from the stationary motor-case holes on Ø50 mm PCD. Mounting to the case would prevent the tool from following J6 rotation.

Print the two coupons before the full adapter, importing every STL at **100% scale in millimeters**:

| File | Purpose |
| --- | --- |
| `fit_coupon_RS00_wrist.stl` | Ø34 × 4 mm ring: check contact footprint, six M3 holes, central clearance, and screw insertion. |
| `fit_coupon_WINGMAN.stl` | Ø65 × 6 mm plate: check the WINGMAN pilot, index pin, and four M6 hole locations. Hand-fit only; it has no nut pockets. |
| `rebot_wingman_adapter_v1_PROTOTYPE.stl` | Full adapter, after both coupon checks pass. |

For the wrist coupon, confirm the actual rotating flange is approximately Ø35 mm, with six M3 holes on Ø27 mm PCD and no protruding center. With the listed washers and M3 × 8 screws, the 4 mm coupon reproduces the adapter's nominal **3.5 mm screw insertion**. The manufacturer specifies 5 mm blind thread depth; verify actual screw protrusion and stop if a screw bottoms before the coupon seats. Do not force a mismatched pattern.

For the WINGMAN coupon, confirm the Ø31.5 mm male pilot projects 2.5 mm and the supplied Ø6 × 10 mm dowel, installed in the changer, projects approximately 3.5 mm. The coupon must seat flat without forcing the pilot or bottoming the pin. Check all four holes align. If either coupon differs from the hardware, record caliper measurements and an exposed-wrist photo before revising `parameters.json`; do not compensate by distorting the print.

These are starting slicer settings for the PLA prototype, not a structural qualification:

| Setting | Starting value |
| --- | --- |
| Nozzle / layer height | 0.4 mm / 0.2 mm |
| Perimeters | 6 |
| Top / bottom solid layers | 8 / 8 |
| Infill | 100% |
| Full-adapter orientation | Ø34 contact pad down; WINGMAN pilot socket up |
| Supports | Build-plate supports under the relieved outer annulus and rear-open nut pockets |
| Coupons | Flat face down, recesses up; normally no supports |

Use the filament maker's PLA temperature settings. Remove support completely from the nut seating roofs and outer underside. Keep the wrist contact pad flat; remove brim and isolated burrs without sanding away the contact face or enlarging the pilot socket indiscriminately. Check the nut fit before assembly.

Hardware is listed in `bill_of_materials.csv`: six M3 × 8 ISO 4762 socket-head screws, six ISO 7089 M3 washers (3.2 mm ID, 7 mm OD, 0.5 mm thick), four M6 × 20 ISO 10642 countersunk screws, four ISO 4032 M6 nuts (10 mm across flats, nominal 5.2 mm thick), and the existing WINGMAN Ø6 h6 × 10 mm dowel. The supplied WINGMAN M6 × 12 screws are too short for this adapter.

Assembly sequence:

1. Disconnect robot power and support the arm before removing the gripper assembly and stock connectors. Verify the exposed J6 interface using the wrist coupon.
2. Load all four M6 nuts into the rear hex pockets. These prevent rotation but are open at the rear; retain the nuts temporarily with small tape tabs away from the central contact pad.
3. Seat the adapter on the rotating output flange. Install the six M3 × 8 screws and washers through the recessed counterbores. Tighten evenly and gently; no tightening torque has been established for this print. Do not apply a metal-flange torque specification to PLA.
4. Confirm the M3 heads sit below the WINGMAN pilot: their nominal top is z = 7.5 mm, while the installed pilot bottom is z = 13.5 mm. Here z = 0 is the J6 output mounting face.
5. Fit the WINGMAN dowel and pilot, then insert the four M6 × 20 countersunk screws **from the coupling side of the changer** into the rear nuts. Their nominal tips end at z = 1.9 mm; inspect actual protrusion and ensure the nuts fully seat and the tips clear the wrist. The changer must seat flat without being pulled into position by the screws.
6. Check stationary-housing, connector, and cable clearance before enabling motion. The modeled connector collar has approximately 6.6 mm radial clearance from the adapter edge; the selected cable and its bend can extend farther toward the wrist. Validate the complete cable envelope over the intended wrist range.

This work has not updated the robot application's geometry or configuration. Before robot operation, update the collision model, TCP, payload, and center of mass for the actual tool. A light pipette does not establish capacity for the gripper/motor assembly or for automatic docking forces. Begin with supported fit and clearance checks; loaded operation and automatic tool changes require separate validation.

Editable geometry is in `parameters.json` and `build_adapter.py`; STEP versions accompany all three STL files. The builder requires `cadquery-ocp` and `numpy`; run `python build_adapter.py` in an environment with the packages in `requirements-cad.txt`. `render_preview.py` additionally uses Pillow and the original robot/WINGMAN meshes in this project checkout. The ready-made PNG previews do not require those dependencies.

`validation.json` records valid single solids and closed manifold meshes. `fit_check.json` records clearance checks against the WINGMAN and nominal fasteners; the electrical-module overlap is numerical residue below 0.00001 mm³. `wrist_fit_check.json` checks separation from the existing nominal J6 motor mesh. These checks do not test the surrounding wrist fork, wiring, motion or physical loading. Reference measurements are under `references/`; any proposed adapter allowances in reference notes are superseded by the current parameters. Supplier licenses in that folder concern the reference models and illustrations; the adapter is newly constructed geometry.

Sources: [RobStride 00 mounting drawing, manual page 8](https://github.com/RobStride/Product_Information/blob/main/Product%20Literature/CAN2.0/RS00/RS00User%20Manual260713.pdf), [official Rebot rotor connector CAD](https://github.com/Seeed-Projects/reBot-DevArm/blob/main/hardware/reBot_B601_RS/Metal_Parts/2-M6-ROTOR.step), [official Rebot stator connector CAD](https://github.com/Seeed-Projects/reBot-DevArm/blob/main/hardware/reBot_B601_RS/Metal_Parts/2-M7-STATOR.step), [WINGMAN drawings E-3, E-9 and F-2](https://triplea-robotics.com/wp-content/uploads/TripleA-robotics_WINGMAN_Brochure.pdf), and [WINGMAN installation guide §6.3](https://triplea-robotics.com/wp-content/uploads/TripleA-robotics_WINGMAN_User-Guide.pdf).
