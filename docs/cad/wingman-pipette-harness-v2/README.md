# Wingman pipette harness v2 — reinforced fidelity-mesh prototype

**FAILED PHYSICAL FIT — do not reprint this revision.** The user reported
ejector-barrel interference, loose grip, and upward slipping during tip pickup.
The original geometric checks did not validate those behaviors. See the
[v3 redesign and fit gauges](../wingman-pipette-harness-v3-1mm/README.md). The content
below records the original v2 design, not a recommendation to use it.

This revision fits `fidelity_pipet_export.stl` at its original scale, replacing the
older estimated pipette contour. Two adjustable padded bands join an **85 mm
long support that hugs both sides and the rear**. The support extends toward
both the head and nozzle; the user confirmed the short lower taper is fixed
housing. A broad pedestal, **8 mm gussets**, and a **12 mm mounting flange**
spread the connection into the saddle.

![Assembly](assembly_preview.png)

The pipette axis is parallel to the Wingman mounting plane, so it is horizontal
when the coupling face is level. This is a geometric relationship, not a robot
pose command or a measured center-of-gravity balance.

## What changed

| Feature | Revised geometry |
| --- | --- |
| Reference shape | Supplied fidelity STL; no scaling or mirroring |
| Support length | 85 mm, extending beyond both clamp bands |
| Side/rear shell | 6 mm nominal section offset; open front above the bands |
| Mounting flange | Ø70 × 12 mm |
| Pedestal | Rounded profiles growing from 40 × 28 to 56 × 46 mm |
| Fore/aft gussets | 8 mm thick, joining the flange to the contoured saddle |
| Clamp bands | Two 10 mm bands, separated by 4 mm |
| Adjustment | Four M4 screws; 3 mm nominal split, 1 mm stop washers |
| Pads | Nominal 2 mm soft silicone; extra cavity relief at the lower taper |

![Reinforced bridge and side supports](reinforcement_views.png)

The bridge has about **1,553 mm² of net material at assembly Z = 28 mm**, compared
with 336 mm² in v1: approximately **4.6 times the section area** at that plane.
The comparison subtracts holes and uses a 0.05 mm slab. It is not a strength
multiplier, FEA result, or load rating. Printed layer adhesion, fastener bearing,
creep, pad friction, housing compression and docking loads remain untested.

## Placement and ejector access

All source-Z values below refer to coordinates in the supplied STL, **not distance
from the nozzle**. This STL spans Z = −16.953 to 185.447 mm and includes the head,
handle and short lower taper; it does not include the entire old model's nozzle.

- Clamp bands: source Z = **27–37 mm** and **41–51 mm**.
- Side/rear support: source Z = **5–90 mm**, extending 22 mm below the lower band
  toward the nozzle and 39 mm above the upper band toward the head.
- Protected front corridor: source Z ≥ **55 mm**, assembly Y ≥ **8 mm**, and
  assembly Z between −28 and +28 mm. The main saddle is cut back a further 2 mm
  around that corridor. The extended side/rear shells end at assembly Y = 5 mm.
- The screen/control face, head and top remain uncovered. The front opening
  continues alongside the ejector rather than placing an upper collar across it.

![Placement coordinates](placement_reference.png)

The supplied photo suggests about 10 mm of remaining visible button travel.
The design reserves **20 mm downward travel**, plus approximately 5–7 mm of
registration allowance from the estimated button lower edge near source Z =
80–82 mm. The visible track is not proof of the actual mechanical stop. The
new mesh improves the housing contour but still does not establish the mechanism's
complete swept volume. The earlier photo evidence remains in
`../wingman-pipette-harness-v1/ejector_clearance_evidence.json`.

![Front clearance and placement](clearance_views.png)

CAD checks show no intersection between the reserved corridor and either printed
part, the tool-side Wingman, or its specified M6 hardware. **Confirm the entire
ejector stroke on the real pipette with the harness detached from the robot.**
Also check finger access, navigation/run controls and any lower moving sleeve
that is absent from the supplied mesh.

## Adjustable fit and liners

The rigid cavity has a nominal 2 mm planar allowance. An additional 0.7 mm relief
is applied through source Z = 20 mm, tapering to zero at Z = 26 mm. The outer
surface receives the same relief to preserve the surrounding wall thickness.
This compensates for the difference between planar and normal clearance on the
steep lower taper. The smallest sampled distance from the supplied mesh to the
rigid parts is **1.83 mm**, across all 2,071 source vertices in the support span;
this is a sampled result, not a certified continuous minimum.

Start with 2 mm soft silicone sheet. Cut four band half-liners about 8 mm wide,
then trim their lengths to the actual inside arcs. Fit separate small patches
along the rear/side extensions: approximately 37 mm long above the bands and
20 mm long below them. Segment patches around compound curvature; do not overlap
liners or obstruct the split, holes, controls or front corridor. Include adhesive
thickness in the fit. The rendering's dark liners are illustrative envelopes,
not flattened cutting patterns or print files.

Place a 1 mm stop washer between each pair of clamp ears. This limits nominal
closure from 3 mm to 1 mm; it does not guarantee a ±2 mm fit range or limit the
force if screws are overtightened. Tighten alternately, keeping the two parts
approximately parallel. Adjust pad thickness if the fit is loose at the stop or
too tight before it. Stop if the casing deforms, controls bind, or rigid plastic
contacts the housing. No clamp torque has been established.

## Mounting hardware and assembly

The interface retains four Ø6.6 mm holes on a Ø50 mm bolt circle, a Ø31.2 × 2.5 mm
male pilot, and a Ø6.2 × 5 mm locating-pin recess at assembly X = 0, Y = 25 mm.
The mating flange surface is assembly Z = 48 mm. Verify flat seating and actual
pilot/pin depths without forcing them.

Use four **M6 × 16 socket-head screws** with **measured 1.0 mm washers/shims**,
6.4 mm ID and at most 12 mm OD. The Ø12.8 access bores end 2 mm into the 12 mm
flange, leaving a **10 mm bolt stack**. Nominal threaded insertion is therefore
`16 − 10 − 1 = 5 mm`; the retained Wingman drawing specifies 6.5 mm maximum.
Measure the actual screw length, remaining stack and washer thickness; do not
calculate insertion using the full 12 mm flange thickness. Avoid bottoming out.

The clamps use four **M4 × 25 socket-head screws**, four standard full M4 nuts
(nominal 7 mm across flats × 3.2 mm thick), four head washers at most 9 mm OD ×
0.8 mm thick, and four 1 mm gap-stop washers at most 9 mm OD. Nut pockets are
7.3 mm across flats. Inspect nut engagement and screw protrusion after adjustment.

![Exploded assembly](exploded_preview.png)

1. Print `fit_test_upper.stl` and `fit_test_lower.stl` first, at 100% millimeter
   scale. They reproduce the lower band. Fit it at source Z = 27–37 mm using the
   new mesh as the placement reference and the intended pads.
2. Print the full saddle and cradle after the band fit passes. A starting setup
   for dimensional trials is 0.2 mm layers, six walls and dense infill. PLA can
   check fit; neither it nor another material is qualified here for sustained
   robot loads. Inspect layer direction and slicer support at the bridge and ears.
3. A starting saddle orientation puts the mounting face toward the bed, with the
   pilot downward. It requires support around the 2.5 mm pilot, overhangs and
   bores. The cradle can stand on its nozzleward axial end; inspect overhangs and
   horizontal screw holes. These orientations have not been strength-tested.
   Remove support fully from seating faces, pad surfaces and fastener access.
4. Insert the M4 nuts, fit the locating pin, and fasten the detached metal
   Wingman to the empty saddle. The access bores allow a Ø12 mm mounting-tool
   envelope. Fit these screws **before installing the pipette**.
5. Add segmented liners and the pipette, then the lower cradle, gap stops,
   head washers and M4 screws. Tighten gently and evenly. Check the whole ejector
   stroke and all controls before checking retention by hand over a padded bench.

This is a **reinforced geometry prototype**, with no assigned payload rating.
Physical fit, grip, creep and dynamic docking are unverified. The arm-side
changer, holder, optional cabling and missing nozzle components are outside the
clearance checks. The robot's bare-Wingman payload and collision model do not
include this harness. These files neither install runtime geometry nor operate
hardware.

## Files, verification and rebuild

Print only `reinforced_saddle_PROTOTYPE.stl` and `wraparound_cradle_PROTOTYPE.stl`
for the full harness. Both also have STEP files. `harness_assembly.step` contains
the two accessory solids in assembly coordinates. Wingman, pipette and fasteners
in the previews are references; the supplied pipette surface is shown without
inventing a screen texture or extending its missing nozzle.

`parameters.json` records the design inputs. `validation.json` records source
hashes, valid single-solid CAD and closed consistent STL checks, zero intersections
with the full-resolution pipette and supplier STEP, screw-tool access, front
corridor checks, sampled clearance and net bridge sections. `manifest.sha256`
identifies the delivered files. `bill_of_materials.csv` lists the hardware.

The source transformation is:

```text
assembly X = source Z − 39     (along pipette)
assembly Y = source X − 1      (toward controls/front)
assembly Z = source Y − 0.7    (toward Wingman)
```

The original supplied mesh is retained unchanged in `references/`. STL units are
assumed to be millimeters, with scale 1.0. Confirm dimensions physically before
printing full parts. The former estimated model is not used for the new contour.

Rebuilding requires this repository layout: v2 reuses geometric helpers and
`parameters.json` from `../wingman-pipette-harness-v1/`; verification also reads
its `saddle_PROTOTYPE.step` for the section comparison. Retain the original
Wingman STL under `../triplea-wingman/stl/` and supplier STEP under
`../triplea-wingman/source/8412/8412/8412.STEP`, with their existing license.
The downloadable archive contains the v2 deliverables; it does not replace those
repository dependencies. Printing or opening the supplied STEP needs no rebuild.

Use an isolated CAD Python environment, separate from the live controller;
versions are recorded in `requirements-cad.txt`:

```sh
python build_harness.py
python verify_harness.py
```

Both default to the packaged fidelity STL and accept `--pipette PATH`. Build
intermediates go under `.runtime/analysis/pipette-harness-v2`. Run verification
after rebuilding because the builder resets the geometry-check report.
