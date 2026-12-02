# Pipette harness v3 — 1 mm per side — check fit first, no separate liners

This redesign responds to the failed v2 print: lower supports interfered with
ejector motion, the liner-dependent grip was loose without liners, and there
was no positive restraint for tip-pickup forces. **Do not reprint v2.**

![Revised geometry](redesign_preview.png)

## Changes

- **Lower extension and old lower clamp removed.** The lowest housing contact
  moves from source Z = 27 to Z = 40 mm. The extended shell previously reached
  Z = 5 mm. A 60 × 60 mm region around the axis below Z = 40 is left empty.
- **No silicone, foam, TPU or separate liners.** Nominal radial clearance is
  1.0 mm per side (2.0 mm across opposing surfaces), as requested. This is
  larger than the original v3 clearance of 0.45 mm per side. The split shells close through screw adjustment.
- **Rear mechanical stop.** The split shell surrounds the rear finger rest
  and follows its narrowing headward surface. This surface is intended to bear
  against upward pipette movement during tip pickup. It leaves the front
  controls and the very top uncovered; it does occupy the finger-rest area.
  The narrow projecting tip has a relief opening; bearing is intended near
  the broader root/headward surface instead of loading that tip.
- **Reinforced Wingman connection retained.** Ø70 × 12 mm flange and thick
  gussets connect to the fixed-body support, without the former lower arms.

All source-Z dimensions use coordinates in `fidelity_pipet_export.stl`, not
distance from the nozzle. Assembly X = source Z − 39, Y = source X − 1,
Z = source Y − 0.7. There is no model scaling.

## Print these two small parts first

1. `fit_gauge_upper.stl`
2. `fit_gauge_lower.stl`

These have 2 mm shell walls, the same housing contact contours as the full
harness, and the same three clamp screw locations. They omit the heavy Wingman
mount. Use ordinary rigid filament; no extra liner material is required. Print
at 100% scale in millimeters. Use slicer time estimates, not an assumed duration.
The files retain assembly coordinates; arrange/place on face in the slicer.
Inspect supports for curved shells, ears and horizontal holes. The thin shells
are **fit gauges only**, not load-bearing robot mounts.

Use three M4 × 25 screws with three full M4 nuts and the existing head washers
(maximum 9 mm OD × 0.8 mm thick), if those match the original hardware. Two
screws close the lower band; the third closes the rear capture. The nominal split
is 3 mm. Tighten evenly only until secure. Do not force the shells together or
compress the pipette casing. A fit that binds, needs heavy torque or leaves
the finger rest misregistered is a failed gauge check.

With the assembly off the robot:

1. Check that the fixed rear finger rest seats inside its pocket without force.
2. Operate the ejector through its full stroke and return. Watch the lower
   barrel as well as the button. Neither may touch the gauge.
3. Check the screen, controls and top access.
4. Push the pipette gently toward its head relative to the gauge: the rear
   shoulder should catch it. Confirm the rest is fixed and does not flex or
   detach. This checks engagement, not tip-pickup load capacity.

The user could not determine whether the old barrel reached the clamp band.
The new Z = 40 boundary is a deliberately raised candidate, **not a measured
limit of ejector travel**. If the gauge interferes, report the contact location
before printing the full parts. No claim of physical clearance is made from
the stationary STL.

## Full harness after the gauge passes

- `saddle_CHECK_FIT_FIRST.stl`
- `rear_capture_cradle_CHECK_FIT_FIRST.stl`

Matching STEP files and `harness_assembly.step` are included. Use the same three
M4 clamp screws and nuts. The fourth original clamp screw is unused. No separate
gap-stop washers are required for v3; tighten to fit, never to hard closure.

The Wingman mount still uses four M6 × 16 screws with measured 1 mm washers,
maximum 12 mm OD. A 2 mm counterbore in the 12 mm flange leaves a 10 mm stack:
nominal threaded insertion is 16 − 10 − 1 = 5 mm, below the retained drawing's
6.5 mm maximum. Verify actual stack and no screw bottoming. Fit the metal
Wingman to the empty saddle before fitting the pipette. Reuse the locating pin
only if it seats flat without force.

Physical grip, finger-rest load capacity, printed strength and docking loads
remain untested. A positive geometric stop does not establish a load rating.
The thin gauges are not substitutes for the full harness. This design remains
offline CAD: it is not installed in the robot collision/payload model.

## Rebuild and records

`parameters.json`, `build_harness.py`, and `verify_harness.py` define this revision.
The builder reuses geometric helpers from sibling v1/v2 folders and the fidelity
reference in v2; supplier Wingman STL/STEP remain in `../triplea-wingman/`.
Use the isolated CAD environment and v2's `requirements-cad.txt`, not the robot
controller environment:

```sh
python build_harness.py
python verify_harness.py
```

`validation.json` records mesh integrity, interference checks, the assumed
mechanism exclusion regions, and a translated rear-hook engagement check.
These are geometric tests, not tests of the real pipette mechanism.

The delivered geometry passes these checks: zero nominal intersections with
the full-resolution pipette and supplier tool-side STEP; zero printed-part
overlap; empty defined front/barrel regions; clear M4/M6 access; closed,
single-volume meshes for all four parts. The modeled rear hook begins
intersecting its retainer during the headward-shift check, demonstrating the
intended positive-stop geometry. This does not establish strength or actual fit.
