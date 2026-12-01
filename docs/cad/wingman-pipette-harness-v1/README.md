# Wingman pipette harness — side-support fit prototype

Two screw-adjusted padded bands secure the lower fixed handle. Contoured padded
cheeks extend up both sides to resist rocking and twisting, leaving an open
channel in front of the ejector. The existing metal **WM1-P-02-01-01 tool-side**
mounts above one side; with its coupling face level, the pipette axis is horizontal.

![Assembly](assembly_preview.png)

**Use this revised geometry.** The initial 155–167 mm upper band was rejected
after the supplied photo showed that it could overlap the ejector track. The
stationary pipette STL alone cannot establish moving-button clearance.

## Ejector clearance check

The photo is registered to the **seam between the fixed lower handle and the
collar below it**, rather than tape zero or total pipette length. In the model
that datum is approximately 113 mm from the bare nozzle.

| Photo-derived estimate | Distance |
| --- | --- |
| Pictured button's lower edge above the seam | About 58 mm |
| Visible track's lower end above the seam | About 48 mm |
| Visible remaining downward travel | About 10 mm |
| Initial upper band's likely overlap with track end | About 6 mm |

Allow about ±3 mm on the landmark readings, plus unmeasured perspective and
model-registration error. These are estimates, **not a measured stroke rating**.
A visible track does not prove the mechanical stop or every part's swept volume.
The manufacturer's [parts diagram and single-channel assembly instructions](https://www.integra-biosciences.com/sites/default/files/900-00002-00_V05_OI_VIAFLO_Pipettes_EN.pdf)
(pages 10, 44–45) distinguish the lower ejector sleeve from the handle. They do
not provide a numeric button stroke in the inspected sections.

The revised front exclusion corridor starts **32 mm above the seam** (model
z = 145 mm), reserving **20 mm downward motion from the pictured button**, plus
approximately **6 mm additional registration allowance**. Both clamp bands end
below that corridor. The side cheeks stay behind it; the Wingman, flange and
specified mounting fasteners stay outside it. Solid-intersection checks against
this deliberately enlarged corridor pass. Check full button travel on the actual
pipette with the harness detached from the robot before use.

![Photo-based clearance estimate](ejector_photo_check.png)

Exact pixel landmarks, source-photo hash, assumptions and old-band comparison are
recorded in `ejector_clearance_evidence.json`. The full-resolution original photo
is not redistributed in the CAD archive.

## Geometry and adjustable grip

- **Band 1: 117–127 mm; band 2: 131–141 mm** from the model nozzle. Each is
  10 mm wide, separated by 4 mm. On the real pipette, these correspond to
  approximately **4–14 mm and 18–28 mm above the fixed-handle seam**. Keep the
  collars off the moving lower sleeve. The upper edge is about 20 mm below the
  estimated track endpoint, and 4 mm below the conservative exclusion corridor.
- **Mount center: 129 mm** from the nozzle, 8.5 mm toward the nozzle from the
  275 mm model's length midpoint. This is not a measured center of gravity.
- **Side cheeks: 60 mm long**, spanning model 117–177 mm. They follow the two
  lateral surfaces with soft-liner allowance, rather than bridging across the
  front control face. One cheek belongs to the main saddle and the other joins
  both lower clamp halves into one removable cradle.
- **2 mm nominal rigid clearance per side** accommodates soft liners. The
  model is approximate; change pad thickness to match the real housing.
- **Four M4 screws**, one on each side of each band, close nominal **3 mm ear
  gaps**. Place 1 mm stop washers between the ears to limit closure to 2 mm.
  This is jaw travel, not a guaranteed ±2 mm fit range in every direction.
  Do not tighten until the hard shell contacts or distorts the pipette.

Start with 2 mm soft silicone sheet. For band 1 cut two strips about
**8 × 48 mm**; for band 2, two about **8 × 50 mm**. Trim to the actual inside
arcs, leaving the split and holes clear. For the side extensions use two strips
about **12 × 34 mm**, located between model z = 142 and 176 mm. These extension
pads must **not overlap** the band liners. Thin removable adhesive can retain
pads; include its thickness in the fit. The short 4 mm bridge between bands may
remain unlined. Rendering liners are illustrative envelopes, not TPU print files.

Tighten screws alternately and gently while keeping the cradle approximately
parallel to the saddle. The four screws control two bands; the lower cheek links
those bands, so their adjustments are coupled. Confirm resistance to hand-applied
axial pull, twist and rocking. Stop if controls bind, the casing deforms, or the
pads bottom out. No clamp torque or load rating has been established.

## Wingman attachment

The independent accessory flange is **Ø66 × 10 mm**, with four **Ø6.6 mm** holes
on a **Ø50 mm** circle. A **Ø31.2 × 2.5 mm male pilot** enters the tool-side's
Ø31.5 recess. The **Ø6.2 × 5 mm** locating hole accepts half of a nominal
Ø6 × 10 mm pin. Verify the actual recess depths and flat seating without force.

Use four **M6 × 16 socket-head screws**, each with a **measured 1.0 mm washer/shim**,
6.4 mm ID and no more than 12 mm OD. The nominal insertion is **5 mm**; the
manufacturer's drawing limits insertion to **6.5 mm maximum**. Measure:
`actual screw length − actual flange thickness − actual washer thickness`.
Do not assume a standard washer is 1 mm thick or let a screw bottom out.

The diagonal screw layout leaves **Ø10 mm head/driver access** past the bands in
the empty saddle. Feed the larger washers into the space above the bands from
the side. Attach the metal Wingman **before installing the pipette**.
The Wingman mounting face is 46 mm from the nominal pipette axis; the reference
coupling face is 22 mm farther out. Neither dimension automatically sets a robot
pose. The recorded robot Home has about 0.74° face tilt; this CAD leaves it unchanged.

Clamp hardware: four **M4 × 25 socket-head screws**, four full M4 nuts
(7 mm AF × nominal 3.2 mm thick), four head washers (maximum 9 mm OD × 0.8 mm
thick), and four split-gap stop washers (maximum 9 mm OD × 1 mm thick).
Top-loading nut pockets are 7.3 mm AF. At the nominal gap the screws project
about 1.5 mm beyond the nuts; check engagement after adjusting the real fit.

## Print and fit

1. Print `fit_test_upper.stl` and `fit_test_lower.stl` first. They reproduce the
   lower band, including holes and nut pockets. Put a flat axial end face on
   the bed; check the slicer support/bridging for the horizontal screw holes.
   Test at **4–14 mm above the fixed-handle seam** with the intended pads.
2. Print `saddle_PROTOTYPE.stl` and `lower_cradle_PROTOTYPE.stl` only after the
   fit test passes. A starting fit-prototype setup is 0.2 mm layers, six walls,
   and dense infill. PLA can check dimensions; sustained clamp creep and final
   material strength remain unqualified.
3. For the main saddle, orient the Wingman face downward with the pilot toward
   the bed. **Support is required under the flange around the 2.5 mm pilot and
   other overhangs.** Remove all support from its flat seating face. Put the
   lower cradle's nozzle-side axial end on the bed so its length grows upward;
   inspect support for the band projections and horizontal holes. These are
   slicer starting orientations, not tested strength prescriptions.
4. Load the M4 nuts, attach the detached metal Wingman with its measured screw
   stack, and fit the liners. Position the pipette by the fixed-handle seam.
   Install the lower cradle, M4 head washers/screws and gap-stop washers.
5. Check the **entire ejector stroke**, including any moving lower sleeve,
   the screen, run/navigation controls, top connector, and hand access. Check
   retention over a padded bench with the assembly supported. The photo cannot
   validate contact pressure, the actual hard stop, or side protrusions.

This is a **fit prototype**. Physical fit, grip strength, shell compression,
printed creep and dynamic docking have not been tested. No payload rating is
assigned. The arm-side changer, holder and optional electrical/cable accessories
are not included in the clearance check. The robot's bare-Wingman collision model
and payload do not include this harness. No hardware operation or runtime asset
installation is performed by these scripts.

## Files and rebuild

| File | Purpose |
| --- | --- |
| `saddle_PROTOTYPE.stl` / `.step` | Main saddle, mounting flange and one side cheek |
| `lower_cradle_PROTOTYPE.stl` / `.step` | Both lower clamp halves joined by the other cheek |
| `fit_test_upper.stl`, `fit_test_lower.stl` / `.step` | Lower-band fit test |
| `harness_assembly.step` | Two separate accessory solids in assembly coordinates |
| `assembly_preview.png`, `clearance_views.png`, `exploded_preview.png` | Orientation and assembly views |
| `ejector_photo_check.png`, `ejector_clearance_evidence.json` | Photo-based motion clearance evidence |
| `dimensions.svg` | Dimensioned schematic; STEP geometry is authoritative |
| `parameters.json`, `build_harness.py`, `verify_harness.py` | Inputs, builder and geometric checks |
| `bill_of_materials.csv`, `validation.json` | Hardware and validation results |

All STLs use **millimeters at 100% scale** and retain their assembly coordinates;
use the slicer's place-on-face/arrange controls. Assembly STEP contains only the
accessory. The metal Wingman and pipette are references, not printable components.
Preview fasteners and screen coloring are illustrative.

Rebuild in an isolated CAD environment, not the controller's `.venv`, using
CadQuery 2.8 / cadquery-ocp 7.9, trimesh 5, numpy, scipy, shapely and manifold3d:
The exact versions used here are listed in `requirements-cad.txt`.

```sh
python build_harness.py --pipette /path/to/best_estimate_pipette_v2_symmetric_mm.stl
python verify_harness.py --pipette /path/to/best_estimate_pipette_v2_symmetric_mm.stl
```

Keep this directory beside `triplea-wingman` in `docs/cad`; the builder also
accepts `--wingman`. Verification uses the corresponding supplier STEP at
`../triplea-wingman/source/8412/8412/8412.STEP`. Rendering intermediates go under
`.runtime/analysis/pipette-harness-v1`. Validation checks single solids, closed
STLs, full-resolution pipette intersections, supplier-STEP intersections, driver
access, sampled clearance and the photo-informed front corridor. These geometric
checks do not establish physical mechanism clearance or grip capacity.

The model's 275 mm length and 43 mm maximum width remain estimates from the
existing reconstruction. Interface dimensions were cross-checked against the
retained manufacturer WINGMAN drawing E-3 and tool-side STL/STEP. The supplier
CAD and its original [license](../triplea-wingman/Licensing%20and%20limitations%20of%20use.txt)
remain unchanged and are used as digital assembly references.
