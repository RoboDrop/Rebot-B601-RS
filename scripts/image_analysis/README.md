# Offline photo geometry

## Current scope: J2–J4 (schema v2)

Old J5 is **J4**. Old J4 is **R34**, a rigid-link feature without a separate URDF
joint. J2 and J3 keep their names. The powered chain is **J2 → J3 → J4**, with
exactly two drawn lines. R34 retains its measured fits as auxiliary evidence but
has no chain segments, motor-angle result, or powered-center scale contribution.
New J4 has six surrounding bolts; R34 has four. The IMG_1427 occlusion warning
now belongs to J4. J1 remains ignored and unchanged.

Run `./start-photo-annotation.command`. The launcher prefers
`image_analysis/annotations/robot-photo-review-v2.json`, a migrated copy of the
latest review; original exports are preserved. Legacy imports and browser
autosaves migrate once. New exports are version 2 and carry `label_schema`.
The GUI buttons and settings now show J2–J4. The live fit overlays, corrected
whole-image chain, method comparisons and plots use the same identities.

The POR remains shared projective correction from reviewed surrounding metal-head
patterns, including usable auxiliary R34 evidence. Transform first, then align
J2 at (0,0) and J2–J3 to +X, and use the mean transformed central-circle diameter
of **J2, J3, J4 only**. Coin scaling remains a local approximation until the
metric reference is carried through rectification.

Only the geometric interior angle at J3 is available from these three centers.
J4 motor rotation needs downstream orientation evidence; absolute J2 orientation
needs an independent base reference. Neither is inferred from missing geometry.

Current generated views live under `.runtime/analysis/j2-j4/`: `comparison/`,
`shared-plane/analysis.json`, `shared-plane/aligned-plots/`,
`shared-plane/closeups-5x/`, and `shared-plane/outlier-sensitivity/`.
All-data J3 mean is 17.94232°, SD 0.03995°. The newly calculated sensitivity
ranking removes 1438 then 1434; old 1436/1437 rankings no longer apply.
The correction, close-up and plot tabs remain saved snapshots, not live refits.

Rebuild current outputs with the commands in `rebuild_current.py --help`.
The fitter consumes legacy boundary evidence through a versioned adapter; it
never overwrites it.

## Historical progression and earlier commands

**The following progression records earlier experiments in their original naming.**
Old J4 means R34 and old J5 means current J4 wherever four-feature results are
described. Those old angles, rankings and four-bolt scale values are historical;
the current scope and specification above take precedence.


This standalone CLI reads HEIC/JPEG/PNG photos, applies EXIF orientation, finds
circle, ellipse and straight-line candidates by default, fits selected circles/ellipses or robust lines, and writes
an overlay plus JSON evidence. It has no connection to Motion Studio or CAN.
Automatic candidates are proposals, not identified joints. Passive linkage
pivots must be labeled separately from powered J1–J6.

## Measurement and calibration specification

See [SPECIFICATION.md](SPECIFICATION.md) for the draft POR, fit catalog,
scale-reference ROI requirements, calibration observability and software stages.
It distinguishes the implemented experimental analysis from proposed GUI and
robot-integration requirements.
Current scope is resting-pose-only calibration evidence: J1 is ignored, captures
are left-face near face-on, and the scale coin is taped to the arm in the joint
plane. Physical mapping is deferred; the spec reserves Settings-tab per-feature
XYZ translations to URDF centers, with explicit frames and unverified defaults.

## Shared perspective correction (historical four-feature experiment)

### Standard-deviation lines and successive exclusions

[All / remove-one / remove-two plot gallery](../../.runtime/analysis/bolt-boundaries/shared-plane/outlier-sensitivity/index.html).
All X/Y, line-direction, interior-angle and slope plots now show the retained
mean (dashed) and mean ±1 **sample SD** (dotted/shaded, denominator n−1).
Position-cluster plots show corresponding coordinate SD lines. Fixed alignment
coordinates have zero spread. Excluded observations remain gray crosses;
measurement CSVs retain every observation with a `retained` flag.

The sequential rule matches the earlier angle-exclusion study: rank the
Euclidean distance of each corrected (J3, J4) interior-angle pair from the
current coordinate-wise median, standardized by frozen full-seven-image
1.4826×MAD scales. Remove the largest score, recalculate the median, then
remove the next. This selects **1436 first, then 1437**. These are sensitivity
trims, not hypothesis-test rejections; choosing on those angles can reduce
their SD and shift their means. The correction/scaling for each photo stays fixed.

| Retained set | J3 SD (°) | J4 SD (°) | J5 position RMS (diameters) |
| --- | ---: | ---: | ---: |
| All 7 | 0.1047 | 0.1399 | 0.06782 |
| Exclude 1436 (n=6) | 0.0940 | 0.1062 | 0.04759 |
| Exclude 1436 and 1437 (n=5) | 0.0830 | 0.0680 | 0.05167 |

The second exclusion reduces angle scatter but increases J5 position RMS.
SD lines show observational spread, not confidence intervals or accuracy.
`projective_outlier_sensitivity.py ANALYSIS_JSON --output DIRECTORY` regenerates
all three sets; its `analysis.json` records all candidate scores and the frozen
scales, and `stage-summary.csv` records means and spread. The full-data plot
folder `aligned-plots/` is updated with SD lines; exclusion plots live separately
under `outlier-sensitivity/remove-1-n6/` and `remove-2-n5/`. Source measurements,
images and annotations remain unchanged.


[Dedicated aligned-projective plot gallery](../../.runtime/analysis/bolt-boundaries/shared-plane/aligned-plots/index.html)
provides separate per-joint X/Y-versus-image plots, close-up X/Y position
clusters, line-axis and interior-angle plots, and link slopes, with measurement
and summary CSVs. All seven images are retained. These use projective correction
first, then J2=(0,0), J2→J3 horizontal with J3 positive X, and corrected mean-bolt
scaling. J2 coordinates and J3 Y are fixed by construction, not independent
repeatability evidence. Units are corrected mean central-bolt diameters; positive
Y is down. `plot_corrected_geometry.py ANALYSIS_JSON --output DIRECTORY`
regenerates these exports directly from the existing shared-plane results.


### Joint close-ups and 5× visualization

[Separate close-up gallery](../../.runtime/analysis/bolt-boundaries/shared-plane/closeups-5x/index.html)
contains 28 individual joint images and seven four-joint sheets. Each triptych
shows original perspective, actual correction, and synthetic **before warp ×5**.
All original photos and previous before/after outputs are preserved.

Display alignment fixes the central point and removes local rotation and
uniform magnification using the correction Jacobian's polar decomposition.
This isolates shape changes; it does not replace the measurement transform.
The white dashed pattern is the same corrected reference in every panel;
cyan shows the corresponding predicted pattern in that panel. Missing local
patterns receive no fabricated guide. Exaggeration uses `G(x)=F(x)+5*(x-F(x))`,
where F is the display-aligned true correction; it magnifies displacement,
not angle, and is never used for measurements. A numerical inverse renders
the synthetic view and checks convergence/no local folds. Per-crop display
transforms and inversion residuals are saved in `closeups-5x/provenance.json`.

Generate with `closeup_plane_correction.py` using the same `--analysis`,
`--boundaries`, `--ellipses` and `--review` arguments as
`plot_plane_correction.py`, and a separate `--output` directory.


[Before/after photo overlays, all seven images](../../.runtime/analysis/bolt-boundaries/shared-plane/overlays/index.html)
show how one shared image transform is determined from the regular metal-head
bolt patterns and applied to the original image and central joint coordinates.
Small rings indicate observed bolt centers; colored curves and grids are the
predicted regular patterns. The right-hand image is rectified. Unusable local
patterns are omitted explicitly; in 1427, J5 is transformed using the other
three patterns, without local validation. Original images/annotations are unchanged.

The [comparison tool](../../.runtime/analysis/bolt-boundaries/comparison/index.html)
now has **Plane correction: Off / Shared affine / Shared projective**.
Off remains the default. For the table below, select only Original central
circles, all seven images, original-circle diameter scaling and alignment.
The source-photo inspector remains unwarped; use the before/after gallery for
warped views. Export includes the correction choice and correction-source hash.

| Same seven images | J3 angle SD (°) | J4 angle SD (°) | J5 position RMS (diameters) |
| --- | ---: | ---: | ---: |
| No correction | 1.6061 | 0.9120 | 0.13521 |
| Shared affine | 1.1037 | 0.4342 | 0.13190 |
| Shared projective | 0.1047 | 0.1399 | 0.06782 |

Shared-projective mean interior angles are **59.6062° at J3 and 120.7434°
at J4**. These are labeled photo-link interior angles, not calibrated motor
angles. The URDF joint3-to-joint4 spacing is about 239 mm versus 236 mm for
joint2-to-joint3; the photo-label spacing ratio is very different. The four
photo labels must not be assumed to identify that motor chain. No encoder,
model home, controller calibration or robot pose has been modified.

The fit uses only surrounding bolt-head centers, independently in each image.
It permits each regular pattern its own translation, rotation and radius,
while sharing one inverse homography. Residuals are measured in original
image pixels. Central joint angles and agreement across photos are **not**
in the objective. The common-plane assumption is provisional: depth offsets,
edge-fit biases and lens distortion can remain.

Validation withholds one entire joint pattern, fits the others, then predicts
the held-out pattern up to its own similarity transform. Median held-out RMS
falls from **2.2253 px to 0.7627 px**; maximum falls from 4.5087 to 1.4730 px.
This supports the shared projective correction more strongly than reduced
cross-photo angle scatter alone. Shared affine worsens the median held-out
error to 3.2553 px, despite reducing angle scatter. All full projective fits
converged without hitting parameter bounds and have positive homography
denominators throughout the image. This is not absolute accuracy validation.

Order: apply the shared perspective transform to the original centers and
boundary samples; calculate mean area-equivalent diameter from the transformed
central-circle/ellipse areas; subtract corrected J2; rotate corrected J2→J3
horizontal; divide by that corrected mean diameter. Pixel coordinates are
image-downward Y. A transformed fitted circle center remains a point proxy;
it does not automatically remove conic-center bias. No lens correction is
applied. A full signed camera rotation/translation is not solved here.

Source scripts: `rectify_joint_plane.py`, `plot_plane_correction.py` and the
optional `build_boundary_comparison.py --rectification PATH` argument.
Outputs under `.runtime/analysis/bolt-boundaries/shared-plane/` include
`analysis.json` (transforms, provenance, assumptions), `corrected-measurements.csv`
(all corrected X/Y, line slopes/directions and interior angles),
`pattern-validation.csv`, `summary.csv` and `correction-comparison.png`.

```sh
/Users/fio/.venvs/cad/bin/python scripts/image_analysis/rectify_joint_plane.py \
  --boundaries .runtime/analysis/bolt-boundaries/reviewed-with-hex.json \
  --ellipses .runtime/analysis/bolt-patterns/ellipse-selections.json \
  --output .runtime/analysis/bolt-boundaries/shared-plane
/Users/fio/.venvs/cad/bin/python scripts/image_analysis/plot_plane_correction.py \
  --analysis .runtime/analysis/bolt-boundaries/shared-plane/analysis.json \
  --boundaries .runtime/analysis/bolt-boundaries/reviewed-with-hex.json \
  --ellipses .runtime/analysis/bolt-patterns/ellipse-selections.json \
  --review .runtime/analysis/bolt-patterns/review \
  --output .runtime/analysis/bolt-boundaries/shared-plane/overlays
/Users/fio/.venvs/cad/bin/python scripts/image_analysis/plane_rectification_test.py
```

Synthetic tests recover a known projective transform and withheld pattern,
and verify correction-before-alignment restores geometry. The JavaScript
comparison matches Python on all seven images; its tests cover transformed
scaling and prohibit silent fallback when a correction is unavailable.
21 JavaScript and 2 new CAD-environment tests pass. Full application checks
remain blocked by missing Python/Vite dependencies; no packages were installed.

## Separate boundaries, hex drives, and method comparison (preceding experiment)

Open the [interactive method comparison](../../.runtime/analysis/bolt-boundaries/comparison/index.html).
It provides independent method switches, circle/ellipse boundary fits,
similarity/affine/projective local pattern fits, scale and alignment controls,
explicit image selection, and JSON export. Display layers are separate from
analysis switches. Left/right arrows change images; box zoom and full image
buttons support inspection. The pipeline is listed in the page.

The reviewed set contains **147 opening-rim proxies, 141 metal-head fits and
138 paired boundaries**, across 154 surrounding bolts in seven images.
The opening rim may include a bevel or shadow; these are reviewed visible
boundary proxies, not calibrated physical depth planes. Circle and ellipse
variants use the same retained boundary samples. Original images and user
joint annotations remain unchanged.

`hex/` is the historical strict closed-six-corner search (3 candidates).
`hex-refined/` uses more thresholds and convex hulls (61 candidates); visual
review and geometric checks retained **47 approximate drive-mouth fits** in
`reviewed-with-hex.json`. Refined describes the search, not proven accuracy.
A convex hull can bridge occluded edges. No image has sufficient retained drive
coverage for all four joints, so a complete-arm hex error estimate is unavailable.

In IMG_1427, all six J5 metal-head fits are excluded for the skewed view and
right-side recess occlusion. This is a review flag, not an automatic occlusion
classifier. Edge termination at the recess rim is useful evidence; reflective
metal, a dark gap and the dull gray arm are supporting appearance cues. Metal
can reflect black, so darkness alone does not identify a drive or a hole.
A rendered complete ellipse does not prove its whole boundary was visible.

### Partial dark-edge experiment

The **Partial dark-edge hypotheses** display switch is off by default and does
not change calculated measurements. `fit_partial_drives.py` uses the reviewed
head ellipse to bound and approximately normalize the interior search, after
opening/head separation. It searches position, radius and orientation for a
regular hex template using dark-adjacent image edges and their gradient
orientation. It does not require a closed contour or all six sides. At least
two nonparallel supported sides are required; only supported sides are drawn
in magenta. No partial search is attempted when the head was excluded.

Two or three visible sides may constrain a drive, but a free projective hexagon
is not reliably determined by that evidence alone. The ellipse prior makes
this search possible and also biases its result. The drive is recessed and
need not share the head's apparent center. Reflections, bevels and the deeper
socket wall can supply competing edges. Current diagnostic output contains
141 hypotheses; 91 hit a search bound. That is evidence this search is not
ready to supply measurement centers. Near-best center span (0–8.77 pixels in
this run) reports ambiguity within the sampled search, **not confidence or
statistical uncertainty**; zero span can simply mean one grid candidate won.
All partial hypotheses remain excluded from measurements. Inspect the
[1427 diagnostic sheet](../../.runtime/analysis/bolt-boundaries/comparison/IMG_1427-partial-edges.png)
with the reviewed circle/ellipse layers before selecting a physical drive edge.

### Does this reduce the observed error?

There is **no consistent improvement**. Compare methods on the same four
supported images (1433, 1434, 1435, 1437), with the same original mean central
circle diameter as scale, J2 origin and J2–J3 horizontal:

| Center method | J3 interior-angle SD (°) | J4 interior-angle SD (°) | J5 position RMS (bolt diameters) |
| --- | ---: | ---: | ---: |
| Original central circles | 0.7812 | 0.7936 | 0.03930 |
| Central ellipses | 0.7932 | 0.8026 | 0.03975 |
| Opening-rim pattern | 0.8058 | 0.7886 | 0.04958 |
| Metal-head pattern | 0.7821 | 0.7707 | 0.04342 |

Pattern rows use ellipse boundaries and local projective pattern centers.
[Matched comparison plot](../../.runtime/analysis/bolt-boundaries/comparison/matched-method-scatter.png).
Head fitting slightly reduces J4 scatter but increases J5 scatter. Cross-view
scatter includes perspective differences; it is not a validated physical
accuracy or end-effector error estimate. The seven-image baseline must not be
compared with a smaller subset as evidence of improvement.

### Reproducible pipeline and toggles

1. Decode and EXIF-orient source images; preserve source hashes and annotations.
2. Lens correction stays off without validated calibration. Redetect all
   features if a calibrated coordinate system is introduced.
3. Identify opening rim and metal head separately; retain review and occlusion
   flags. Fit circles/ellipses to retained edge samples.
4. Detect six-corner drive candidates and review physical boundary identity.
   Optionally run the partial dark-edge diagnostic; keep it outside measurements.
5. Fit each surrounding regular bolt pattern (J2/J3/J5: six; J4: four).
   Require at least five of six, or all four, retained centers. Local projective
   center estimation is not global image rectification.
6. Translate by the selected J2 center, rotate J2→J3 horizontal, then divide
   by the per-image mean original central diameter (or the explicitly selected
   alternative). This is equivalent to scaling first if J2 is scaled as well:
   `p′ = R(-θ)(p - J2) / mean_diameter`. Scale is uniform; angles are invariant.
7. Compare selected methods on common images by default; calculate centers,
   slopes, interior angles, sample SD and J5 RMS. No automatic outlier removal.
8. Export settings, input hash, coverage and fallback counts. Baseline-center
   fallback is off by default; enabling it creates an explicitly mixed method.

Current reviewed source: `.runtime/analysis/bolt-boundaries/reviewed-with-hex.json`.
Diagnostic extension: `.runtime/analysis/bolt-boundaries/partial-edge-diagnostics.json`.
The older `bolt-patterns/final/` outputs predate boundary separation and are
historical comparisons. Raw `hex-refined/proposals.json` contains all 61 proposals,
not the retained set. Intermediate refinement/review scripts and rejected
candidates remain under `.runtime/analysis/bolt-boundaries/` for audit; do not
promote a rerun of raw proposals without reviewing the boundaries again.

```sh
.runtime/image-analysis-venv/bin/python scripts/image_analysis/fit_partial_drives.py \
  .runtime/analysis/bolt-boundaries/reviewed-with-hex.json \
  --images image_analysis/joints \
  --output .runtime/analysis/bolt-boundaries/partial-edge-diagnostics.json
/Users/fio/.venvs/cad/bin/python scripts/image_analysis/build_boundary_comparison.py \
  .runtime/analysis/bolt-boundaries/partial-edge-diagnostics.json \
  --ellipses .runtime/analysis/bolt-patterns/ellipse-selections.json \
  --review .runtime/analysis/bolt-patterns/review \
  --output .runtime/analysis/bolt-boundaries/comparison
/Users/fio/.venvs/cad/bin/python scripts/image_analysis/plot_boundary_comparison.py \
  .runtime/analysis/bolt-boundaries/comparison --partial
node --test scripts/image_analysis/*.test.js
.runtime/image-analysis-venv/bin/python -m unittest discover \
  -s scripts/image_analysis -p 'test_*.py'
```

Verification: 19 Python and 19 JavaScript tests pass, including synthetic
three-side recovery and comparison-control/zoom interaction tests. Browser
interaction tests use a DOM double; real browser rendering has not been
verified. Full Motion Studio `npm test` and `npm run build` are blocked by the
missing project Python environment and Vite dependency, respectively.

## Approximate perspective across the seven images

[Photo-overlay gallery: all seven images](../../.runtime/analysis/bolt-boundaries/perspective/overlays/index.html).
Each overlay shows the reviewed metal-head pattern's affine ellipse, a dashed
circle of equal major radius, and a double-headed arrow along the shortening
axis. The shapes use their actual fitted aspect ratios, without exaggeration.
Missing patterns are marked unresolved, with no fallback tilt. The side-view
sketch illustrates the angle between a face normal and viewing axis; it is not
an estimated 3D pose. These local tilt magnitudes combine the effect of two
out-of-plane orientation components. Rotation about the viewing axis changes
image orientation without flattening a face-on circle. Signed camera yaw,
pitch and roll relative to the arm are not recovered by these overlays.

Generate with `overlay_view_skew.py --boundaries PATH --ellipses PATH
--review PATH --estimates local-view-skew.csv --output PATH`, using the reviewed
boundary and ellipse sources from the command below. Outputs include one PNG
and SVG per image plus a local HTML gallery. Original photos are unchanged.


The [local skew chart](../../.runtime/analysis/bolt-boundaries/perspective/local-view-skew.png)
and `perspective/local-view-skew.csv` report conditional tilt equivalents from
central ellipses and independently fitted opening/head bolt patterns. For a
small circular planar feature under weak perspective, `theta = acos(b/a)`;
for a regular pattern, use the minor/major singular-value ratio of its affine
map. These are local face-tilt equivalents, not recovered camera poses. The
short-axis direction is recorded modulo 180°, so tilt sign is unresolved.
Lens effects and boundary-fit errors can also contribute to these ratios.

Using reviewed metal-head pattern centers, per-image tilt ranges are:
1427 16–21° (J2–J4 only); 1433 9–20°; 1434 11–21°; 1435 15–25°;
1436 15–24° (J2–J4 only); 1437 14–23°; 1438 12–22°.
Directional compression ranges approximately 1–9% across these patterns.
Central ellipses sometimes disagree substantially with pattern estimates,
so their apparent precision should not be treated as physical accuracy.
The user refers to a skewed J6; current data only label J2–J5, so these
results do not identify or estimate a separate J6 face. A visible single
circle/ellipse can locate an apparent center without resolving perspective,
recess occlusion, or the physical center's projection.

The earlier exploratory radial fit in `bolt-patterns/final/analysis.json`
reduced residual RMS from 0.2774 to 0.2694 px (about 0.008 px). Leaving out
1427 changed the best coefficient from +0.34 to the search bound −0.20;
three of seven held-out image residuals worsened. Those older boundary
proxies and small local patterns cannot reliably distinguish lens distortion
from geometry and fitting errors. Neither negligible distortion nor a 2×
edge scale is established. No radial correction has been applied.

Recreate the new chart using:

```sh
/Users/fio/.venvs/cad/bin/python scripts/image_analysis/estimate_view_skew.py \
  --boundaries .runtime/analysis/bolt-boundaries/reviewed-with-hex.json \
  --ellipses .runtime/analysis/bolt-patterns/ellipse-selections.json \
  --output .runtime/analysis/bolt-boundaries/perspective
```

A global camera pose needs validated camera intrinsics and corresponding
known geometry; different robot faces/depths cannot all be corrected with one
plane homography. See [OpenCV homography and pose](https://docs.opencv.org/4.x/d9/dab/tutorial_homography.html).

## Project progression and current evidence

Status reviewed 2026-11-29. The current measurement source is
[`robot-photo-review-2.json`](../../robot-photo-review-2.json), the user's newer
circle-selection export. Preserve the earlier manual export in
`image_analysis/annotations/robot-photo-review.json` as historical evidence.
The launcher does not automatically substitute the newer root export for the
older annotations; explicitly import the intended review.

The comparison scope is **seven complete J2–J5 images: IMG_1427 and
IMG_1433–IMG_1438**. IMG_1425/1426 remain available for detail inspection but are
excluded from this comparison. IMG_1428–IMG_1432 belong to the project as
reference photos, not joint-labeling inputs. The user reports that the robot
did not move; different camera viewpoints can nevertheless change projected
lengths and angles.

The work progressed as follows:

1. **Detection and review:** added circle/line candidates and a local annotation
   tool; organized photos into joint and reference folders. Initial approximate
   clicks were refined against nearby circular edges, preserving the originals.
2. **Circle selection:** changed tagging to select a detected circle by clicking
   inside/on its boundary, with automatic advancement to the next joint and
   explicit overrides. Added arrow navigation, box zoom, full-image reset and
   neighboring-joint connections with exported geometry.
3. **Raw and aligned comparisons:** plotted each center's X/Y and neighboring
   line slopes, then translated J2 to the origin and rotated J2→J3 horizontal.
4. **Relative scale:** compared the four selected center-bolt diameters per
   image, including a colored size plot with short horizontal per-image mean
   bars. Applied their arithmetic mean as a relative scale, assuming the same
   physical center-bolt diameter and consistent selected edges.
5. **Geometry and angles:** plotted normalized centers, slopes, link lengths,
   length ratios, line directions and interior angles. Uniform scaling leaves
   slopes and angles unchanged. J2 position and J2→J3 direction are fixed by
   construction and cannot independently measure uncertainty.
6. **Endpoint and model review:** quantified observed J5 position disagreement
   and inspected the robot/tool model. Photo labels have not been validated as
   URDF motor-joint identities, so photo angle scatter is not yet a valid input
   to motor-angle-to-tool-tip uncertainty propagation.
7. **Successive exclusions:** repeated the analysis with angularly extreme
   images removed one at a time, preserving all source observations. These are
   sensitivity comparisons, not proof that the retained images are accurate.
8. **Surrounding-bolt analysis:** measured 28 regular patterns / 154 bolts,
   compared similarity, affine and projective fits, and tested an exploratory
   radial-distortion model. Added central and surrounding ellipse measurements
   after the user enabled ellipse detection. Results and limits are below; no
   lens correction has been accepted or applied to the source annotations.

### Results retained from the seven-photo analysis

The all-image interior-angle mean/sample SD is **61.481° / 1.606° at J3** and
**118.371° / 0.912° at J4**. The J4–J5 line-direction sample SD is **0.809°**.
Interior angles are 0–180°; line directions are unoriented axes modulo 180°,
reported in [−90°, 90°), clockwise-positive because image Y points down.
These are projected photo angles, not encoder readings.

Successive exclusion uses the distance of the J3/J4 angle pair from the current
component-wise median, standardized by fixed full-set `1.4826 × MAD` scales.
It stops at four retained images; sample SD uses `n−1`.

| Images retained | Cumulative exclusions | J3 angle SD | J4 angle SD | J4–J5 direction SD | J5 position RMS / D |
| --- | --- | ---: | ---: | ---: | ---: |
| 7 | None | 1.606° | 0.912° | 0.809° | 0.1352 |
| 6 | 1427 | 0.824° | 0.723° | 0.192° | 0.0864 |
| 5 | 1427, 1435 | 0.814° | 0.658° | 0.211° | 0.0912 |
| 4 | 1427, 1435, 1436 | 0.605° | 0.519° | 0.180° | 0.0348 |

Here D is the assumed common physical center-bolt diameter; coordinates use
each image's mean fitted diameter as its pixel divisor. J5 RMS is distance
around the retained mean, not a tool-tip error bound. Removing 1427 has the
clearest effect. Removing 1435 slightly reduces interior-angle scatter but
increases J5 position RMS and J4–J5 direction scatter. Selecting on the same
angles whose SD is reported can reduce spread and shift means without improving
accuracy. None of these exclusions changes the original annotations.

Across all seven images, J5's largest distance from its mean is **0.2670 D**
and largest pairwise separation is **0.4763 D**. Physical D is not established
here, and this is cross-view 2D disagreement, not absolute 3D accuracy. At the
recorded Wingman Home, the model's URDF joint5-to-TCP distance is **95.448 mm**;
a 1° rigid orientation change about that point gives an upper-bound displacement
of about **1.666 mm**. This is a geometric sensitivity illustration, not our
measured end-effector uncertainty or an identified motor-axis error.

In IMG_1427, the mean selected J3/J4 diameter is **17.1% larger** than the mean
J2/J5 diameter. The corresponding difference in IMG_1436 is **−7.86%**.
Spatial magnification variation, different selected boundaries and lens
distortion are possible contributors; these numbers alone do not isolate them.

### Existing output locations

Paths below are relative to the repository root. Generated plots and numerical
evidence are local artifacts under ignored `.runtime/analysis/`, not committed
source files. PNG plots generally have SVG companions and CSV data.

| Analysis | Output / representative plot |
| --- | --- |
| Raw and rigidly aligned centers/slopes | [photo-review-2-plots](../../.runtime/analysis/photo-review-2-plots/) |
| Four center-bolt sizes and per-image mean bars | [bolt-size-by-image.png](../../.runtime/analysis/photo-review-2-scale-four-joints/bolt-size-by-image.png) |
| Selected central edges, visual inspection sheet | [bolt-scale-edge-review.jpg](../../.runtime/analysis/bolt-scale-edge-review.jpg) |
| Mean-scaled centers | [scaled-centers-xy.png](../../.runtime/analysis/photo-review-2-mean-scaled/scaled-centers-xy.png) |
| Mean-scaled slopes | [scaled-slopes.png](../../.runtime/analysis/photo-review-2-mean-scaled/scaled-slopes.png) |
| Link lengths, ratios and angles | [geometry-consistency.png](../../.runtime/analysis/photo-review-2-mean-scaled/geometry-consistency.png) |
| Line directions / interior angles | [line-angles.png](../../.runtime/analysis/photo-review-2-angles/line-angles.png), [joint-angles.png](../../.runtime/analysis/photo-review-2-angles/joint-angles.png) |
| Exclusion progression and stage statistics | [successive-exclusions.png](../../.runtime/analysis/photo-review-2-outlier-sensitivity/successive-exclusions.png), [stage-summary.csv](../../.runtime/analysis/photo-review-2-outlier-sensitivity/stage-summary.csv) |

The exclusion folder also contains separate plots for stages `stage-1-n6`,
`stage-2-n5` and `stage-3-n4`. Transform/source provenance, endpoint spread and
model-lever assumptions are retained in the corresponding analysis folders.

## Surrounding-bolt pattern analysis

### Measured results, 2026-11-29

Analyzed all seven photos, without excluding any: **28 joint patterns, 154
surrounding bolts and 28 central features**. The user subsequently enabled
ellipse detection, superseding the earlier circle-only preference. The final
pass refits ellipses to the reviewed J2–J4 surrounding-circle contours; J5 uses
manually seeded dark-recess segmentation, convex hulls and ellipse fits because
several oblique recesses were missed by circle detection. Central ellipse
candidates were matched near the existing central-circle selections. All seven
overlay sheets were visually inspected. This is an analyst-reviewed diagnostic
set, not a new user-approved annotation export.

Findings from the final ellipse pass:

- Central minor/major ratios span **0.905–0.994**, equivalent to **0.6–9.5%**
  apparent flattening. Ellipse orientation is also recorded, but is unstable
  for near-circular fits. A physically circular face under weak perspective has
  approximately `minor/major = cos(tilt)`; these photos do not isolate tilt
  from distortion and boundary-selection effects.
- Local pattern maximum/minimum directional magnification ratios span
  **1.022–1.097**. This describes local anisotropy, not edge-to-center scale or
  a calibrated camera angle. Similarity-fit residuals are **0.78–4.60 px**;
  projective hexagon residuals are **0.056–0.495 px RMS**. Four-corner J4 residuals
  are zero by construction and are not independent evidence of accuracy.
- Within each pattern, surrounding area-equivalent bolt-diameter sample CV
  spans **0.43–4.62%**. This mixes projection and edge-fitting variability;
  it does not establish identical sizes across different joints.
- Pattern-derived projected centers differ from the original selected central
  circles by **0.17–2.42 px**. Replacing only the centers changes the seven-photo
  J3 interior-angle SD from **1.606° to 1.602°**, and J4 from **0.912° to 0.901°**.
  Thus this independent center estimate barely reduces the cross-view angular
  spread. It does not rectify the inter-joint geometry.

**The proposed twofold edge scale remains unestablished.** Define “outer 20%”
here as the margins outside the central 60% of image width/height. Only **32 of
154 bolts** occupy those margins, predominantly on the right; there are no
corner measurements. Local flattening is not the same as spatial magnification
between the image center and edge.

An exploratory shared inverse-radial map was fitted with a separate homography
for each hexagon: `u = d × (1 + k |d|²)`, where coordinates are centered at the
image midpoint and divided by half the image width. This k is **not an OpenCV
calibration coefficient**. Its radial/tangential correction derivatives are
`1 + 3 k r²` and `1 + k r²`. At the side midpoint (`r=1`), `k=1/3` tests a 2×
radial correction but only a 4/3× tangential correction; it does not represent
an isotropic 2× scale throughout the outer band.

The search over `k = −0.20 … 1.0` gives a joint best grid value **0.34**, but
reduces observed-pixel reprojection RMS only from **0.2774 to 0.2694 px**.
The 2× radial test fits almost identically. J2, J3 and J5 considered separately
prefer **0.325, −0.20 (search boundary), and 0.115**. Leaving IMG_1427 out also
moves the training optimum to the negative search boundary; applying the fitted
coefficient to held-out photos worsens three of seven photo residuals. These
inconsistent coefficients and very small improvement do not support adopting
the inferred lens correction. Free local homographies absorb much of the lens
effect, and contour-center biases can dominate the remaining subpixel signal.
No statistical confidence interval or globally valid distortion field has been
established. The exercise tests one radial family, not every possible edge warp.

**No lens correction or common arm-plane rectification has been applied.**
The next evidence needed is a matching-camera calibration target spanning the
frame, with withheld validation images, and confirmation of whether the joint
faces share a physical plane. The bolt patterns remain useful for measuring
local skew and checking centers without claiming a calibrated global warp.

Final artifacts:

- [Flattening magnitudes with numeric labels](../../.runtime/analysis/bolt-patterns/magnitude/flattening-magnitude.png)
  and [annotated example with magnified shapes](../../.runtime/analysis/bolt-patterns/magnitude/IMG_1435-magnitude-overlay.png).
  Each of the seven photos has an `IMG_…-magnitude-overlay.png` in that folder.
  Photo outlines retain their actual geometry; separate normalized central
  ellipses show the actual shape in blue and **5× flattening** in orange, with
  a dashed circle for comparison. This exaggeration is a visual aid only.
  Flattening is `100 × (1 − b/a)`%; mathematical eccentricity is
  `e = sqrt(1 − (b/a)^2)`, where a/b are major/minor axis lengths. Both are
  recorded separately in `ellipse-magnitude.csv`.
- [Paired-axis direction measurements](../../.runtime/analysis/bolt-patterns/magnitude/paired-directions.csv):
  the surrounding bolts' flattening-weighted axial mean directions differ by
  a median **5.1° for J2/J5** and **12.1° for J3/J4**, across seven photos.
  J3/J4 differs by 28.1° in IMG_1427. These are modulo-180° comparisons;
  central-feature directions are reported separately and agree less closely.
  The weighting reduces contributions from near-circular fits but does not
  provide a statistical uncertainty estimate. No fits were changed to make
  directions agree.
- [Ellipse-enabled seven-photo review](../../.runtime/analysis/bolt-patterns/review/index.html),
  with the original user selections preserved and new ellipse candidates added
- [Ellipse skew plots](../../.runtime/analysis/bolt-patterns/final/ellipse-skew.png)
- [Pattern, center and diameter diagnostics](../../.runtime/analysis/bolt-patterns/final/pattern-diagnostics.png)
- [Frame coverage and radial-model sensitivity](../../.runtime/analysis/bolt-patterns/final/distortion-and-coverage.png)
- [Ellipse measurements](../../.runtime/analysis/bolt-patterns/final/ellipse-measurements.csv),
  [pattern metrics](../../.runtime/analysis/bolt-patterns/final/pattern-metrics.csv),
  [model assumptions/results](../../.runtime/analysis/bolt-patterns/final/analysis.json)
- [Example ellipse overlay, IMG_1427](../../.runtime/analysis/bolt-patterns/IMG_1427.HEIC-ellipse-overlay.jpg)
  (one `IMG_….HEIC-ellipse-overlay.jpg` sheet per photo in that folder)

The source selections, photo hashes and extraction/refit scripts are preserved
under `.runtime/analysis/bolt-patterns/`. `results/` and `ellipse-results/` are
earlier passes; **`final/`** contains the expanded radial search and final plots.
To reproduce the numerical pattern analysis using reviewed selections:

```sh
/Users/fio/.venvs/cad/bin/python scripts/image_analysis/analyze_bolt_patterns.py \
  .runtime/analysis/bolt-patterns/ellipse-selections.json \
  --output .runtime/analysis/bolt-patterns/recomputed
```

Validation: 17 dedicated Python and 12 JavaScript tests passed, including
ellipse detection, rendering attributes, selection/auto-advance, connections
and import validation. Synthetic checks recovered known projective centers and
inverse-radial mappings; equal-axis ellipse exports preserve circle scaling.
Overlays and plots were visually inspected; browser UI tests still use a DOM
double, not a real browser. Repository `npm test` / `npm run build` could not
run because the controller environment and Vite dependencies are absent.

### Method and interpretation

The user identifies these regular patterns around the central feature:

| Photo joint label | Surrounding bolts | Ideal pattern |
| --- | ---: | --- |
| J2 | 6 | Regular hexagon |
| J3 | 6 | Regular hexagon |
| J4 | 4 | Square |
| J5 | 6 | Regular hexagon |

These patterns are visible in the existing crops, especially IMG_1433. Their
regularity is a physical assumption to check against the actual hardware; a
detected candidate is not automatically a correctly identified bolt. The small
bolts need not have identical diameters or pitch-circle sizes across joints.

Diagnostic measurements for each joint in each of the seven images:

- Select the surrounding bolts in cyclic order and fit the same physical
  boundary on each. Record diameter spread within each joint first. Glare,
  recessed sockets, washers and bevels can otherwise mix incompatible edges.
- Compare the observed centers with an ideal regular polygon under similarity,
  affine and perspective fits. Report directional compression/skew, fit
  residuals in pixels and normalized by pattern size, and which observations
  support each fit. A tilted planar circle projects to a conic; forcing a
  circular bolt fit can itself bias this diagnostic.
- Use the fitted perspective transform to project the ideal polygon center
  into the photo, then compare it with the existing central-circle fit. Do not
  simply average observed bolt centers, or use the center of their fitted
  ellipse, as the physical center under general perspective. Opposite-vertex
  lines provide a useful center-concurrence check when the pattern is regular.
- Plot these diagnostics against image index and compare with the existing
  angle and endpoint discrepancies. Keep the original center estimates and
  all seven images visible for comparison.

A planar homography can map a known regular pattern into its perspective view.
Six hexagon vertices provide redundant positional constraints; four square
corners alone exactly determine a homography, so a zero four-corner residual
does not validate J4's geometry. Its central feature, bolt outlines or other
independent points are needed for a separate check. Pattern dimensions are not
needed to inspect dimensionless skew, but measured dimensions are needed for
absolute scale. See [OpenCV's homography explanation](https://docs.opencv.org/3.4.4/d9/dab/tutorial_homography.html).

Local pattern skew alone does not uniquely separate lens distortion from camera
tilt. A local homography can absorb some lens distortion, while wrong edges and
manufacturing deviations also produce residuals. Compare patterns across image
positions/views and validate any lens model independently. Joint faces at
different depths or orientations cannot automatically share one planar warp;
independently rectifying each face does not establish a common arm-coordinate
frame for inter-joint distances and angles.

### Correction order and next work

The **implemented** normalization is
`p_normalized = R(-theta) (p - p_J2) / mean(d_J2, d_J3, d_J4, d_J5)`,
where theta and the pixel diameters come from the original selected geometry.
Translation is relative to original J2, followed by rotation and uniform scale;
rotation and uniform scale commute after centering. It does not correct
perspective or lens distortion, and it does not resample the original photos.

If validated corrections become available, the intended sequence is:

1. Correct measured residual lens distortion for the matching photo pipeline.
2. Detect/refit geometry in corrected coordinates (or consistently transform
   the underlying observations); do not mix old and corrected coordinates.
3. Apply a justified common-plane perspective correction, or use a camera/3D
   model if the required joints are not coplanar.
4. Establish scale in that geometry, then express centers relative to J2 with
   J2→J3 horizontal. Do not reuse the original distorted mean diameter blindly.
5. Recompute center/angle comparisons using all seven images, checking whether
   correction explains the discrepancies before revisiting exclusions.

Surrounding-bolt selections and diagnostics have now been measured; no common
arm-plane or lens correction has been applied. The user enabled ellipse
detection on 2026-11-29; the annotation tool now proposes circles and ellipses.
No camera calibration or robot calibration has been changed.
For future captures, use a fixed camera facing the joint plane, diffuse light,
adequate bolt pixel resolution and a measured coplanar reference. Greater
distance reduces relative depth effects when resolution is maintained. Compare
fixed-camera repeats with changed-viewpoint repeats to distinguish capture/fit
repeatability from projection sensitivity. Processed iPhone photos may already
be corrected; use measured residual calibration rather than a generic profile.

## Open images and label joints

Double-click `start-photo-annotation.command` in the project root, then open
<http://127.0.0.1:8878>. The launcher preloads photos from
`image_analysis/joints/`, including HEIC. It runs only while its terminal is open;
Ctrl+C stops it. This is a local, loopback-only annotation server, independent
of the robot controller. Images are decoded in memory and never uploaded to
an external service or overwritten.

1. Select a photo from the dropdown, or use **Open images** / **Open folder**
   to add your own photos. Folder selection includes supported images in subfolders.
2. The local tool detects circles and ellipses when loading images. Click **J2**, **J3**,
   **J4**, or **J5**, then click inside or on the boundary of the desired circle.
   The fitted center is used, not your click position. Tagging J2 activates J3,
   then J4, J5 and J6; after J6 it returns to Select. Click any joint button
   to override the sequence. Reassigning a joint updates its existing feature.
   **Undo** restores both the assignment and active joint.
   Use **Custom pivot label** for passive pivots, or **Mark center** if no
   detected circle matches; manual marking remains approximate. Zoom with **+** and scroll
   the image for precise placement.
   Use **← / →** buttons or the keyboard's left/right arrows to change photos.
   Keyboard arrows keep their normal behavior while editing a field or dropdown.
   **Box zoom** lets you drag a rectangle around a detail; **Full image** fits
   the entire photo back into the viewport. Escape cancels a box-zoom gesture.
   Switching photos resets zoom. These controls also work in fitted-circle reviews.
   **Connect joints** draws segments between consecutively numbered labeled
   joints and adds distances and interior angles for each consecutive triple.
   For J2–J5 it creates J2–J3, J3–J4, J4–J5 and the angles at J3 and J4.
   Missing or duplicate labels are skipped, never bridged. The button toggles
   to **Disconnect joints**. Connections follow changes to the labeled centers.
   Export review includes their source-center IDs, pixel endpoints, lengths,
   and evaluated angles. These angles are **0–180° at the middle joint**,
   unlike the manual unoriented-edge angle tool's 0–90° convention. They are
   image-plane angles unless a valid planar reference is applied, not encoder
   angles. Connections are enabled separately for each photo.
3. Use **Select** and click a marker or its entry in the joint list to rename
   it with **Save label / accept**, or remove it with **Reject**.
4. **Export review** downloads the annotations as JSON, with source hashes and
   full-resolution, EXIF-oriented pixel coordinates. It omits photo bytes.
   To restore, open the same image set in the same order, then **Import review**.
   Export before closing; browser autosave is supplementary, and added images
   must be reopened after a refresh.

For a blank tool or a specific folder, run:

```sh
.runtime/image-analysis-venv/bin/python scripts/image_analysis/annotate.py
.runtime/image-analysis-venv/bin/python scripts/image_analysis/annotate.py /path/to/photos
```

HEIC/TIFF decoding requires this launcher. Portable generated review HTML also
offers file/folder selection for formats supported by the browser. The local launcher detects circles and ellipses for preloaded and newly opened images.
Browser-only file opening in portable HTML does not run the detector; use the
local launcher when adding photos for circle tagging.
The labels identify your selections, not automatically recognized robot joints.

Photos are organized under `image_analysis/joints/` for joint labeling and
`image_analysis/reference/` for the other project photos (IMG_1428–IMG_1432).
The original manual annotation export is preserved under
`image_analysis/annotations/robot-photo-review.json`.

### Refine approximate clicks with circle fits

```sh
.runtime/image-analysis-venv/bin/python scripts/image_analysis/refine_centers.py \
  image_analysis/annotations/robot-photo-review.json \
  --images image_analysis/joints --output .runtime/analysis/joint-circle-fit-new
```

This fits nearby central circular apertures, using the existing contour/residual
and coverage checks. It preserves manual centers and writes a separate proposed
review, never overwriting the original export. Green rings show fitted circles;
orange crosses retain your original clicks. Review the actual edge before using
a fitted center. Unfitted or ambiguous points remain unchanged and are flagged.
The aperture is assumed concentric with the intended pivot; this is not a
validation of physical axes or correction for perspective. This historical
refinement command remains circle-based; the annotation tool also offers ellipses.

### Plot exported centers and slopes

```sh
/Users/fio/.venvs/cad/bin/python scripts/image_analysis/plot_review.py \
  robot-photo-review-2.json --output .runtime/analysis/photo-review-2-plots-new
```

Produces PNG/SVG plots and CSV values for the original coordinates and a rigid
alignment with J2 at the origin and J2→J3 along positive X. Alignment translates
and rotates only; pixel distances are preserved. Photos missing J2 or J3 are
omitted from aligned plots. Slope is ΔY/ΔX with image Y positive downward;
vertical slopes are undefined. Only exported accepted segments are plotted.
Photo scale and perspective differences remain after alignment. The plotting
script uses the existing shared CAD environment for Matplotlib, separately
from the annotation tool and live controller.

To compare fitted bolt diameters within complete J2–J5 photos before choosing
a relative scale:

```sh
/Users/fio/.venvs/cad/bin/python scripts/image_analysis/compare_bolt_scale.py \
  robot-photo-review-2.json --complete-only \
  --output .runtime/analysis/bolt-scale-comparison-new
```

The comparison reports twice each selected circle radius (or area-equivalent
`√(major diameter × minor diameter)` for ellipse selections), the per-photo mean,
and within-photo spread. Manual marker radii are excluded. Equal physical bolt
size and consistent edge selection are assumptions; a scalar mean does not
correct perspective or depth differences. Scaling uniformly changes distances
but leaves slopes and angles unchanged. Ellipse area-equivalent size is still a
projected size, not a perspective correction or the true physical bolt diameter.

To apply that mean scale and compare the complete four-joint photos:

```sh
/Users/fio/.venvs/cad/bin/python scripts/image_analysis/normalize_review.py \
  robot-photo-review-2.json --output .runtime/analysis/mean-scaled-review-new
```

The order is subtract original J2, rotate by the negative original J2→J3 angle,
then divide all coordinates by the per-image arithmetic mean bolt diameter.
Outputs include center/slopes plots, coordinates in bolt-diameter units, link
lengths, scale-independent length ratios, interior angles, and transform
provenance. Original images and annotation exports remain unchanged. Checks
verify the origin/direction constraints, distance scaling, and preservation of
slopes, angles and length ratios. A stationary robot can still have different
projected geometry across viewpoints; the spread is not evidence of motion.

To plot line-axis directions and interior angles explicitly:

```sh
/Users/fio/.venvs/cad/bin/python scripts/image_analysis/plot_angles.py \
  robot-photo-review-2.json --output .runtime/analysis/photo-angles-new
```

For successive angular-exclusion sensitivity:

```sh
/Users/fio/.venvs/cad/bin/python scripts/image_analysis/outlier_sensitivity.py \
  robot-photo-review-2.json --output .runtime/analysis/angular-exclusion-new
```

Each step removes the largest standardized residual of the J3/J4 interior-angle
pair from its current median, with robust scales frozen to the original set.
The workflow stops at four photos and preserves source observations. It exports
each stage's center, slope, and angle plots, plus angle SDs, position spread,
link-length variation, and mean shifts. Later exclusions are sensitivity trims,
not statistically established outliers; reduced spread after selecting on the
same measurements does not establish improved accuracy.

Use a separate environment (tested with Python 3.14; the controller stays on its
existing Python version):

```sh
uv venv .runtime/image-analysis-venv --python python3.14
uv pip install --python .runtime/image-analysis-venv/bin/python -r scripts/image_analysis/requirements.txt
.runtime/image-analysis-venv/bin/python scripts/image_analysis/analyze.py image_analysis/joints/IMG_1427.HEIC --output .runtime/analysis/photo-review
.runtime/image-analysis-venv/bin/python -m unittest discover -s scripts/image_analysis -p 'test_*.py' -v
```

The output directory must be new. Original photos are never overwritten.
Without `--spec`, the overlay labels up to 40 circle candidates, ordered by
area. Inspect it before choosing regions or interpreting a distance. Detection
uses Canny contours and rejects poorly supported circle fits; occluded edges,
reflections and nested motor rings may still cause misses or false matches.

Straight edges are detected automatically using OpenCV's Line Segment Detector.
`--min-line-length 60` sets the minimum segment length in full-resolution pixels;
`--no-lines` disables the automatic line pass. Segments retain their endpoints,
lengths, and orientation clockwise from image horizontal, modulo 180 degrees.
LSD segments are detections, not manual robust fits, and do not claim fitting
residuals based on two endpoints.

Outputs:

- `overlay.png`: circles, nearby associated lines in blue, and candidate angle
  rays/arcs in magenta at circle centers.
- `lines.png`: all detected line segments and their IDs for reviewing selections.
- `measurements.json`: all features and candidate angle associations.

The automatic association selects two distinct nearby edge directions per
circle where available, filtering short chords and segments inside the joint
face. Parallel directions within 8 degrees count as one direction. These are
heuristic proposals: a table edge, cable, or neighboring part can be selected.
The two edge axes are translated to the circle center for drawing; the overlay
does not claim they physically intersect there. No angle is produced if a
second distinct nearby direction is unavailable.

Angles are the smaller angle between **unoriented image-plane axes**, from
0 to 90 degrees, with the supplementary angle also recorded in JSON. Endpoint
reversal does not change them. They are not signed joint rotations or encoder
angles. Perspective and incorrect edge associations can change the result.

Ellipse detection is **enabled by default** following the user’s 2026-11-29
request. The CLI automatic pass fits ellipses; `--no-ellipses` selects the
previous circle-only behavior. `--enable-ellipses` remains accepted. The local
annotation tool and portable review builder propose both circles and ellipses,
with separate candidate IDs. Existing selections and result folders are
preserved; an already-running annotation process must be relaunched to load
the new detector. Export any unsaved browser review before relaunching.

Ellipses render with their actual axes and orientation, support joint tagging,
auto-advance, connections and export/import, and show minor/major ratio when
selected. Exports include axis lengths, flattening and major-axis direction.
Nearly circular ellipses have poorly determined orientation. The ratio measures
apparent flattening; `acos(minor/major)` is only a weak-perspective tilt
approximation for a physically circular planar feature, not a calibrated tilt.
Ellipse centers are not generally the projections of physical circle centers.

For a targeted pass, supply `--spec path/to/selections.json`. Coordinates are
full-resolution, EXIF-oriented pixels, with x right and y down. Regions are
`[x,y,width,height]`. Candidate indexes are local to each region, sorted by area.
Example schema (illustrative coordinates, **not selections for the robot photos**):

```json
{
  "features": [
    {"name": "pivot_A", "kind": "circle", "roi": [100,100,300,300], "candidate": 0},
    {"name": "pivot_B", "kind": "circle", "roi": [500,100,300,300], "candidate": 0},
    {"name": "bracket_edge", "kind": "line", "points": [[100,500],[200,501],[300,502],[400,503]]},
    {"name": "link_edge", "kind": "line", "roi": [100,100,400,500], "candidate": 0, "min_length_px": 60}
  ],
  "angles": [["pivot_A", "bracket_edge", "link_edge"]],
  "distances": [["pivot_A", "pivot_B"]],
  "scale": {
    "points": [[100,600],[300,600]],
    "length_mm": 50,
    "assumption": "Reference and targets are coplanar and approximately frontoparallel."
  }
}
```

In a spec, a line can use an ROI for automatic detection or selected points for
robust fitting. Line candidate indexes are sorted by segment length within the
ROI. Explicit `angles` triples select the joint feature and two line features;
omit `angles` for automatic nearby association, or use `"angles": []` to turn
angle reporting off. A spec uses only its selected features, without adding a
full-image line pass. Ellipse specs are accepted unless `--no-ellipses` is set.

Omit `scale` to report only image-center distances in pixels. Every shape can
instead take manually selected `points`: at least five for an ellipse, three
for a circle, two for a line. Use many well-spread edge samples. Lines use a
Huber robust fit. Circle/ellipse fits are least squares; ROI detection screens
fit residuals and angular coverage, but manual point fits do not reject
outliers. Circles assume a front-facing circular feature; use ellipses for
oblique faces. The overlay is the required human check on selected edges.

The report records source hash, input selections, oriented image size, fit
parameters and RMS/95th-percentile pixel residuals. Residuals describe agreement
with selected edges, not uncertainty in millimeters. No lens calibration,
homography, perspective correction, or 3D reconstruction is performed. An
ellipse center can differ from the projection of the physical circle center.
Distances between centers at different depths are not physical joint lengths.
Do not use these outputs to change calibration or the provisional Home fit.

For better captures, photograph perpendicular to the plane containing the
target pivots, avoid the wide-angle lens, keep the whole reference visible,
and use diffuse light. Put a ruler or measured coin **in that same plane**;
a coin on the table does not scale raised motor faces. A coin's diameter gives
only a local scalar approximation. For future perspective correction, capture
at least four well-spread coplanar reference points with known coordinates.
Repeat photos and compare estimates before making physical accuracy claims.

Fitting API reference: [OpenCV shape descriptors](https://docs.opencv.org/4.x/d3/dc0/group__imgproc__shape.html).

## Interactive offline review

Build a portable review folder containing oriented photo copies and one HTML app:

```sh
.runtime/image-analysis-venv/bin/python scripts/image_analysis/build_review.py \
  image_analysis/joints/IMG_1425.HEIC image_analysis/joints/IMG_1426.HEIC image_analysis/joints/IMG_1427.HEIC \
  --output .runtime/analysis/photo-review
```

Choose a new output directory each time. Open its `index.html` in a browser.
There are no external scripts, uploads, controller APIs, or background services.
Keep the HTML and photo JPEGs together. Original HEIC photos remain untouched.
Use the same command with newly captured photo paths to build another review.

1. Enable **Show candidates** and click a circle/line to accept or reject it.
   Give accepted features labels and powered/passive/edge identities. Use
   **Mark center** for missed physical pivots and **Draw line** for two-point
   edge directions. Zoom in for precise placement. Manual centers are points,
   not newly fitted circles. Candidate circles show their fitted boundaries and accept clicks inside or on the ring.
2. Choose accepted centers and edges in **Measure selected geometry**. Name
   each measurement and save its angle or distance. Naming the same kind of
   measurement again replaces that photo's entry rather than double-counting it.
3. For a scalar reference, enter its known length and a coplanarity assumption,
   select **Set scale**, and click both ends. For perspective correction, enter
   the width and height of a physical rectangle and click its four corners in
   top-left, top-right, bottom-right, bottom-left order. Arbitrary quadrilaterals
   must not be declared rectangles. A ruler/coin alone cannot establish this plane.
4. **Rectified plane view** displays the selected rectangle front-on. Its image
   warp uses a triangular mesh approximation; measurements use the exact planar
   homography. Mark source-image geometry with this display toggle off. Changing
   references recalculates saved measurements; clear the reference to return to
   pixel distances. Plane correction is not lens-distortion correction.
5. For repeated photos of the same unchanged pose, enter the same **pose group**
   and measurement labels on each photo. The comparison reports mean, range,
   and sample standard deviation, grouping different correction methods/units
   separately. The current seven-photo analysis uses different views of a
   user-reported unchanged pose. Their scatter includes projection differences,
   not just measurement repeatability; confirm measurement-plane agreement
   before interpreting a grouped comparison as physical repeatability.
6. **Export review** saves selections, references, source hashes, calibration
   provenance, and evaluated results to JSON. Import restores only a matching
   photo/calibration set. Browser local storage also autosaves where permitted,
   but file-URL storage varies between browsers; exported JSON is the portable
   backup. Undo covers recent edits within the current session. Rejected features
   disappear and can be restored using Undo.

The UI requires visual verification in a real browser before relying on it.
Automated interaction tests use a DOM test double; they do not verify rendering.
Run its checks without installing Motion Studio dependencies:

```sh
node --test scripts/image_analysis/review_*.test.js
.runtime/image-analysis-venv/bin/python -m unittest discover -s scripts/image_analysis -p 'test_*.py' -v
```

## iPhone metadata and residual lens distortion

The supplied photos identify an iPhone 13 wide camera at 5.1 mm (26 mm equivalent),
4032 × 3024. The builder reads a limited camera/lens metadata allowlist, excluding
GPS. It does not extract usable distortion coefficients from these files or
interpret Apple's proprietary MakerNotes. Focal length and camera model alone
are not sufficient to determine a radial distortion model. The current images
receive **no additional lens correction**; they may already contain Apple's
processing. Do not apply a generic raw-lens profile to processed photos.

For residual distortion, capture at least 10 different views of a flat printed
checkerboard with measured square size. Use the same camera, zoom, resolution,
orientation, and photo-processing path as the measurement images. Cover the
center, corners and edges, with varied board tilts; keep the entire board sharp.
Reserve separate validation photos. Example for a board with 9 × 6 **inner
corners** and 20 mm squares (substitute your actual board measurements):

```sh
.runtime/image-analysis-venv/bin/python scripts/image_analysis/calibrate_camera.py \
  /path/to/checkerboard/*.HEIC --columns 9 --rows 6 --square-mm 20 \
  --output .runtime/analysis/iphone-residual-calibration.json
```

This outputs a provisional OpenCV camera matrix and distortion coefficients with
source hashes and reprojection errors. Low reprojection error is not proof of
physical accuracy: validate edge straightness and known lengths on withheld
photos, including the image edges. Focus changes and processing/zoom differences
can invalidate calibration even when EXIF lens metadata matches.

Supply a reviewed calibration with `build_review.py --calibration PATH` and a
new output directory. The builder requires exact camera/lens/focal metadata and
EXIF-oriented dimensions, and a profile explicitly marked `processed-photo` /
`exif-oriented`. It undistorts the photo before detecting features, so all review
coordinates refer to the corrected image. Uncalibrated selections cannot be
imported into a corrected review. Border pixels introduced by correction may be
black. Rectification then handles perspective separately in the UI.

References: [Apple camera calibration data](https://developer.apple.com/documentation/avfoundation/avcameracalibrationdata)
and [OpenCV camera calibration](https://docs.opencv.org/4.x/d9/d0c/group__calib3d.html).

### Tabbed annotation workspace

Launch `start-photo-annotation.command` and open `http://127.0.0.1:8878`.
The launcher prefers `robot-photo-review-2.json` in the project root, falling
back to `image_analysis/annotations/robot-photo-review.json`. Existing browser
autosave remains authoritative until you explicitly import a review.

- **Annotate:** J2–J5 selection, arrows, box zoom, joint connections and coin snap.
  Choose quarter, dime or custom diameter, zoom to the coin, activate **Click to
  snap coin**, and click a detected outer circle/ellipse. Verify the highlighted
  fit; embossed coin details can also produce candidates. The stored reference
  includes the fitted axes and source feature. This currently supplies a local,
  approximate area-equivalent scale; it does not rectify perspective. A metric
  rectangle plane takes precedence. Coin-based scaling of the saved projective
  analysis is not yet implemented.
- **Joint fits:** live close-up of the selected J2–J5 annotation and fitted outline.
- **Correction & 5× stretch:** saved per-joint triptychs, whole-image before/after,
  and separate metal/hole/drive overlays. Synthetic 5× distortion is illustrative.
- **Plots & exclusions:** saved position, angle and slope plots, with all seven
  images, one excluded, or two excluded; mean and sample SD are included.
- **Fit options:** existing interactive comparison with fit/correction toggles.
- **Live repeats:** measurements calculated from the currently edited annotations.
- **Settings:** per-feature URDF target and XYZ offset placeholders, in mm in the
  URDF base frame. Saved locally and in review exports; always unverified,
  disabled and unapplied pending physical mapping and plane registration.

Correction images and plots are explicitly **saved analysis snapshots**. They do
not regenerate when tags or scales change. Per-image overlays match source SHA-256;
new images show an unavailable message instead of another photo's results. The
server serves an allowlist of existing analysis assets, not the project directory.
Portable HTML retains live annotation/settings/coin controls but requires the local
launcher for saved-analysis tabs. No PDFs are needed for this browsing workflow.
J1 remains outside resting-pose analysis; no controller calibration is applied.

The joint-fit and correction tabs use J2–J5 buttons. Joint-fit close-ups can
show the saved central ellipse plus surrounding metal-head and hole-rim circle
(dashed) and ellipse (solid) fits. Missing/rejected fits are not synthesized.
The whole-image correction view uses a single original image with selectable
1× or synthetic 5× correction-displacement overlays. A display-only similarity
registration holds J2 and J3 fixed; original fits are dashed white and transformed
fits are colored. The background pixels stay original. This does not change the
measurement homography or the previous close-up exaggeration graphics.
Shared projective is the default **POR** in Fit options; **Off (original)**
retains source perspective. Affine remains an experimental comparison.
