# Image based joint measurement and calibration evidence specification

Version 0.3 — 2026-11-29 — powered scope corrected to J2–J4 by the operator. **POR** means *process of record*: the reproducible reference workflow against which experiments are compared. POR v0.1 is the best-supported experimental workflow on the current seven photographs; it is not yet a validated robot calibration procedure.

## Identity migration (authoritative)

Schema `j2-j4-rigid-v2`: old J2 → J2; old J3 → J3; old J4 → **R34**, a rigid-link
feature not separately represented by a URDF joint; old J5 → **J4**. R34 is not
called a free motor or a measured joint angle. It remains optional perspective
and fit evidence, excluded from powered-center scale and connections. Its square
bolt pattern remains square; new J4 inherits the six-bolt pattern and the IMG_1427
occlusion flags of old J5. No J1, encoder, URDF-origin or saved robot pose changes.

Legacy review imports and browser autosaves migrate once by schema, preserving
feature IDs, source coordinates, fits, and archived obsolete lines/measurements.
Version 2 exports carry the schema on every photo. Raw legacy JSON and prior
analysis folders remain historical evidence; new outputs live in
`.runtime/analysis/j2-j4/`. Old mapping placeholders are archived; new J4 inherits
old J5's disabled mapping row, never old J4's row.

## 1. Purpose and deliverables

Turn multiple photographs of a stationary B601-RS into reviewed joint-center coordinates, link directions, relative joint angles, uncertainty summaries, and an auditable calibration-evidence package. Start with the left resting view, end effector pointing left, containing the three powered-joint features J2–J4 plus auxiliary rigid-link feature R34. This capture convention aids identification; it does not establish their motor identities or coordinate axes.

**Current scope disclaimer:** J1 is deliberately excluded from measurement and calibration. Take care to photograph the robot's left face as nearly face-on as practical, with the robot in its resting pose and the end effector pointing left; correct residual image projection using the reviewed bolt patterns. This does not estimate or validate J1. Preserve any existing J1 value unchanged, and never substitute zero for an unmeasured J1. The present deliverable is resting-pose geometry/calibration evidence only, not calibration across the operating envelope.

Physical joint-to-URDF mapping is deferred. The measurement workflow shall work now with the versioned J2–J4 photo labels; a Settings tab shall reserve explicit per-feature X/Y/Z translation constants for a later URDF-center mapping. Unverified mapping constants are not applied to accepted robot calibration.

The scale coin will be taped to the arm, with its reference face treated as coplanar with the measured joint plane. Record this operator-supplied mounting assumption; account for a material discrepancy from coin/tape thickness or stepped surfaces if discovered during validation.

The first release is an offline measurement and calibration-review tool. It shall not stream camera measurements into the motor control loop, move the robot, zero encoders, alter commissioned limits, or apply offsets when images are imported. Later reviewed integration may propose observable encoder-offset corrections and compare image measurements against recorded feedback. Real-time visual servoing is a separate project with timing, stability and fault-handling requirements.

Required outputs:

- Per-image source and corrected feature coordinates, fits, quality flags, transforms, scale references and exclusions.
- Three representations: oriented source pixels; metric/reference-plane coordinates; J2/J3-aligned comparison coordinates. Preserve transforms between them.
- Per-image centers, three link vectors, line directions/slopes, interior angles at the two middle pivots, and signed turning angles where their convention is established.
- Ensemble means, sample SD, covariance, retained/excluded counts and reasons; full-data, remove-one and remove-two sensitivity comparisons.
- Original/rectified overlays, joint close-ups, clearly marked 5× visualization, X/Y plots, angle plots and convergence/sensitivity plots.
- A versioned JSON measurement package, CSV tables, and human-readable report. Calibration eligibility is distinct from measurement availability.

## 2. Review of the proposed logic

The useful parts are repeated stationary captures; operator identification followed by fitted rather than manually clicked centers; known regular bolt layouts; separate metal-head and opening boundaries; common perspective correction; and reporting both position and angle scatter. All should remain.

The following changes are necessary:

1. **Correct perspective before final alignment and scaling.** Source labels and rough previews may be aligned for viewing, but the authoritative calculations use corrected centers. Perspective changes angles; translating/rotating a distorted image does not remove it.
2. **A virtual link through two centers is not another independent line fit.** Its endpoints determine it exactly. Fitting a visible physical arm edge is a separate optional measurement and must not be substituted silently.
3. **Preserve absolute orientation.** Setting J2 to the origin and J2→J3 horizontal intentionally removes translation and the first link's base-relative direction. Keep this comparison frame for the current resting-pose analysis. A fixed base reference or known fiducial is needed later if an absolute first-link orientation is required; it is not a prerequisite for the current relative-angle output. The aligned frame alone cannot recover the information removed.
4. **Do not assume photo labels equal motor numbers.** The current labeled spacing does not match the URDF motor chain. Defer physical correspondence work while preserving photo labels. Reserve settings for target URDF identity and center-translation constants; establish powered/passive identity and mechanical angle relations before promoting a mapped result to robot calibration.
5. **Outlier removal is not automatically an improvement.** A small SD after selecting on those same angles is not proof of accuracy. The retained final set needs an explicit selection policy and review record; preserve the untrimmed result.
6. **Multiple camera viewpoints are not identical-condition repeats.** Their spread contains projection/model errors. Nearby video frames are correlated and must not be counted as independent repetitions.
7. **Metric scale and camera calibration are different.** A ruler or coin provides a length reference in its plane; a single known length does not determine a general perspective transform or lens distortion.
8. **Calibrate the resting pose only in this phase.** Repeated stationary captures quantify resting-pose consistency and support observable corrections at that configuration. Generalization to other poses, backlash characterization and operating-envelope calibration are deferred; do not claim them from this result.

## 3. Capture and coordinate conventions

### 3.1 Stationary capture session

The operator records robot/tool identity, pose-group name, support/contact state, load, approach direction, settling interval, and whether the end effector points left. Retain the installed-tool identity and model/profile hashes. A repeat session should initially provide at least the seven independent captures used by the present benchmark; capture count alone does not establish validity.

Use a consistent lens, resolution, focus/zoom and image-processing path. Avoid changing digital zoom or stabilization mode within a calibrated session. Use diffuse illumination and preserve original resolution; clipped highlights, blur and occlusion must be flagged. Aim at the left face as nearly face-on as practical; do not use the images to infer or calibrate J1. Tape the coin to the arm in the joint measurement plane, with a visible, unobstructed perimeter. An independent base landmark is optional for this relative resting-pose phase and required only if absolute base-relative orientation is to be recovered. A table-mounted reference is not the specified setup.

Capture camera variation separately from mechanical repetition: one group has a stationary robot seen from multiple camera viewpoints; another records repeated approaches to the same robot pose with a fixed camera. Never pool these groups without identifying the different error sources.

If encoder comparison is requested, link each image or stationary group to an existing timestamped, read-only telemetry window and retain encoder mean, variation and timestamp uncertainty. Do not infer a valid encoder association solely from a filename or loose EXIF time. Import/startup must not connect hardware or enable torque.

### 3.2 Video extension

Support recorded-video frame selection as an explicit extension, with frame timestamp, original video hash, orientation, lens metadata and grouping. Select sharp, settled frames; count the capture group as the independent unit. Camera motion or changing digital stabilization invalidates reuse of a prior frame's transform unless tracking and validation establish consistency. Rolling-shutter deformation during motion is outside the initial stationary POR. No live feedback service is part of the first release.

### 3.3 Coordinate frames

- Source frame: EXIF-oriented full-resolution pixels, X right, Y down. Record mirroring; never silently flip handedness.
- Lens-corrected frame: optional, tied to an explicit compatible camera profile. Redetect/refit when this frame changes.
- Rectified plane frame: metric up to a similarity until a reference establishes scale and orientation.
- Comparison frame: J2=(0,0), J3=(positive X,0), image-downward Y retained for continuity with existing plots.
- Robot/model frame: an explicit, independently established transform and joint mapping; use model units and angle conventions. Do not relabel comparison coordinates as robot XYZ.

The user convention of positive right-hand rotation about robot Y approximately normal to the arm explains why J2/J3 alignment removes roll in the near-front view. It is not an exact camera Euler-angle solution. The fitter shall estimate geometry from evidence, not hard-code predicted joint-by-joint ellipse orientations from the earlier X/Y/Z hypotheses.

## 4. Feature fits and their roles

All feature families retain original clicks, ROI, edge samples/corners, fitted parameters, residuals, supported arcs/sides, fit method/version, review status and exclusion reason. Priors help find candidates; they do not prove feature identity or concentricity.

| Fit or operation | What it estimates | Current evidence and POR role |
| --- | --- | --- |
| Click-to-candidate circle selection | Operator identity plus fitted central aperture/cap center | POR central-center source for reproduction; retain circle as a physical-axis proxy, not proof of the axis |
| Nearby seed circle refinement | Least-squares circle from nearby contour samples | Historical recovery of vicinity clicks; proposal requires review |
| Central ellipse | Center, axes, direction, flattening and residual | Useful alternative/diagnostic; did not independently improve the seven-image angle scatter |
| Opening-rim circle/ellipse | Recess opening or visible rim/shadow boundary | Keep distinct from the metal head; bevel/shadow identity can be ambiguous |
| Metal-head circle/ellipse | Visible metal-head perimeter and center | Reviewed ellipse-derived head centers supply POR perspective evidence; contour and bounded radial-gradient searches were used |
| Local regular bolt-pattern similarity/affine/projective fit | Projected pattern center, distortion diagnostics | Optional alternative center source; J2/J3/J4 have six surrounding bolts; auxiliary R34 has four; not a whole-arm correction |
| Strict closed-contour drive hexagon | Six-corner drive-mouth candidate | Historical search found 3 candidates |
| Refined drive hexagon | More thresholds/convex hull candidates, then review | 61 proposals, 47 retained approximate fits; no complete three-joint coverage; off in POR measurements |
| Partial dark-edge drive template | Head-constrained hex hypothesis from two or more nonparallel supported sides | Diagnostic only: 141 hypotheses, 91 reached a search bound; never enters POR measurements |
| Robust physical-edge line | Straight visible edge from many samples | Optional independent check; different from the line connecting two joint centers |
| Shared affine correction | One image-wide uniform anisotropic deformation | Comparison mode; insufficient for observed position-dependent perspective |
| Shared projective correction | One common-plane metric rectification fitted across usable regular patterns | POR correction, conditional on validation; best supported by current held-out pattern tests |

Baseline primitive detection uses contour and fit-quality checks, including coverage. These software thresholds are detection heuristics, not calibration acceptance tolerances. Preserve an unresolved state instead of silently weakening thresholds or completing hidden edges. The current 1427 occluded group has no accepted metal-head pattern; its central point may be transformed using other patterns, but must be flagged as lacking local validation. The user-mentioned J6 has no separately validated mapping in the present J2–J4 dataset.

Highly reflective metal can look black. Dark gaps and dull gray arm surfaces are useful segmentation cues but not definitive material labels. A fitted closed ellipse or convex hull does not demonstrate that its entire physical boundary was visible. Under perspective, an ellipse's geometric center can differ from the projection of the physical circle center; transforming the current circle center does not automatically fix this bias. A future edge-refit/physical-circle-center method must be tested as a separate branch.

## 5. POR v0.1 and allowed experiments

### 5.1 Authoritative processing order

1. **Ingest and freeze sources.** Hash images/recordings and preserve orientation, dimensions, metadata and capture grouping.
2. **Apply compatible lens calibration if available.** POR reproduction currently uses no added lens correction. Do not apply a generic raw-lens correction to processed phone photos. If calibration is enabled, redetect in the corrected image coordinates.
3. **Identify features.** Select the joint button and click within/on a candidate; auto-advance to the next label; permit explicit override and undo. Resolve overlapping candidates in a zoomed view. The saved center comes from the selected fit, not the click location.
4. **Review boundary families and correspondence.** Distinguish central feature, opening rim, metal head and drive; assign physical pattern membership/slot with missing slots retained. Use six bolts each for J2, J3 and J4, and four for auxiliary R34. Do not invent an unobserved bolt or a cross-image physical slot match.
5. **Estimate one shared projective transform per image.** Use reviewed surrounding metal-head centers and regular polygon geometry. Each pattern has independent position, orientation and radius. Fit residuals in original observed pixels. Do not include agreement of central joint angles or repeated-photo means in this objective.
6. **Validate and qualify the transform.** Check invertibility, denominators, conditioning/bounds, spatial coverage and held-out whole-pattern error. Current complete-pattern admission is at least five of six centers, or all four for auxiliary R34; require spatially separated usable patterns. Fewer than three usable groups is not eligible for automatic POR approval. If common-plane evidence fails, leave the image uncorrected/flagged; do not silently substitute affine or baseline results.
7. **Transform joint centers and reference geometry.** Apply the same coordinate chain to centers, boundary samples and scale-reference samples. Preserve both raw and corrected values. The POR central-center estimator remains the reviewed original circle-center proxy so correction comparisons do not also change the center estimator.
8. **Determine scale.** For relative reproduction, compute the mean area-equivalent diameter of the three transformed J2/J3/J4 original central-circle boundaries. For metric analysis, use the approved coplanar reference instead. Do not apply both divisors or borrow a previous image's scale silently.
9. **Create output frames.** Preserve rectified plane coordinates and any independently established base reference; label the latter unavailable when absent. Separately subtract corrected J2 and rotate the corrected J2→J3 vector horizontal; apply the selected uniform scale. Keep the inverse transformation and frame name.
10. **Construct links and measure.** Form only J2→J3 and J3→J4 from corrected centers. Do not draw lines to/from R34. Calculate these two line directions/slopes and the geometric interior angle at J3 with explicit conventions. J4 motor angle is unobserved without a downstream orientation reference. Use `atan2` for directions; vertical slopes are null, not infinity. Keep radians for robot-facing APIs and degrees for plots.
11. **Aggregate and review exclusions.** Group compatible stationary captures and processing configurations. Generate all-data and sensitivity results before choosing a final retained set.
12. **Export evidence and eligibility.** Include the settings, source hashes, full-data result, selected result and validation findings. Creating an export never applies robot calibration.

For a source pixel p, the comparison coordinate is `q = s R(-theta) [H(U(p)) - H(U(p_J2))]`, with homogeneous division after H. U is the optional lens correction; theta is obtained from the corrected J2→J3 vector; s is either mm per rectified unit or inverse corrected mean-bolt diameter. If H already maps to millimeters through a metric planar reference, s=1. Uniform scaling can commute with translation/rotation when applied consistently; it cannot replace the nonlinear perspective step.

### 5.2 Switches and dependencies

Provide named, versioned presets: **POR v0.1**, **Original uncorrected baseline**, and **Custom experiment**. Existing comparison defaults may remain correction-off until a reviewed POR run is selected; never silently change an old saved review's method.

Expose central circle/ellipse/pattern-center alternatives; opening/head/drive layers; same-sample circle/ellipse boundary comparison; local similarity/affine/projective pattern fit; shared off/affine/projective correction; camera calibration; scale-reference mode; alignment frame; and exclusion policy. Display switches must be separate from computational switches. Hex and partial-hex diagnostics remain off for POR measurement.

Method changes recompute only dependent outputs, preserve the prior run, and record a new settings hash. Ordering is dependency-constrained: an experiment may change estimators and compatible stages, but cannot apply a calibration to stale coordinates or apply lens correction after detection without transforming/refitting consistently. Missing dependencies disable that branch with an explanation; no hidden baseline-center fallback. Explicit mixed-method fallback is labeled and ineligible for unattended calibration approval.

## 6. Scale-reference ROI requirements

Existing software provides manually selected known-length endpoints and four-corner rectangular plane references. The new capability is ROI-assisted reference detection, review and integration with the shared projective transform, including recorded-video frames.

The specified coin setup is taped to the arm and coplanar with the joint measurement plane; no table-plane assumption is used. The GUI shall record the mounting/plane assumption and offer **US quarter**, **US dime**, **mm ruler**, **inch ruler**, and **custom known length/diameter**. Nominal US coin diameters are quarter **24.26 mm** and dime **17.91 mm**, per the [U.S. Mint](https://www.usmint.gov/learn/coins-and-medals/circulating-coins/coin-specifications). The user must confirm coin type; allow a measured override and uncertainty. Nominal coin size is not a certified metrology reference.

Workflow: draw an ROI → choose reference type and physical plane → detect candidates → inspect/edit the actual perimeter or tick locations → enter/confirm dimension and units → accept. The ROI merely restricts the search; its box edges are not the measured reference endpoints.

- **Coin:** fit the outer perimeter, not design details or shadow. In an oblique view use ellipse boundary samples; after plane correction calculate an area-equivalent diameter and test residual roundness. `s_mm = known_diameter_mm / rectified_diameter`. A residual ellipse after correction may indicate a different plane or bad boundary; do not average it away. One circle alone is not the POR method for general plane rectification.
- **Ruler:** detect the baseline and several ticks, let the operator confirm tick identities/spacing and the usable span, and fit known physical positions to rectified tick positions. Report residuals and uncertainty over a long visible span. Do not rely on unreviewed OCR or assume the ROI spans one unit. Inches convert using 25.4 mm/inch. Allow manual endpoints as a transparent fallback.
- **Known rectangle/fiducial:** the existing four-corner workflow can supply a metric plane transformation, subject to coplanarity and point-order validation. Do not double-rectify it with another transform.
- **Multiple references:** fit/check them together in the same plane and flag disagreement. Keep reference calibration/nominal-size uncertainty and depth-placement uncertainty in the budget.

Store ROI, feature points, dimensions, units, detection method, scale uncertainty, plane identifier, transform chain and acceptance record. If reference depth differs or the plane is unresolved, metric results remain unavailable; relative/angle results may still be exported with appropriate flags. Do not claim millimeters from central-bolt diameter until that physical diameter and boundary identity have been independently established.

## 7. Statistics, exclusions and uncertainty

Each pose group shall show per-joint X/Y, two link directions/slopes, and the interior angle at J3. Plot retained mean, mean ±1 sample SD (n−1), and excluded observations as gray crosses. J2 and J3-Y constraints must be labeled fixed by construction. Show position covariance/coordinate spread; do not interpret constrained zeros as accuracy.

For consecutive corrected vectors a and b, the signed turn is `atan2(a_x*b_y-a_y*b_x, a·b)` with the coordinate handedness recorded. The interior angle uses the vectors from the middle pivot toward its neighbors. Do not mistake an unoriented line-axis angle (modulo 180°), an interior angle (0–180°), and a signed motor rotation for interchangeable quantities.

Compute per-image angles first, then summarize them. Also allow angles from the mean geometry, but label them separately: a nonlinear angle of averaged centers need not equal the mean of per-image angles. Treat wrapping with circular/axial statistics when needed. Preserve paired observations and covariance across joints; common transforms and scale errors correlate the outputs.

Outlier policy:

1. Reject or quarantine objectively unusable features/images for recorded reasons such as occlusion, blur, incorrect identity, failed transform or incompatible reference plane.
2. Report all remaining measurements as the default result. A robust estimate may be offered, with its method and weights recorded.
3. Reproduce the current remove-one/remove-two diagnostic: sequentially remove the largest distance of the corrected J3 interior angle from current medians, standardized by frozen full-set 1.4826×MAD scales. A zero robust scale must be handled explicitly, not divided by zero.
4. Do not hard-code photo numbers or label this a significance test. This rule currently selects 1436 and then 1437. Never keep removing points simply until SD meets a target.
5. Final export contains both all-data and selected results, every excluded ID/reason and the review decision. A flagged point is not necessarily an erroneous measurement; see [NIST outlier guidance](https://www.itl.nist.gov/div898/handbook/eda/section3/eda35h.htm).

Convergence plots shall separate (a) changes as genuinely independent captures are added and (b) changes caused by removing selected observations. Report means as well as SD, position RMS and validation error. Removal-induced narrowing is not statistical convergence.

Uncertainty must distinguish sample scatter, uncertainty of an ensemble mean, reference-scale uncertainty, feature/transform uncertainty and systematic errors. SD/sqrt(n) is not a complete accuracy estimate, especially for correlated video frames or post-selection means. Perturb/refit boundary evidence and the full transform chain to estimate within-image covariance; resample independent capture groups for between-capture uncertainty. Assess systematic error against independently measured resting geometry/angles and withheld resting-pose captures. Validation in other poses is deferred. Establish an uncertainty budget and acceptance thresholds from the intended robot accuracy requirement before promoting a result.

### Current J2–J4 benchmark, not an acceptance threshold

All seven photos: geometric J3 interior angle mean **17.94232°**, sample SD
**0.03995°**; J4 position RMS **0.05326 D**. D now averages only the three
powered-joint central bolts after transformation. Baseline J3 SD is 0.33406°;
shared-affine SD is 0.26158°. Shared projective is POR.

The revised single-angle ranking excludes IMG_1438 first (n=6, J3 SD 0.02841°,
J4 RMS 0.04407 D), then IMG_1434 (n=5, J3 SD 0.01649°, J4 RMS 0.03448 D).
These are sensitivity exclusions, not automatic rejection. Old 1436/1437
rankings and the old J4-angle statistics are superseded. Removing observations
selected on this angle can bias the retained mean and reduce SD by construction.

## 8. From image measurement to robot calibration

### 8.1 Required correspondence and observability

Physical mapping is deferred to a later task; the current resting-pose measurement pipeline shall not wait for it. When mapping is undertaken, create a reviewed feature-to-model map containing image label, physical feature identity, powered/passive role, model link/axis, face normal, center/plane offset, sign convention and any linkage relation. A visible cap may be concentric with a motor without lying at its URDF origin. Validate the map against CAD/physical evidence rather than forcing measured spacings to the model.

Retain independent scale evidence and any available base orientation. J1 is explicitly out of scope and remains unchanged. A planar side view may observe only a subset of motor angles; axial/wrist rotations and depth motion can be invisible or ambiguous. Do not fill unobserved J1/J5/J6 or a tool pose with inferred certainty. For a future full 3D model-based mode, use verified 3D–2D correspondences and compatible intrinsics, check alternative pose solutions, and validate on independent landmarks. [OpenCV PnP](https://docs.opencv.org/4.x/d5/d1f/calib3d_solvePnP.html) describes the corresponding camera-pose problem; [homography documentation](https://docs.opencv.org/4.x/d9/dab/tutorial_homography.html) explains the planar restriction.

### 8.2 Settings tab for deferred center mapping

Provide one row per powered photo feature J2–J4. The fields are: enabled, photo label, target URDF link/joint/landmark, `offset_x_mm`, `offset_y_mm`, `offset_z_mm`, offset frame, mapping status, evidence/note and revision. Offsets are translation vectors **from the image-measured physical feature center to the desired URDF center**, not encoder-angle offsets. Initial numeric entries are 0 mm, but rows are disabled and marked **unverified**; zero placeholders must not imply known coincidence. Target URDF identities remain unset until selected, rather than assuming the photo label is a motor ID.

For the current fixed resting pose, use the URDF base/model coordinate frame as the explicit offset frame. Display its axis directions and handedness in the Settings tab. A separate plane-to-model registration must supply R and t before offsets can be interpreted in that frame:

`p_urdf_i = R_model_from_plane * [u_i_mm, v_i_mm, 0] + t_model_from_plane + delta_i_model_mm`

Here `[u,v,0]` is a point on the selected metric measurement plane; it is not a recovered 3D joint center. `delta_i_model_mm=[offset_x_mm,offset_y_mm,offset_z_mm]` supplies the later measured/known center displacement. Account explicitly for image-downward Y when defining the right-handed model transform. Without a verified registration, the settings may be saved but mapped coordinates remain provisional/unavailable. A single side view does not measure the out-of-plane offset; Z is a user/CAD-supplied constant, not a depth estimate from this workflow.

Keep measured centers, translated URDF-center candidates and any resulting mapped angles as separate output layers. Apply center translation before recomputing model-relative link vectors/angles. Changing settings invalidates derived mapped results only and never modifies raw fits, the POR rectification or encoder configuration. Export the offsets, frame, registration, revision and verification state. Provide reset-to-placeholder, enable/disable and before/after visualization. Do not infer an encoder-angle correction from these translations alone.

These base-frame constants are scoped to the resting configuration. If articulated multi-pose mapping is added later, introduce verified link-local offsets transformed by forward kinematics; do not reuse fixed base-frame vectors unchanged through arm motion. J1 has no enabled calibration row and is not included in an offset proposal.

### 8.3 Compare before proposing offsets

Import the reviewed measurement package as a read-only overlay in Motion Studio. Show model-predicted geometry and measured geometry with residual vectors, angle differences, uncertainty and unobservable components. Associate it with the recorded encoder state, installed tool, model/profile versions and physical support/load state. A stale or mismatched package is still viewable evidence but is not calibration-eligible.

The existing powered-joint conversion is `q_model = model_sign * q_raw + model_offset`. A candidate offset change is meaningful only after measured geometry has been converted into the same observable model coordinates. A photo interior angle cannot simply be added to an encoder zero. Preserve `home_reference` display conventions and distinguish encoder offsets from `cad_joint_origins`, camera extrinsics and a saved pose.

For this phase, estimate only identifiable resting-pose quantities from repeated captures of that resting configuration. Hold motor signs, J1 and commissioned limits fixed. Record load, support and approach conditions; a resting-pose correction must not be represented as compensation for general backlash or flexure. Use weighted residuals/covariance when justified, report identifiability and validate on withheld resting captures. Multiple distinct poses and checks of pose-dependent residuals are a later extension, not a prerequisite to the current offline resting-pose deliverable. Do not use the same model constraints both to manufacture the image measurement and to claim independent calibration agreement.

### 8.4 Calibration proposal and application boundary

Export a proposal with affected observable joints, before/after offsets, supporting measurements, uncertainty, hold-out results, tool/profile hashes and rollback information. Require explicit review of that concrete proposal through the existing guarded calibration workflow before any application. A specification or image import does not authorize motion, motor zeroing, gain changes, limit changes, or restarting a connected controller. These constraints follow this repository's AGENTS.md and commissioned calibration policy.

Keep camera/geometry processing outside `hardware.py`'s CAN loop. Do not introduce background services. Loading a measured/editor pose must not command it. Wingman remains six-motor hardware: never query or command J7. Do not modify the immutable limit recording, preserved home-reference evidence or CAD corrections as a side effect of this work.

## 9. GUI and software plan

### Release A: reproducible offline measurement

Extend the existing `scripts/image_analysis/` workflow rather than creating another application/service. Consolidate the session's reviewed boundary-separation/refinement steps into maintained modules and explicit configuration; do not depend on undocumented one-off scripts in `.runtime/analysis/`.

The GUI shall include the deferred mapping Settings tab described in §8.2, showing J1 as excluded and the mapping as provisional. It shall provide: folder/image import and later recorded-video selection; joint buttons with candidate snapping and auto-advance; candidate disambiguation; keyboard photo navigation; box zoom/unzoom; ROI review of each boundary family; quality flags; reference ROI/type/dimension controls; a visible ordered pipeline with computational toggles; POR/custom presets; common-image method comparisons; all/exclude-one/exclude-two plots; and versioned import/export. Before/after and 5× views must remain separate, and synthetic images must never enter detection or calibration.

Reuse `analyze.py`/`refine_centers.py` for feature primitives, the boundary/drive modules for reviewed alternatives, `rectify_joint_plane.py` for shared transforms, `review_math.js` and `comparison_math.js` for checked geometry, and existing plot scripts for exports. Explicitly integrate existing script-only stages with the GUI; do not describe them as already automatic GUI features.

### Release B: read-only robot comparison

Add an evidence-import control in a focused Motion Studio panel, with shared state in `web/src/main.jsx`. Validate the package/version and render measured/model overlays without changing the active pose or hardware. Mapping and observability must be established before displaying motor-angle discrepancies. Use existing read-only telemetry exports where possible.

### Release C: reviewed calibration proposals

Add resting-pose-only offline estimation and proposal review after the applicable physical mapping, uncertainty and withheld resting-capture validation pass. J1 and operating-envelope calibration remain excluded. Application must reuse existing guarded calibration paths. Real-time image feedback is out of scope for these releases.

## 10. Export contract and acceptance checks

The versioned package shall include:

| Group | Required fields |
| --- | --- |
| Identity | Schema/version, POR or custom settings/hash, capture/session/pose group, tool, model/profile hashes |
| Sources | Image/video hashes, timestamps/frame IDs, orientation/mirroring, lens/calibration compatibility |
| Features | Labels/physical roles, ROIs, raw samples, fit alternatives, accepted selection, coverage, residuals, occlusion/review flags |
| Transforms | Lens profile, source coordinate frame, homography and fit evidence, reference plane, scale, base/aligned transforms and inverses |
| Measurements | Per-image center coordinates with units/frame, vectors, slopes, line/interior/signed angles, nullable unobservable values |
| Statistics | All-data and selected means/SD/covariance, independent-group count, uncertainty method, complete exclusion audit and sensitivity stages |
| Integration | Scope=resting_pose_only, ignored motor J1, provisional/verified feature-to-model map, per-feature XYZ offsets in mm with frame and revision, plane registration, encoder association, observable joints, calibration eligibility, reasons and optional separate proposal |

Do not serialize nonfinite numbers or silently convert unavailable data to zero. Store averages of measurements separately from an optional single best-fit geometry; their nonlinear relations need not coincide exactly. A measurement export may succeed with `calibration_eligible=false` and a readable list of missing evidence.

Acceptance checks for implementation:

1. Current-schema seven-photo POR reproduces the revised full-data metrics and exclusion sequence within numerical tolerances, without altering sources or optimizing on angle agreement.
2. Synthetic known homographies, scale references and joint layouts recover geometry; tests cover correction-before-alignment, unit conversion, angle wrapping, reflection and degenerate references.
3. Circle/ellipse/hex toggles preserve provenance, cannot mix stale coordinate systems, and never silently substitute unresolved centers.
4. Coin/ruler ROI workflows detect/review actual geometry; ambiguous ticks, wrong planes, missing references and unsupported coin identity block metric calibration eligibility.
5. Plot means/SD match exported retained rows; excluded observations remain visible; no plot or trim changes fitted per-image corrections.
6. Real-browser review verifies snapping, ROI editing, arrows/zoom, toggles and import/export. Current DOM-double tests are not a substitute for that check.
7. Read-only robot import cannot connect, enable torque, change calibration or issue motion. J1 remains unchanged. Wrong tool/profile or absent verified mapping cannot produce approved motor-offset changes; missing base orientation blocks only quantities that require it. Unverified zero XYZ placeholders cannot be treated as measured offsets.
8. Before Release C, define required angular/position accuracy, acceptable systematic uncertainty and validation residuals from the actual use case. Current seven-image SD is evidence for choosing a method, not the acceptance threshold itself.

## 11. Decisions needed before calibration eligibility

The operator has set the present scope: ignore J1; capture the left face near face-on; correct residual projection; calibrate only the resting pose; tape the coin to the arm in the joint plane; and defer physical joint mapping using a Settings-tab XYZ-offset interface. Implement the offline resting-pose workflow under these assumptions. Later motor-calibration promotion requires verified feature/URDF correspondence and plane registration, populated/verified translation constants, encoder association, an accuracy target and a reviewed retained set. A fixed base reference is additionally required only for absolute orientation quantities. Validation across other poses is deferred.

Supporting evidence and existing artifact links are in [README.md](README.md). No software feature described as a requirement in this specification is implied to be implemented merely by inclusion here.

## GUI implementation status (2026-11-29)

The annotation GUI now has live joint-fit close-ups, coin-boundary snapping,
review-exported deferred mapping settings, and tabs for existing correction,
exaggeration, fit-option comparisons and plots. Saved analysis views are labeled
snapshots and are not recalculated from edited annotations. Coin snapping currently
stores an approximate local area-equivalent scale; carrying the coin boundary
through the projective transform for global metric output remains pending. The
settings remain disabled/unverified; no physical mapping or encoder update occurs.
