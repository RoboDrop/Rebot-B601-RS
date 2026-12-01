# Pipette body with the v2 lower section

`fidelity_with_v2_lower_mm.stl` completes the supplied fidelity body with the
lower chamber, collar and bare nozzle from the user-selected
`best_estimate_pipette_v2_symmetric_mm.stl`. All dimensions are millimeters.

The fidelity head, controls and grip remain authoritative. The reference's
upper body is used only to register coordinate frames, then discarded. A rigid
trimmed fit of the overlapping bodies establishes orientation and axial position;
the area centroids of 11 neck sections at fidelity Z=20–40 mm establish the final
lateral position. There is no scale, mirror, deformation or invented connector.
`registration.json` retains the final transform and hashes of both source meshes.

The registered reference is clipped below fidelity Z=40 mm and Boolean-unioned
with the entire fidelity solid. The overlap lies inside the neck, removing the
old bottom cap and duplicate internal surfaces. Above the clip plane the
original surface is preserved. `manifest.json` identifies the completed solid
and the estimated bare-nozzle reference; it is promoted to Motion Studio by
`scripts/build_wingman_assets.py --attachments`. Collision meshes are regenerated
from the same completed source as the visual mesh.

To reproduce the union, install `requirements-cad.txt` into an isolated CAD
environment and run its Python with:

```sh
python scripts/build_wingman_assets.py --reconcile-pipette
```

The fit reconciles two estimates, not physical measurements. No disposable tip
or physical mass/COM/inertia is inferred. The harness design is unchanged and
its original fit qualification does not automatically extend to this completed
shape. Physical fit and the actual operating TCP still require measurement.
