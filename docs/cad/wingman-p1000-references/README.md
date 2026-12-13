# Wingman P1000 · Matching a pipette to public CAD

**Choose the [FOUR E’S Scientific 100–1,000 µL](https://www.amazon.com/dp/B01IP5Q8HU) for a first build with the handle intact.** It has the strongest link between a low-cost Amazon listing and an actual clamp. For a shorter rebuild that replaces the handle, see the [ONiLAB 7010101014](https://www.amazon.com/dp/B07HPJQD5H) below. Both are nominal 100–1,000 µL pipettes. Treat 10 µL as outside their rated range.

## Amazon US check · December 11, 2026

Both single units showed in stock when checked. The product images for both identify a separate tip ejector. Exact actuator travel still needs measurement.

| Listing | Selected option | Price shown | Dimensions field |
|---|---|---:|---|
| [FOUR E’S 4ESS-TB-GP-07-USA](https://www.amazon.com/dp/B01IP5Q8HU) | 07, 100–1,000 µL | $26.99 regular / $23.74 Prime | Product, 1.18 × 1.18 × 11.42 in |
| [ONiLAB 7010101014](https://www.amazon.com/dp/B07HPJQD5H) | 100–1,000 µL, single | $28.99 | Package only, 10.94 × 3.35 × 1.57 in |

## FOUR E’S Scientific · B01IP5Q8HU

The [Ender 3 build](https://github.com/mooseahhh/ModularLiquidHandler-Ender3/tree/cbf7b1eed6401f76534406efd6770aa35f895c2f) names the single-channel P1000 and describes water tests with the dial at 125 µL. [Line 8 of its parts list](https://github.com/mooseahhh/ModularLiquidHandler-Ender3/blob/cbf7b1eed6401f76534406efd6770aa35f895c2f/References/materials/BOM.csv#L8) gives the Amazon link and $26.99. The [catalog dimensions](https://www.amazon.com/dp/B01IP5Q8HU) of about 290 × 30 × 30 mm are useful only as a rough size estimate. The seller does not identify the section of the handle or the plunger position.

![Dimensioned fit gauge](four-es-opening.svg)

I extracted the inside edge from both planar ends of the [finished mount STL](https://github.com/mooseahhh/ModularLiquidHandler-Ender3/blob/cbf7b1eed6401f76534406efd6770aa35f895c2f/CAD/STL_files/pipette_mount_i2.stl). The same 64 vertices occur on each face. The [editable Fusion file](https://github.com/mooseahhh/ModularLiquidHandler-Ender3/blob/cbf7b1eed6401f76534406efd6770aa35f895c2f/CAD/F3D_files/pipette_mount_i2.f3d) includes a reference photo. The [early test plate](https://github.com/mooseahhh/ModularLiquidHandler-Ender3/blob/cbf7b1eed6401f76534406efd6770aa35f895c2f/CAD/STL_files/tests/pipette_holder_s2_i1_test_plate_to_measure_if_holder_fits_pipette.stl) has a different cutout.

| Measured feature | Size in mm | What it tells us |
|---|---:|---|
| Opening, X and Y spans | 33.73 × 26.58 | Asymmetric section including any fit allowance |
| Split in the clamp | 2.00 | Width before fastening |
| Source clamp depth along the pipette | 35.30 | Length of the source mounting block |
| [Plunger pusher](https://github.com/mooseahhh/ModularLiquidHandler-Ender3/blob/cbf7b1eed6401f76534406efd6770aa35f895c2f/CAD/STL_files/plunger_push_plate_i4.stl) | Ø23 face, 10 projection | Actuator contact pad only. Button diameter and travel remain unknown. |

### Check the handle before printing a housing

1. Print [the 3 mm gauge](four-es-p1000-fit.stl) flat at 100% on the MK3S. Use millimeters, 0.20 mm layers and no supports. Check the outside spans of 43.73 × 36.58 mm. The STL is a fit sample only and has no retention hardware.
2. With the disposable tip off, slide it gently from the nozzle end. Try both faces to match the handedness. Stop if the sleeve catches or the gauge must spread to pass. Check whether the fit changes along the grip. Measure each useful position from the free plunger face and mark which way the ejector faces.
3. Check the full length without a tip, the fixed hook, the two button centers and the stroke to each plunger stop. Verify ejector travel with the plunger held down and a dry tip fitted. Confirm actual tip loss before releasing the plunger. The reference build does not demonstrate this independent ejection sequence.
4. Refit the two supports and button contacts before using a different donor in V3. V3 assumes a circular Ø30 section 94 mm from the free plunger and Ø26 at 132 mm. The FOUR E’S mount supplies one contour at an unknown station. Neither model establishes the swept clearance at the wooden holder.

### Editable files and checks

- [Open profile DXF](four-es-p1000-inside.dxf) and [CSV coordinates](four-es-p1000-inside.csv) preserve the original XY origin and the gap between the endpoints. The CAD origin does not establish the plunger axis.
- [Closed gauge DXF](four-es-p1000-fit.dxf) uses a new rectangular exterior with 5 mm around the bounding box and a lower-left origin. The inner contour is translated by (+21.03266, +17.85126) mm. No scaling or clearance offset was applied.
- Both DXFs specify millimeters and passed an ezdxf audit. The 276-triangle STL passed checks for closed oriented edges, nonzero volume and matching top and bottom contours. No physical fit test has been performed. The displayed precision describes the source mesh only.

## ONiLAB · 7010101014 · B07HPJQD5H

The [Jubilee-drive build](https://github.com/zlite/Jubilee-drive/tree/c1dcc9846488e1d2ca3e23593f210ae45a7ee021) lists a $25 pipette. The [author’s short link](https://amzn.to/3Q2XR9Q) redirects to [B07HPJQD5H](https://www.amazon.com/dp/B07HPJQD5H), also identified as [7010101014](https://www.premiumvials.com/onilab-100-1000ul-high-accurate-pipettor-single-channel-manual-adjustable-variable-volume-pipettes-7010101014/). The author replaces the grip, modifies the piston tube and retains the tip ejector. See the [side-by-side photo](https://github.com/zlite/Jubilee-drive/blob/c1dcc9846488e1d2ca3e23593f210ae45a7ee021/comparison.jpg). This would be a separate mechanical design requiring new volume calibration and an independent actuator for the ejector.

| Measurement of the replacement parts | Size in mm |
|---|---:|
| [Printed body](https://github.com/zlite/Jubilee-drive/blob/c1dcc9846488e1d2ca3e23593f210ae45a7ee021/body.stl), X × Y × Z | 64.15 × 40.30 × 60.91 |
| [Connector](https://github.com/zlite/Jubilee-drive/blob/c1dcc9846488e1d2ca3e23593f210ae45a7ee021/connector.stl), X × Y × Z | 25.90 × 8.00 × 40.00 |
| Body bore at Z = 12.50 and 18.375 | Ø18.01 |
| Adjacent ejector passage at the same sections | 8.01 × 4.01 |
| Distance between passage centers | 13.81 |
| Ejector passage at Z = 39.10 | 10.01 × 5.51 |

These are STL sections of the printed housing. The bore and slot include clearance. The total tool length also includes the protruding lower assembly, motor and ejector. The intact grip and control strokes remain unverified. The [ONiLAB manufacturer](https://onilabus.com/products/onilab-lab-micropipette-adjustable-volume-single-channel-pipettors) advertises universal tips. Test the chosen rack and tip lot for seal and release.

## Other references

| Candidate | Evidence | Limitation |
|---|---|---|
| [Gilson PIPETMAN Classic F123602 refurbished](https://pipette.com/gilson-p-1000r.html) | [Gilson](https://www.gilson.com/pub/media/docs/PIPETMAN_CLASSIC_Specifications_LT801627_A.pdf#page=2) lists 284 mm and 120 g. The Opentrons [lower](https://github.com/Opentrons/otone_hardware/blob/5488af883a50c170301a0c1845abd50a51b9dfb3/models/Gilson%20Pipette%20clamp.STL) and [upper](https://github.com/Opentrons/otone_hardware/blob/5488af883a50c170301a0c1845abd50a51b9dfb3/models/Gilson%20Pipette%20clamp%28top%29.STL) clamps have internal spans of about 22.25 and 23.70 mm. | Neither filename identifies the exact Gilson variant. [Labnob also lists a P1000](https://labnob.com/products/gilson-pipetman-single-channel-pipette-2-10-20-100-200-1000?variant=48970470555899). Verify the part number. |
| [Eppendorf Research plus 100–1,000 µL](https://www.amazon.com/dp/B009EH0O60) | [Manufacturer sheet](https://www.eppendorf.com/product-media/doc/en/672922/Liquid-Handling_Technical-data_Research-plus_Eppendorf-Research-plus-Performance-Data-Sheet.pdf#page=2) lists 242 mm for the 1,000 µL single-channel model. | Useful length reference. No matching full handle profile established. |
| DragonLab / TopPette family | [Opentrons](https://github.com/Opentrons/otone_hardware/blob/5488af883a50c170301a0c1845abd50a51b9dfb3/models/DragonLab%20Pipette%20Clamps.stl) has 25.40 mm between opposing flats. [openUC2](https://github.com/openUC2/openUC2-OT2-PlateGripper/blob/cbebadc3fbe5263a7ef9bd77475b0f2181aa112d/PipetteTool/cad/pipette_tool.py#L62-L100) models a 24 mm section. | The former lacks an exact model match. The latter models 0.1–2.5 µL. Neither verifies a 7010101014 grip. |

Prices in the project parts lists are historical. No purchase has been made.

## Attribution

The FOUR E’S profile, gauge, drawing and coordinate files adapt the mechanical design of [mooseahhh, ModularLiquidHandler-Ender3](https://github.com/mooseahhh/ModularLiquidHandler-Ender3#license), licensed under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). They are shared under the same license. Changes include extracting the inner profile, replacing the exterior, reducing the depth, translating the gauge and adding dimensions. The original authors have not reviewed this adaptation.
