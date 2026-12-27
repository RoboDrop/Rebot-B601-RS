# V6 R5 · What changed from R4

Updated December 22, 2026. The StepperOnline order was cancelled, so R5 fits the two motors bought on eBay. The pipette receiver, mount, deck, cover, plunger clamp, sensors, board layout and travel are the same as R4.

**The motor shapes come from drawings. Measure both motors when they arrive, before printing.**

## Motors

| |P, plunger|E, ejector|
|---|---|---|
|R4|StepperOnline 28LN24L01-233|StepperOnline 25LN48L01-334|
|**R5**|[35 mm non-captive NC35-120](https://www.ebay.com/itm/327118434514)|[Haydon Kerk 25443-12-905](https://www.ebay.com/itm/287382605909), used, one of four|
|Drawing|[35BYZ-80](https://www.robotdigg.com/product/1147/12V-35-captive-or-non-captive-linear-pm-stepper-motor), from another seller of the same model|[Haydon 25000 datasheet](https://www.wexon.fi/media/hexaattachment/products/attachments/616f82f2-252b-11ed-923e-00155d0f0200.pdf)|
|Body|Ø28 × 30.8 → Ø35 × 22.2 mm|Ø25.2 × 14.3 → Ø25.4 × 16 mm|
|Ear holes|46 → 42 mm apart|34.9 → 35 mm apart|
|Full step|0.0417 → 0.0254 mm|0.0254 → 0.0127 mm|
|Coil|0.46 A, 10.6 Ω → 0.34 A, 35 Ω|0.50 A, 7.2 Ω → 0.16 A, 72 Ω|
|Published thrust|40 N at 100 steps/s → 50 N at 200|30 N at 100 steps/s → 57 N at 100|

## Printed parts

Reprint three parts. [This plate](MK3S/split/R5_reprint_only.3mf) holds all of them, about 6 hours and 48 g of PLA in the reference slice.

|Part|Change|
|---|---|
|`03_P_frame`|42 mm holes for M3 at 40°, 17 mm center bore, shallow relief behind the motor's plastic tabs, plate 2 mm taller, chamfer under the E guide removed|
|`06_E_frame`|35 mm holes at −30°, 17.5 mm center bore, plate 6.5 mm taller|
|`07_E_slider`|Stem 3 mm longer, M3 nut slot instead of M2.5|

Keep `01_mount`, `02_deck`, `04_cover`, `05_P_clamp` and the fitted Jubilee body. Their STL files are identical to R4. If you printed the R4 clamp and ejector frame plate, keep the clamp and discard the frame.

## Hardware

* **Cut the 5.5 mm M3 tip off the P screw.** The screw is 120 mm plus the tip. Untrimmed, it reaches through the back wall of the cover. Put the uncut plain end in the clamp. See [step 3](ASSEMBLY.md#assembly-order).
* P flange screws are now two M3×12 buttons with M3 nuts. M4 heads do not fit beside the wider can.
* The E output nut is now M3 instead of M2.5.
* Bolt Depot changes: M3×12 buttons 2 → 4, M3 nuts 12 → 15, M4 nuts 4 → 2. The M4×16 buttons and M2.5 nut are gone.

## Wiring

* **P:** cut off the white plug and solder the four leads. Yellow and red are one coil, grey and blue the other.
* **E:** the motor has a 4-pin JST ZH connector. Pins 1 and 2 are one coil, 3 and 4 the other. The list adds one cable for it. Skip that if the eBay lot includes leads.
* The two Molex parts for the old P plug are gone. The [DigiKey import](DigiKey-R5.csv) replaces the R4 file.

## Settings

|Setting|R4|R5|
|---|---:|---:|
|P driver reference, maximum|0.250 V|0.187 V|
|P driver reference, start here|Not set|**0.163 V, 0.30 A**|
|E driver reference, maximum|0.272 V|0.087 V|
|P counts per mm at 1/16 step|384|629.92|
|E counts per mm at 1/16 step|629.51|1,259.84|

Counts recorded for the R4 motors do not transfer. The [count table](source/positions.h) is still unset.

## What got better and worse

* **Better:** the ejector should hold about 26 to 31 N at the button, against about 16 N by the same estimate in R4. The E guide clears the P motor by 3.6 mm instead of 2.3 mm.
* **Worse:** power. With both motors on and hot, the estimate is 0.97 A on a 1 A supply and fuse, up from 0.71 A. Run P at 0.30 A and turn E on only while it moves. Long holds are then about 0.62 A. See [the power table](ELECTRICAL.md#electrical-feasibility).
* **Worse:** the tool is about 38 g heavier, 894 g by estimate. The P motor's 95 g is a guess, because its drawing gives no mass.

## Measure when the motors arrive

|Motor|Check|Expected|What it affects|
|---|---|---:|---|
|P|Ear hole spacing|42.0 mm|`03_P_frame`|
|P|Boss at the mounting face|Ø16.5 × 4.5 mm|17 mm bore in `03_P_frame`|
|P|Can diameter|35 mm|3.1 mm gap to the deck|
|P|Screw diameter and length|3.5 mm, 120 mm plus 5.5 mm tip|Clamp bore and trim|
|P|Wire block, reach from center|About 22 mm, scaled from the drawing|Space under the E guide|
|P|Yellow–red, grey–blue|About 35 Ω each|Coil pairs|
|E|Ear hole spacing|35.0 mm|`06_E_frame`|
|E|Boss at the mounting face|Ø17 × 6 mm|17.5 mm bore in `06_E_frame`|
|E|Mounting face to shaft shoulder, retracted|About 20 mm|`07_E_slider` length|
|E|Shaft thread|M3 × 0.5, 5 mm long|Nut slot|
|E|Pins 1–2, 3–4|About 72 Ω each|Coil pairs|

## Checks

The rebuilt model has 80 bodies. No overlaps appeared in the sampled positions, the continuous motion sweep or the assembly steps. The [engineering report](ENGINEERING.md) has the numbers. These are CAD checks only. Neither motor has been measured, fitted or powered.

Two purchasing figures are not confirmed. The eBay amounts are listing prices, not receipts. The E cable price comes from a sister part, because DigiKey blocked the page check.
