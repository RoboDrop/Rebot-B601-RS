# Wingman P1000 | Cost review and revised drive layout

**December 14, 2026 · One ONiLAB 7010101014 · Purchase hold · No new prints**

The owner confirmed one [DigiKey order](https://mail.google.com/mail/u/?authuser=neil%40robodrop.io#all/1a2707705c5569ec) at **$42.53**. All 11 lines cover the planned controller and small components. Keep them. No other orders are assumed. The old carts, V5.3 shopping list and Dings proposal are superseded. No expedited freight, rush substitutions or extra orders. Compare complete alternatives by the money still required to get one working tool, including the cost of packs, freight, tariff and tax. Require a new decision by the owner before any purchase.

**What to keep.** The fitted Jubilee receiver, Wingman interface, unmodified donor, its springs and all removed parts. Set aside any test connector. The old deck, E slide, 40 mm pushers, enclosure and motor fasteners do not define the new build. No tube trimming or forced bare-tube stroke.

## Drive choice under review

[Parametric layout](drive-envelope.scad) · [Original receiver and datums](../wingman-p1000-v5-jubilee/ENGINEERING.md) · [Earlier hardware counts](../wingman-p1000-v5-jubilee/BUY.md)

Retain independent plunger (P) and ejector (E) drives. P holds position during the entire E advance and return. The previous 13.5 mm direct P falls 8 mm short if the measured 21.5 mm is required at the tube. A nominal 22 mm captive drive leaves 0.5 mm total for clearance, homing and tolerances. The $91.67 Dings layout also interfered with the old ejector connector.

Use the following **study** as the starting point. It is an envelope model with solid keep-out regions and open mechanical details. No printable motor mount, PCB layout or control parameters have been released.

| Axis | Candidate and drawing | What changes |
|---|---|---|
| P | [28LN24L01-233](https://www.omc-stepperonline.com/27x30-8mm-pm-non-captive-linear-stepper-motor-0-46a-lead-1mm-0-039-length-120mm-28ln24l01-233) · [drawing](https://www.stepperonline.co.uk/download/28LN24L01-233.pdf) | A rotating nut drives a 120 ±0.2 mm Tr3.5 screw. A guided shoe keeps the screw from spinning, with its end against a blind thrust seat. The stock tube stays intact. The guard extends behind the old wall. A 6-position plug and four conductors are extra. |
| E | [25LN48L01-334](https://www.omc-stepperonline.com/25-2x15mm-pm-captive-linear-stepper-motor-0-5a-lead-1-22mm-0-048-travel-13-5mm-25ln48l01-334) · [drawing](https://www.stepperonline.co.uk/download/25LN48L01-334.pdf) | A short guided slider with a centered foot replaces the old connector. A raised, offset stem clears the P housing. The M2.5 output reaches 30 ±0.5 mm at retraction and has 13.5 mm travel. It includes leads. Preserve the factory return mechanism. |

Two identical $9.94 non-captive motors initially look cheapest. After a second plug and four pre-crimped ends at the reference prices below, that pair saves **$1.08** over the mixed pair. It adds about 40 g, a second anti-rotation guide and another long moving screw needing a guard. The second guide alone could erase the saving. Recompare if a supplied harness or a cheaper compatible cable turns up. The [other $9.94 captive variant](https://www.omc-stepperonline.com/28x21mm-pm-captive-linear-stepper-motor-0-16a-lead-1mm-0-039-travel-12mm-28ln24l01-333) lists 0.16 A and 150 Ω, implying 24 V per winding at rated DC current. Its headline thrust cannot be assumed on the planned 12 V rail.

## Cost ledger · USD for one prototype

The figures below compare catalog prices in small quantities. They omit unverified packs and delivery. None of these lines is approved to order.

| Status | Item | Amount |
|---|---|---:|
| Already ordered | Pico 2, MAX3485, two Hall sensors, fuse, capacitors, Schottky and resistors. $24.52 merchandise, $13.99 shipping, $2.65 tax, $1.37 estimated tariff | **$42.53** |
| Proposed | P and E from the same StepperOnline warehouse if that gives the lowest delivered price | $9.94 + $14.20 |
| Proposed | One [Molex 51110-0660](https://www.molex.com/en-us/products/part-detail/511100660) housing and two [79758-1096](https://www.molex.com/en-us/products/part-detail/797581096) 300 mm double-ended leads, if four half-length leads reach with strain relief. [Housing price](https://www.digikey.com/en/products/detail/molex/0511100660/1144838) and [lead price](https://www.digikey.com/en/products/detail/molex/0797581096/10483008) are benchmarks only. No second DigiKey order. Verify polarity, actual header, usable lengths and local stock before sourcing. | $0.38 + 2 × $1.40 |
| **Motor and harness comparison only** | Mixed pair with the above cable assumption. The two-long-motor alternative with both harnesses comes to $26.24. | **$27.32** |
| Conditional | Two [Makerfabs MAM4988MD](https://www.makerfabs.com/a4988-stepper-motor-driver.html) carriers. Check header inclusion, pinout, current-sense resistors, 3.3 V logic and physical height. | 2 × $1.10 |
| Conditional | One [Makerfabs MPD3512DC](https://www.makerfabs.com/dc-to-dc-3a-step-down-converter.html) fixed 5 V converter. Dual USB footprint, output wiring, electrical noise, startup and space under the lid remain open. | $0.80 |
| Conditional | [Waveshare B](https://www.waveshare.com/usb-to-rs485-b.htm) only if no suitable host adapter is owned. A [$0.60 alternative](https://www.makerfabs.com/usb-rs485-convertor.html) lacks documented signal common on its listing. Exclude it pending verification. | $7.99 |
| **Partial comparison** | Motors, proposed leads, two low-cost carriers, converter and Waveshare. Existing DigiKey order excluded. | **$38.31 + open items** |

The [Pololu carriers](https://www.pololu.com/product/1182) and [regulator](https://www.pololu.com/product/2843) previously totaled $26.85. Low-cost boards reduce that line to $3.00 before freight and any footprint changes. Carry the original footprint cost if equivalence fails. Compare a consolidated seller against separate baskets using economy freight. Do not pay another shipping minimum to save a dollar on a part.

### Still unpriced or dependent on stock

* **Wingman wiring.** The two modules are accounted for. Verify matching angled 8-pin M8 A-coded leads, male robot end and female tool end, cable path, reach, flex and electrical ratings against [TripleA pages 32–36](https://triplea-robotics.com/wp-content/uploads/TripleA-robotics_WINGMAN_Brochure.pdf#page=32). Check existing cables first. Price a single compatible double-ended cord against two pigtails only after both routings are known. No cutting. The earlier $49.88 pair was an example. Carry missing leads in the full tool total even if bench checks use a temporary harness.
* **Hardware.** Carry forward four M6 caps and washers, two M4 caps and inserts, two M3 countersunk ear screws and inserts and two locating pins as fit candidates. Recount the cover and board screws after the board layout. New P ears have two Ø4.4 holes at 46 mm spacing and E ears two Ø3.3 at 34.9 mm. Budget two M4 and two M3 mounting sets with retention, plus the P clamp and E interface. Thread lengths, driver access, fastener seats and locking method are unresolved. Drop the old motor tapping screws and E slide hardware from the estimate.
* **Reference sensors and assembly.** Two magnet targets, positive retention, two fixed sensor supports, perfboard, headers, insulators, wire, twisted pair, strain relief, grommet, fuse mounting, solder, inserts, current-limited isolated 12 V source and USB data lead. Check the source, available tools and shop inventory before pricing. Borrow measuring equipment when possible. Include guide wear surfaces, guard and filament for revised parts. The old $51.07 general allowance is stale.
* **Delivered cost.** For each seller count the minimum sellable packs after subtracting stock. Add actual economy shipping, tax, duty, brokerage and any minimum spend. Enter zero only for confirmed stock or included items. The final delivered cost remains **unknown**. Keep the paid order separate from the remaining cash requirement.

## Why the layout changed

Distances in mm use the old Jubilee axial station s and height above the deck. The printed rear face is at s = 60.91. The reported 8.5 OD tube projects 22.8, so the rest plane is 83.71. K = 17 and L = 21.5 were measured at the original thumb button. L includes the first 17. M = 3.5 is the reported ejection motion. Applying those values to the exposed tube and button is a hypothesis. The remaining projection would be 5.8 at the first stop and 1.3 at the second. This does not establish safe stop locations or prove that the large spring is retained.

* P face moves to s = 118. Its mounting ears are rotated 34° to route the plug up and away from the E stem. The shoe is 16 long, Ø9 with a 4 mm thrust wall and a lower guided key. The guide constrains rotation. The proposed screw clamp is still to be detailed. At park the shoe face is 1 mm off the tube.
* E face moves to s = 162, raised and offset to y = 4.325, z = 43.33. The foot is centered on the provisional button at y = 0.325, z = 35.5505. A 7 mm square stem runs through an 11 mm guide on the P plate. The 8.75 mm offset imposes bending and sliding friction. Check binding under load. Rest reach is 32, leaving 1 mm clear of the button. The model uses another 4.5 mm to reach the assumed end.
* The P screw would reach s = 208.91 at park including length tolerance, 13.91 beyond the old inside wall at 195. An enclosed local guard ending internally at 212 leaves 3.09. Recheck the rear guard, payload, center of mass, holder, wood beam and docking path before accepting the new envelope.

### Arithmetic verification

The thread center in the [Jubilee survey](../wingman-p1000-v5-jubilee/evidence/Jubilee.json) suggests y = 0.225, z = 20.60. The [old P motor](../wingman-p1000-v5-jubilee/source/build.py) used y = −0.255, z = 20.83. Their 0.53 mm separation exceeds the 0.25 mm radial overlap allowance of a centered Ø9 shoe on an Ø8.5 tube. The model defaults to the thread estimate. Set `compare_old_axis` to compare with the former motor location. Verify actual centering and full support of the tube end before fixing the guide and mounting holes.

An independent dimension check varied P from 0 to 22.5 and E from 0 to 4.5 in 0.1 mm increments including the modeled approach gaps, giving 10,396 combinations per axis assumption. These are clearances of the named simplified features only. Motion Studio was disconnected with no valid motor feedback, so no CAD render, build or whole-assembly collision test was run on the host.

| Feature pair or end reserve | Smallest modeled space, mm |
|---|---:|
| P shoe to estimated Ø18 E button when their lengths overlap | 1.45 (1.23 on old motor axis) |
| End of tube to printed face, if the travel transfers directly | 1.30 |
| E retracted travel reserve with projection tolerance | 1.50 |
| P rear hub to E mounting plate along the axis | 1.80 |
| P flange to underside of E guide by height | 2.08 (1.85 on old motor axis) |
| E foot to guide at park | 2.00 |
| E shaft tip to rear of guide at full assumed movement | 2.50 |
| P shoe to P nose at park, including nose tolerance | 3.09 |

These are nominal design checks. The old Ø18 button, s = 103 rest plane, ejector rod geometry, P center and plug exit remain estimates. For example, increasing the assumed button diameter by 1 mm reduces the 1.45 gap below 1. The tolerances of the donor, print and assembly could consume the margin. Neither that gap nor a 1.30 projection is evidence of physical fit.

## What closes the design

1. **Donor.** Use the fitted receiver with original spring seating and retention identifiable. Establish repeatable rest, both accessible stop positions, return, and whether the tube moves one-to-one. Record the installed ejector contact diameter, center, projection, release and safe end with the original linkage supported. Measure peak forces at both interfaces on a supported, unpowered bench assembly with a borrowed force instrument. Do not force the bare tube to a guessed stop. Unknown spring retention or missing stops require a revised interface first.
2. **Mechanical.** Check actual guide load, anti-rotation, thrust retention, homing flags, lead exits, fastener access and rear guard with the real tolerances and the revised electrical layout. Recheck all independent sweeps, including P held down during E motion, and the tool and holder geometry. Keep real hard limits separate from software targets.
3. **Electrical.** Retain the [two-driver plan](../wingman-p1000-v5-jubilee/WIRING.md) as a reference. P has 24 full steps per mm and 0.46 A rated phase current. E has 48 full steps per 1.22 mm and 0.50 A. The supplier figures of 40 N and 30 N at 100 pulses/s are for different speeds and unverified drive conditions. [Driver current and full-step coil current differ](https://www.pololu.com/product/1182). Require evidence for at least 1.5× the measured peaks at the intended speed and drive conditions including guide drag. Check simultaneous P hold and E movement on the proposed 12 V, 1 A limited branch, including inrush, line drop, heating and loss of reference. Preserve the fuse, cold exchange and independent position checks. Never infer available thrust from screw length or step count.
4. **Release.** Resolve every open item, obtain a full landed comparison including the lowest economy option, reconcile the one paid order and inventory, and issue one versioned build list with part numbers, packs and totals. Separate checks that can be made now from later physical prototype validation. If motor data cannot establish the margin, retain the hold and seek vendor evidence or a loan sample. No automatic purchasing.
