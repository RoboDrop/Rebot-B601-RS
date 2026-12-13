# Parts to buy · ONiLAB V4

Start with **one [ONiLAB 7010101014](https://www.amazon.com/dp/B07HPJQD5H?th=1)**, 100–1,000 µL, ASIN B07HPJQD5H. Keep it intact. Use the two parts on [plate 00](MK3S/00_CHECK_DONOR.3mf) first. Order the drives after the controls fit within the travel and adjustment ranges in the [build guide](README.md). The [manufacturer](https://onilabus.com/products/onilab-lab-micropipette-adjustable-volume-single-channel-pipettors) advertises a universal cone. Test the actual tip lot and rack for seating, leaks, retention and ejection. A few sample 1,000 µL tips save buying boxes that bind.

## Drives and electronics

| Qty | Item | Budget, USD for quantity |
|---:|---|---:|
| 1 | ONiLAB above, last Amazon check Dec 11, 2026 | 28.99 |
| 2 | [StepperOnline 11N13S0754AA4-100RS](https://www.omc-stepperonline.com/nema-11-non-captive-34mm-stack-0-75a-lead-2mm-0-07874-length-100mm-11n13s0754aa4-100rs) at $24.14 | 48.28 |
| 4 | [LM4UU 4 × 8 × 12 mm](https://abra-electronics.com/3d-printers-en/linear-movement/bearings/linear-ball-bearing/mp-lbb-4-lm4uu-linear-ball-bearing-for-4mm-rods.html), estimate $4 each | 16.00 |
| 1 | [Raspberry Pi Pico 2](https://www.raspberrypi.com/news/raspberry-pi-pico-2-our-new-5-microcontroller-board-on-sale-now/), bare, soldered | 5.00 |
| 1 | [MAX3485CPA+](https://www.digikey.com/en/products/detail/analog-devices-inc-maxim-integrated/MAX3485CPA/1702227) 3.3 V, DIP-8 | 10.74 |
| 2 | [Pololu 2133 DRV8825](https://www.pololu.com/product/2133) carriers, estimate | 31.90 |
| 1 | [Pololu 2843 D24V5F5](https://www.pololu.com/product/2843) 24 V to 5 V, 500 mA | 8.95 |
| 2 | [Adafruit 158 US5881LUA](https://www.adafruit.com/product/158) Hall switches | 4.00 |
| 1 | [Waveshare USB TO RS485 (B)](https://www.waveshare.com/usb-to-rs485-b.htm) dedicated adapter, if needed | 7.99 |
| | **Parts above** | **161.85** |
| | Mechanical stock, two perfboards, small parts and filament, assuming some shop stock | 40–70 |
| | **Estimated prototype** | **202–232** |

Prices are planning figures. StepperOnline showed the selected motors in China stock December 12. Check delivery before ordering. Existing Wingman, electrical modules, M8 cables and a protected, switched 24 V bench supply assumed. Add missing isolation and protection hardware, shipping, taxes, disposable tips, independent tip detection and calibration equipment as needed. A complete automatic exchange station costs extra.

Use the [motor drawing](https://files.omc-stepperonline.com/11N13S0754AA4-100RS_Full_Datasheet.pdf) and the Dimensions tab on the product page. Both drives use the **non-captive**, translating Tr5×2, 100 mm screw. Motor envelope 28.2 mm square × 34 mm, pilot Ø22 × 2, four M2.5 holes on a 23 mm square, 3.5 mm minimum tap depth. The screws require external restraint against rotation. Neither a rotating leadscrew motor nor a 13.5 mm travel can-stack motor drops in. No additional gearbox, eject servo or custom PCB is required.

## Mechanical shopping list

All sizes in mm. Confirm insert *pilot bore* recommendations against the coupon before buying large packs. Check each screw for bottoming. Do not use printed threads in the structural joints.

| Qty | Stock | Use |
|---:|---|---|
| 4 | Hardened ground Ø4 × 80 shafts, length tolerance ±0.2 | Two per slide. Have precision stock cut to size. |
| 4 | M6×16 socket caps, flat 1 thick hardened washers OD ≤12 | Flange to your Wingman metal tool part. Nominal projection 5.0. |
| 2 | M4×35 socket caps, head Ø7 × 4 | Deck through neck to flange. Also use for parking gauge with an extra 1 thick washer. |
| 3 | M4 heat inserts for Ø5.7 holes | Two 7–8 long in 01, one 5 long in 10 |
| 20 | M3 heat inserts for Ø4.2 holes, 5 long | Four in 03, two in 06/07, three in 08, four in 11, seven in 12 |
| 14 | M3×8 low button heads, OD ≤6.5, height ≤1.9 | 3 cage, 4 carrier, 7 cover. Nominal 4 engagement. |
| 2 | M3×12 button heads + 1 thick flat washers | Through deck slots into hook stops. Nominal 5 engagement. |
| 4 | M3 threaded studs cut to 67, washers and slim M3 locking nuts | Grip supports. Adjust cut length to measured shim stack, keep below Z119. |
| 8 | M2.5×8 socket caps, head OD ≤5, height ≤2.5 | Motors. 5 wall plus 3 engagement. |
| 2 | M3×4 flat point set screws and M3×0.5 tap | Grub screws for translating screw flats |
| 1 | M4×30 ISO 7380 button head, Ø7.6 × 2.2 head, standard M4 hex nut | Eject pickup contact and locknut. Smooth the contact surface. |
| 2 | Ø3 × 2 axially magnetized discs | Flush Hall targets |
| 4 | M2.5 low-head through screws trimmed to 44 under head, slim nuts and insulated sleeves | Board stack in 11, outer head ≤1.5 high, nut ≤2. Confirm clearance before trimming. |
| 2 | 51 × 49 × 1.6 cut perfboards, holes on 45 × 43 rectangle | One per side of carrier |
| As needed | Thin firm silicone or TPU shim stock, PETG-compatible bearing retainer, wire ties, insulating film, magnet adhesive | Keep adhesive, grease and debris away from pipette, rail races and leadscrew threads. |

[Electrical details](WIRING.md) include dielectrics, bypass capacitors, discharge resistors, protective parts, wire routing and verification. For the pilot build, set aside a 1 kg PETG spool. The reference slice uses about 208 m of 1.75 mm filament across all plates, including gauges and support. It is reasonable to use PLA for 00 and 02. Recheck the bore coupon in the final material.
