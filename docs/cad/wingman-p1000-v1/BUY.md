# Buy list · Wingman P1000 fit prototype

USD planning snapshot on December 11, 2026. No purchase or stock hold has been made. The Wingman, both electrical modules and printer are already owned.

## Buy first

1. **One complete [Gilson PIPETMAN P1000 at Labnob](https://labnob.com/products/gilson-pipetman-single-channel-pipette-2-10-20-100-200-1000?variant=48970470555899)**. The [storefront variant data](https://labnob.com/products/gilson-pipetman-single-channel-pipette-2-10-20-100-200-1000.js) returned P1000, SKU 267694840803_5, $100, available. Other sizes have other prices. Ask for **Classic F123602** with the complete ejector. The listing does not establish the revision, decontamination or pickup site. [Labnob](https://labnob.com/collections/single-channel-pipette) lists Hayward and San Diego, 650-485-1671 and TOM.L@labnob.com. Confirm before traveling. The L, LTS, ClipTip and GripTip variants require a separate review.
2. **Two [StepperOnline 11N13S0754AA4-100RS](https://www.omc-stepperonline.com/nema-11-non-captive-34mm-stack-0-75a-lead-2mm-0-07874-length-100mm-11n13s0754aa4-100rs)** at $24.14 each. Check dispatch before paying. The latest product page showed China stock, with conflicting cached availability. This is the potential long-lead item. Both motors use the same [manufacturer drawing](https://files.omc-stepperonline.com/11N13S0754AA4-100RS_Full_Datasheet.pdf), a translating Tr5×2 screw through a rotating nut, 100 mm screw, 34 mm body, 0.75 A/phase and 122 g. An external rotating screw or the 51 mm stack is incompatible. The 0.06 N·m spec is static. If returns are difficult, measure the donor forces before committing to both drives.
3. One small rack of 1,000 µL universal tips, preferably a brand already on hand. [Rainin 30389259](https://www.mt.com/us/en/home/products/pipettes/rainin-pipettes/manual-pipettes/single-channel-classic-pipettes/PR-1000.html) identifies one universal-fit family. Avoid paying for a case until fit, seal and ejection work. Gilson D1000 is the [catalogue reference](https://www.gilson.com/pub/media/docs/PIPETMAN_CLASSIC_Specifications_LT801627_A.pdf). A universal fit label covers many brands, with differences in rim height, retention and insertion force.

Suggested call to Labnob

> Do you have a single Gilson Classic P1000 F123602 at the Bay Area location for pickup? The P1000 option online shows $100. I need the push button, working ejector, intact shaft and a clean, decontaminated unit. Can you confirm it passes the water leak check, send a side photo with a ruler and quote pickup today?

## Electronics

| Qty | Order code and source | Extended USD |
|---:|---|---:|
| 1 | [Raspberry Pi Pico 2](https://www.raspberrypi.com/news/raspberry-pi-pico-2-our-new-5-microcontroller-board-on-sale-now/), plain, no headers | 5.00 |
| 1 | [Waveshare Pico-2CH-RS485](https://www.waveshare.com/product/iot-communication/wired-comm-converter/pico-2ch-rs485.htm), use CH0 | 6.99 |
| 2 | [Pololu 2133 DRV8825](https://www.pololu.com/product/2133) genuine boards, $15.95 each | 31.90 |
| 1 | [Pololu 2843 D24V5F5](https://www.pololu.com/product/2843), 5 V logic buck | 8.95 |
| 2 | [Adafruit 158 US5881LUA](https://www.adafruit.com/product/158) unipolar Hall switches | 4.00 |
| 1 | [Waveshare USB TO RS485 (B)](https://www.waveshare.com/usb-to-rs485-b.htm) for the Mac, if needed | 7.99 |
| | **Electronics subtotal** | **64.83** |
| | **Including donor and motors** | **213.11** |

Use an existing independently switched, current-limited **24 V DC** supply if available. A [Mean Well GST25A24-P1J](https://www.digikey.com/en/products/detail/mean-well-usa-inc/GST25A24-P1J/7703651) desktop supply (24 V, 1.04 A) with the correct cord and mating barrel jack is a candidate upstream of the separate protective circuitry in [WIRING.md](WIRING.md). Budget $20–35 if buying one. Reserve $30–65 for stock, filament, protection parts and small hardware if buying individually. With existing supply and cables, estimate **$243–278**. New cords, M8 pigtails, tax, shipping and tips are extra. The interface protection and cables can push that higher. No custom PCB needed for a bench prototype.

## Mechanical stock and consumables

| Qty | Item | Fit requirement |
|---:|---|---|
| 1 | 2020 aluminum T-slot extrusion, 6 mm slot, 240 mm long | Cut square and deburr. Centerline slot on all faces. |
| 9 | M5 T nuts for that extrusion | Check slot depth and screw engagement with a coupon. |
| 2 + 2 + 5 | M5×12 flange, M5×12 bridge, M5×10 other feet | Socket cap heads ≤9 mm. Engagement targets 4, 5 and 5 mm respectively. |
| 4 | M6×16 socket caps, each with 1.0 mm hard washer, OD ≤12 mm | Verify projection before contact. Reuse earlier harness hardware if it matches. |
| 4 | M4×35 socket caps and full M4 nuts | Two fasteners per donor clamp. |
| 8 | M2.5×8 socket caps | 5 mm plate, 3 mm nominal motor engagement. Check actual screws. |
| 4 | Straight polished 4 mm steel shafts, 75 mm each | Two per slide. Cut from 300+ mm stock allowing for kerf, break sharp edges. |
| 2 | M3×5 flat or soft-point socket set screws | Tap the 2.5 mm radial holes. Verify grip on spare end without damaging working screw threads. |
| 2 | 3 mm diameter × 2 mm axially magnetized discs | Bond into side recesses after polarity check. |
| 1 | Sheet of 1 mm firm silicone and thin shim stock | Trim to fit fixed-handle contact only. |
| 1 | Perfboard up to 100 × 40 mm, 4 M3 fasteners and 3 mm insulated standoffs | Drill to fit the tray. Check assembled height first. |
| 1 set | PETG, abrasion sleeve, strain relief, locknuts, wire, terminals, electronics passives | See wiring list. |

Buy the M8 cable genders only after reading both existing module labels. A dedicated twisted pair for data is preferred. Inspect module mounting and cable clearance on a powerless mockup before ordering custom cable lengths.
