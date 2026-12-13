# V3 shopping list

Start with **one [ONiLAB 100–1,000 µL single-channel pipette on Amazon](https://www.amazon.com/dp/B07HPJQD5H)**. Match **7010101014** and **B07HPJQD5H**. The [October 8, 2026 US price snapshot](https://pricehistory.app/p/onilab-100-1000ul-high-accurate-pipettor-single-8FwZoFIm) lists $28.99. Current Amazon price, availability, seller and delivery were not verified. Nothing was purchased.

The [manufacturer listing](https://onilabus.com/products/onilab-lab-micropipette-adjustable-volume-single-channel-pipettors) includes a 100–1,000 µL option and describes a universal tip cone. The [ONiLAB family manual](https://cste.sut.ac.th/miscste/company/manual/UM-12300815-MicroPette%20plus%20Pipette-ONiLAB-EN.pdf#page=7) shows separate controls. Confirm the shipped unit has this arrangement. Try one rack or a few sample 1,000 µL tips first, preferably filtered if aerosol carryover matters. Fit, retention, seal and release depend on the tip lot. The two fit plates in the [guide](README.md) check the cartridge and stand. Inspect the actual ejector with the plunger held before spending more.

For the drive, budget **two [StepperOnline 11N13S0754AA4-100RS](https://www.omc-stepperonline.com/nema-11-non-captive-34mm-stack-0-75a-lead-2mm-0-07874-length-100mm-11n13s0754aa4-100rs)** at $24.14 each, $48.28 total. [Drawing](https://files.omc-stepperonline.com/11N13S0754AA4-100RS_Full_Datasheet.pdf). Use the non-captive translating 100 mm Tr5×2 screw, 34 mm motor, 0.75 A per phase. Check the lead time and running thrust at the required speed. Reuse a V2 drive and add one identical drive if already purchased.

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
| | **Including donor and motors** | **142.10** |

## Remaining costs

| Item | Budget |
|---|---:|
| Core above | $142.10 |
| 4 × [LM4UU 4 × 8 × 12 mm](https://abra-electronics.com/3d-printers-en/linear-movement/bearings/linear-ball-bearing/mp-lbb-4-lm4uu-linear-ball-bearing-for-4mm-rods.html) at $3.99 budget each | $15.96 |
| Shafts, filament, small hardware, wire and passives using some shop stock | $30–55 |
| **Estimated bench build** | **$188–213** |

Planning amounts in USD. Existing Wingman modules, 24 V protected supply, M8 leads and shop tools assumed. A [four-pack from VXB](https://vxb.com/products/lm4uu-4x8x12mm-linear-motion-bearings-set-4-pcs-fo) at $29.99 would add about $14. Tips, tax, shipping, a new power supply, automated isolation and any future tip-presence sensing are extra. A custom PCB is optional.

## Hardware in millimeters

| Qty | Part | Fit and purpose |
|---:|---|---|
| 4 | Ø4 × 75 hardened, ground shafts | Two per frame. Retain at both ends without distorting the guides. |
| 4 | LM4UU, included above | Seat centrally in Ø8.14 pockets and retain by the outer shell. Check the coupon first. |
| 4 | M6×16 socket caps, hard washers 1 thick and OD ≤12 | 10 thick coupling flange leaves 5 projection. Check depth on the metal side. |
| 2 | M4×25 socket caps | From the upper housing into the flange or for the parking gauge. Target 6 engagement. |
| 2 | M4 brass inserts, length 7–8 | Design bore Ø5.7. Verify vendor spec with printed gauge. |
| 7 | M3×22 socket caps with head Ø6 or smaller | Bottom shell into lid, nominal 5 engagement |
| 8 | M3×8 button heads ≤2 high and Ø6.8 | Four per cassette through the shell, nominal 5 engagement |
| 15 | M3 brass inserts 5 long | Design bore Ø4.2 for lid and cassette mounts. Check insert drawings before slicing. |
| 8 | M2.5×8 socket caps | 5 plate plus 3 motor engagement, head ≤5.5, test screw length |
| 2 | M3×4 soft or flat point set screws | Tap Ø2.5 slide cross holes. Confirm screw retention under reversing load. |
| 2 | Ø3 × 2 axially magnetized discs | Home targets. Check pole direction. |
| As needed | PETG, thin firm shim stock, compatible retaining adhesive, insulating carriers, strain relief, wire | Follow [wiring](WIRING.md) for isolation, passives, connectors and fuse. |

The moving heads are offset from their screws. Test friction, rigidity and hysteresis with a representative load. If the slide rocks or sticks, revise the supports before trying it on the pipette. No extrusion or printed tip ejector collar is needed.
