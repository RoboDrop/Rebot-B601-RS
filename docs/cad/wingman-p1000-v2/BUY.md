# Compact V2 parts

USD planning prices on December 11, 2026. Nothing ordered. Allow for shipping, sales tax, tips and the cost of buying small items in multipacks.

## Start with the $24.39 part

Get one [Zoro PMP1000, G4202721](https://www.zoro.com/zoro-select-mini-pipettes-1000-ul-pmp1000/i/G4202721/) and a few standard 1,000 µL tips. Zoro lists a 130 mm body. The [United Scientific PMP1000](https://www.unitedsci.com/laboratory-supplies/liquid-handling/mini-pipettes.html) is the reference for the two-stage plunger. The [catalog](https://www.unitedsciplus.com/sites/default/files/assets/United%20Scientific%202023%20Laboratory%20catalog.pdf#page=75) pairs it with T1000UL-N tips. Zoro lists its house brand. Confirm that the actual unit has the two-stage plunger and accepts your tips, and check the [fit plate](01_fit_MK3S.3mf) before committing to the other parts. I could not confirm a local pickup source for this exact mini. The full-length Labnob Gilson used for V1 will not fit.

Measure the stroke, return force, peak load and release travel of a seated tip. If the plunger binds partway back, if the ejector collar has no bearing surface on the tip rim or if a fixed shoulder cannot restrain the cartridge, resolve that before buying the motor. Even brands marketed as universal can differ in insertion depth and removal force.

## Electronics and drive

| Qty | Part | USD |
|---:|---|---:|
| 1 | PMP1000, as above | 24.39 |
| 1 | [StepperOnline 11N13S0754AA4-100RS](https://www.omc-stepperonline.com/nema-11-non-captive-34mm-stack-0-75a-lead-2mm-0-07874-length-100mm-11n13s0754aa4-100rs) | 24.14 |
| 1 | [Pico 2, plain](https://www.raspberrypi.com/news/raspberry-pi-pico-2-our-new-5-microcontroller-board-on-sale-now/) | 5.00 |
| 1 | [Waveshare Pico-2CH-RS485](https://www.waveshare.com/product/iot-communication/wired-comm-converter/pico-2ch-rs485.htm), CH0 only | 6.99 |
| 1 | [Pololu 2133 DRV8825](https://www.pololu.com/product/2133) | 15.95 |
| 1 | [Pololu 2843 D24V5F5](https://www.pololu.com/product/2843) | 8.95 |
| 1 | [Adafruit 158 US5881LUA](https://www.adafruit.com/product/158) | 2.00 |
| 1 | [Waveshare USB TO RS485 (B)](https://www.waveshare.com/usb-to-rs485-b.htm), skip if owned | 7.99 |
| | **Subtotal** | **95.41** |

The [motor drawing](https://files.omc-stepperonline.com/11N13S0754AA4-100RS_Full_Datasheet.pdf) specifies a 34 mm non-captive motor with translating 100 mm Tr5×2 screw, 0.75 A/phase. Check dispatch dates, as the listing showed stock in China. Reuse a V1 motor and driver if ordered. Skip the second axis, extrusion, T nuts, adapter clamps, custom PCB and extra Wingman modules.

Budget **about $120–145 for a bench prototype** if you own the switched and protected 24 V supply, cables and soldering tools and can spend $25–50 on small parts, wire, filament and hardware. This allowance assumes some shop stock. Buying a supply, M8 leads, protection parts or an automated power interlock separately will raise the cost. See [wiring](WIRING.md) for fuse, switching, capacitor, resistor, diode and harness details. The electrical modules are passive.

## Mechanical shopping list

Nominal dimensions in mm. Verify the actual inserts, pitch, engagement and screw projection on the bench. Hardware illustrations in the STEP are incomplete.

| Qty | Item | Use |
|---:|---|---|
| 4 | M6×16 socket caps and 1 mm hard washers, OD ≤12 | Wingman tool side, 10 mm flange, 5 mm nominal projection |
| 2 | M4×25 socket caps with M4 heat sets, 7–8 long | Neck into flange. Design bore Ø5.7. Confirm the insert manufacturer's hole recommendation and head depth before printing. |
| 8 | M3×22 socket caps, head OD ≤6, M3 heat sets 5 long | Bottom into lid. Design bore Ø4.2, nominal thread engagement 5. |
| 4 | M2.5×8 low socket caps | Motor to 5 mm carrier. Check 3 mm nominal motor engagement. |
| 2 | Ø4 polished steel rod, 75 long | Guide shafts. Ream for running fit in 05 and retain only in 04. |
| 1 | M3×4 flat-point grub screw | Tap radial Ø2.5 hole in 05 to grip screw end. Verify retention without damaging working threads. |
| 1 | Ø3 × 2 magnet, axially magnetized | Bond in side recess of 05 after polarity test. |
| 1 | Ø3 polished pin, 46 long | Spring guide, deburr and retain at fixed lugs |
| 1 | Compression spring, 31–32 free, OD ≤5.9, ID ≥3.6, solid length <19 | Design target. Installed length 29 falling to 21. Try a light spring that returns the fork reliably, then measure force with the actual mechanism. |
| 1 | M3×10 button head, smooth pivot surface if available | Rocker. Tap base pilot, allow free rotation and retain against loosening. Use a through fastener or metal insert redesign if printed threads do not hold. |
| 2 | M2×6 pan heads, two Ø6 OD × 0.5 washers | Tap Ø1.64 keeper holes. Confirm the runner slides under the washers. |
| As needed | 0.5–0.7 silicone shim, PETG, compatible retaining adhesive, insulation, cable restraint | Line only fixed barrel surfaces. White and charcoal give the main finish. A teal fork and optional paint in the three grooves are cosmetic. |
