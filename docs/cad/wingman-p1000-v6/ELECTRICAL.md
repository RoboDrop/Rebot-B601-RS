# V6 R4 · Harness and power review

[Wiring diagram](Wiring.svg) · [Placement](Board.svg) · [BOM](BOM.csv) · [Calculations](evidence/budget.json)

This is an unpowered wiring design. No prototype, live communication, firmware, voltage transient, winding current, temperature or held displacement has been tested. Keep the robot electrically separate. A driver can turn off during a fault. If holding through loss of power is required this design needs a mechanical brake.

## Fixed end and removable plug

**Both modules are owned.** The [fused 12 V lead](POWER.md) replaces the fixed electronics box. Supply and M8 cables are included in the quote. On power loss, discard both position counts. There is no automatic tool-change interlock.

The [TripleA brochure, E-8 through E-12](https://triplea-robotics.com/wp-content/uploads/TripleA-robotics_WINGMAN_Brochure.pdf#page=32) identifies a passive, unshielded M8 A-coded pair, 30 V and 1.5 A per contact at 40 °C. No reliance on the 3 A peak. Robot WM1-A-01-01-01 is female, tool WM1-A-01-02-01 male. The -02-02a option changes tool sex. Reference models 8421/8422 and the receipt for the mechanical set cannot identify the installed variant. On the standard pair use a male plug to the robot and female plug to the tool. **Use the following leads only for that standard pair.** A female tool socket needs the [alternative male tool lead](COST.md#m8-pair) instead. The cables stay separate at the coupling.

* **Moving wrist** · [Phoenix Contact 1404182](https://www.phoenixcontact.com/en-us/products/sensoractuator-cable-sac-8p-m-8mr-15-pur-1404182), male 1.5 m PUR, Ø5.1 nominal. Allow 51 mm moving bend radius and 25.5 mm fixed. Published cyclic bending does not qualify twisting at the wrist.
* **Fixed to removable tool** · [Same Sky CDM818-08A-01FRA-1M-67](https://www.sameskydevices.com/product/interconnect/cable-assemblies/circular-cable-assemblies/cdm818-08a-01fra-1m-67), female 1 m PVC, [Ø5.3 nominal](https://jp.sameskydevices.com/product/resource/cdm818.pdf#page=2). Only the free cable end passes through the 12 × 13 opening. Route the jacket straight through with edge protection, restrain it and leave a service loop. The elbow stays outside. No repeated flex duty is assumed here.

Both are right-angle M8 × 1, A-coded, 8-position, 26 AWG, 30 V and 1.5 A. The 65 g electronics allowance assumes a shortened tool tail. Do not coil excess inside. The CAD does not establish module variant, connector clocking, strain relief clearance, usable length or dynamic loop.

The following assignments are local choices at the robot plug. The colors apply to TripleA leads only.

| Pin | Color | Assignment |
|---|---|---|
|1|White|Fused +12 V|
|2|Brown|Insulated spare|
|3|Green|Dedicated power return and signal common|
|4|Yellow|A, non-inverting|
|5|Gray|B, inverting|
|6, 7, 8|Pink, blue, red|Each separately insulated|

Facing male contacts, key down, 1 lower left, 2 lower right, 3 right lower, 4 right upper, 5 top, 6 left upper, 7 left lower and 8 center. Mirror for female. Read the molded numbers. With everything unpowered verify continuity from **each** robot lead to the corresponding physical tool lead, insulation to neighbors and shell, no shorts, contact seating and polarity. Label the measured paths. Never assume a straight-through map or parallel pins.

Use [DFRobot FIT0737](https://www.dfrobot.com/product-2189.html) A+, B− and GND. Leave its 5 V terminal empty. Confirm polarity independently. Use a twisted pair where possible and a common conductor. Check each end for existing termination before adding the paid 120 Ω resistors. If termination is needed, use a single 120 Ω at each end, counting any built-in device. Verify idle bias and noise at the assembled length. Open-input failsafe alone cannot establish a terminated idle state. Reject a floating bus. No unsupervised exchange. **Before mating or separating** require a supported empty tool at rest, remove the supply and physically disconnect all data, common, USB and test leads that can energize contacts. Verify zero residual voltage on all paths before changing. Only a fully seated, verified pair can be reconnected. The bleeds alone cannot certify discharge.

## Point-to-point net list

Use separate short returns to the input star, insulated links and local bypass parts. Every GND on each carrier is used. Keep motor pairs together and away from Hall and serial wires. GP numbers are GPIO IDs.

| Net | Destinations |
|---|---|
|12 V|Two VMOTs and Pololu 2843 VIN. At each carrier place 100 µF 35 V plus 100 nF to power ground. At regulator VIN place 47 µF 50 V plus 100 nF for cable inductance. Positive leg to supply.|
|5 V|[D24V5F5](https://www.pololu.com/product/2843) output to Hall pin 1 twice and 1N5819 anode. Leave regulator shutdown in manufacturer default enabled state. Banded cathode to [Pico 2](https://datasheets.raspberrypi.com/pico/pico-2-datasheet.pdf) VSYS pin 39. VBUS 40 free. Program by Micro-USB with all external power paths disconnected, no live motor supply.|
|3V3|Pico pin 36 to MAX pin 8, driver VDD, SLEEP high and MS1/2/3 high on each, logic pull-ups. 100 nF at MAX and at each driver VDD. No 5 V on Pico GPIO.|
|0 V|Pico 38, MAX 5, both Hall 2, buck GND, both grounds of both drivers. One 1 kΩ bleed each from 12 V, 5 V, VSYS and 3V3 to ground. 12 V part dissipates 0.144 W at nominal.|
|UART|[MAX3485CPA+](https://www.analog.com/media/en/technical-documentation/data-sheets/MAX3483-MAX3491.pdf#page=8) GP0 pin 1 → DI 4, GP1 pin 2 ← RO 1, GP2 pin 4 → DE 3 and /RE 2 joined, two 10 kΩ in parallel to ground on GP2. A 6, B 7.|
|P|GP6, 7, 8, 16 (pins 9, 10, 11, 21) → STEP, DIR, /ENABLE, /RESET.|
|E|GP9, 10, 11, 17 (pins 12, 14, 15, 22) in the same order.|
|Defaults|Per carrier 10 kΩ **up** on /ENABLE, STEP and DIR. Separate 4.7 kΩ down on each /RESET. Set STEP low, DIR known, /ENABLE high before any reset release. Verify boot and brownout inhibition with outputs unloaded.|
|Hall P / E|[US5881 UA](https://www.melexis.com/-/media/files/documents/datasheets/us5881-datasheet-melexis.pdf) marked face toward the magnet south pole. Pin 3 open-drain OUT to GP12 pin 16 / GP13 pin 17 respectively. One 10 kΩ up to 3V3 per output, 100 nF across each local supply. Active low.|
|P windings|[28 drawing](https://www.stepperonline.co.uk/download/28LN24L01-233.pdf) 1A → 3, 1B → 1, 2A → 4, 2B → 6. Cavities 2 and 5 empty. Use the drawing's numbering, not wire color. Check 3–1 and 4–6 near 10.6 Ω at 20 °C, independent coils.|
|E windings|[25 drawing](https://www.stepperonline.co.uk/download/25LN48L01-334.pdf) 1A black, 1B red, 2A blue, 2B yellow. Pairs near 7.2 Ω at 20 °C. Check direction without donor. No energized plug changes.|

The two parallel 10 kΩ parts keep DE low with stronger bias than the old single 10 kΩ. Select reset and bias after checking actual board revision and [RP2350 errata E9](https://datasheets.raspberrypi.com/rp2350/rp2350-datasheet.pdf). Verify reset dominance across power sequencing. This uses all ten 10 kΩ, two 4.7 kΩ, four 1 kΩ, eight of ten ceramics and at most two 120 Ω. No autonomous startup, retries or resume after reset. Either unexpected edge or a stalled axis invalidates position. Hold P at unchanged current and index during both E directions. A Hall edge establishes a reference only. It cannot prove P remained still during E motion.

## Board and harness

Start with a [BusBoard PAD2](https://busboard.com/PAD2) with isolated plated holes on 2.54 mm centers. Trim the 100 × 80 × 1.6 board to 100 × 60 by removing 10 mm along each long edge, four rows per side. Retain the central 39 × 23 grid, then drill mounting holes. CAD allows 1.6 mm. The board spans stations 49–149 and Y ±30. Four Ø3 holes at (4,4), (4,56), (96,4), (96,56) from its corner. Clear copper under all heads, insulate back, trim tails below 2 mm. Component face points to the drives. Board component face is 68 above deck. Maximum mounted heights are case **budgets**, including headers. Confirm stack with calipers before fixing posts. The hole map defines the solder land locations. Confirm lead forming, exposed joint clearance and the wire stack on the actual perfboard. The guide projects below the board from station 116.5 to 141.5 and Y −6.675 to 7.325. Keep wires outside that strip. The 7 mm regulator envelope leaves 2.30 mm underneath. USB faces the low-station end, accessible with case open. Label both ends of every wire. The board remains tethered for service.

### Point-to-point wiring schedule

[Interactive hole map](Pads.html) · [Pad assignments](Pads.csv) · [All connected endpoints](Nets.csv)

Count columns 0–38 left to right and rows 0–22 top down from the component face. First pad center is 1.74 from left and 2.06 from top. Cut centered around the grid. Isolate copper near mounting screws. Verify no strip connections. Use the board overview for envelope budgets and the hole schedule for leads. The solder-side view mirrors the layout. All NC points remain separate. P and E motor ends land on their matching carrier solder tails with independent strain relief.

* Pico USB toward left, pin 1 at [4,9]. MAX notch left, pin 1 at [25,4]. Both [Pololu 1182](https://www.pololu.com/product/1182) component faces visible, VMOT at bottom right. Align [2843](https://www.pololu.com/product/2843) marked SHDN, VIN, GND, VOUT left to right on row 8 with the body above that row. Check against the component face since manufacturer dimensional views can be from beneath.
* RHP and RHE are the two sensor pull-ups. RDE1 and RDE2 are the two DE pull-downs. These four and the six STEP, DIR and EN resistors are the ten paid 10 kΩ parts. The two RST resistors are 4.7 kΩ. Four RB resistors are 1 kΩ. RT is one optional 120 Ω after checking end termination. Use the 2-row spans for upright resistors with a sleeved return. Verify clearances with real body diameters before populating. D is the paid 1N5819 with K at [1,16].
* CE100 and CP100 are the 100 µF parts. C47 is the new regulator input electrolytic. The other six local C positions are 100 nF. Two more 100 nF parts go at the sensor leads instead of on the board. Put ceramic bypass connections as close as possible to the named supply and ground terminals. Form radial leads without stressing the case. Preserve polarity and short returns. Confirm the driver currents with the cover open and then repeat the thermal check closed. The pad schedule checks distinct holes, mounting setbacks and the central guide area. Keep the four RB resistors flat across columns 34–38 over the rear part of the guide. Discrete component bodies, insulation and wire paths have no physical fit signoff.
* Reserve up to 0.65 m of the 1 m female cable for the fixed run, including service slack, 0.25 m for an offcut to carry A, B and common at the fixed adapter and 0.10 m for dressing and cut losses. Lay out the complete paths before cutting. Use the [24 AWG silicone ribbon](https://www.adafruit.com/product/6181) for board power, jack, sensor leads and jumpers. Mark black conductors at both ends with matching sleeve patterns before splitting. Use the ribbon for any shortfall in breakout wire. The wrist lead stays intact along the moving span.

Use [Molex 51110-0660](https://www.molex.com/en-us/products/part-detail/511100660) with four socket ends from two [0797581096](https://www.digikey.com/en/products/detail/molex/0797581096/10483008) 300 mm leads. Confirm socket retention and key on the supplied header before division. Route P toward the negative-Y side and terminate near the P carrier. E exits toward the cover and returns around the guide along the side, secured to the stationary frame. Allow service slack. P half-leads are nominally 150 mm, E minimum 220 mm. Check actual lengths with cord and the board tilted open. Use soldered terminations and sleeved joints. Keep all splices and loops outside the screw, shoe, guide and magnet sweeps. M8 tool lead enters through the deck window at s 84–96, Y −29 to −16 with edge protection and lashing through slots s 98 and 108. Secure the outer jacket independently of pads. No flex path or plug clocking has been physically verified.

## Electrical feasibility

For [Pololu 1182](https://www.pololu.com/product/1182) with verified 0.068 Ω sense parts, VREF = 8 × Rs × current limit. Nominal ceilings 0.250 V P, 0.272 V E, subject to actual tolerances. Start lower, measure peaks in both coils, never increase to compensate for full-step scaling. A4988 full-step current in each coil is about 71% of the selected vector amplitude. The 1/16 setting changes the allocation, not the proof of delivered travel. Peak current of either phase must stay below its motor rating. No stall telemetry on these boards.

* At the two rated vector amplitudes, I²R sum across both axes is 4.043 W at nominal cold resistance. A scenario of +7% winding resistance and a further 60 °C copper rise gives 5.346 W. The assumed rise is a sensitivity case, not an allowed case temperature.
* Add 1 W driver losses, 5 V × 0.2 A / 0.8 efficiency, 0.144 W bleed and 30 N × 0.003 m/s mechanical output. That is **7.83 W**, or **0.712 A at 11 V** delivered. The 0.2 A includes the Pico and downstream logic. Confirm actual regulator, Pico rail load, driver and motor temperatures. See [the voltage-drop calculation](POWER.md) for the low supply tolerance case. Check voltage at both drivers.
* This is a load allocation, not a worst-case certification. Two windings per motor each at full nameplate current would give about 13.18 W under those assumptions, outside the 12 W branch. Do not use a full-current two-phase drive to try to recover published thrust. Startup, chopper ripple, stall, plug drop and deceleration remain outside this estimate. The 247 µF bulk alone stores 17.8 mJ at 12 V. With the wall supply there is no controlled output ramp. The design assumes a cold connection. A reset or loss of holding torque invalidates the corresponding position reference.
