# V4 wiring · two independent axes · cold exchange only

The [TripleA data sheet, E-8 to E-9](https://triplea-robotics.com/wp-content/uploads/TripleA-robotics_WINGMAN_Brochure.pdf#page=32) specifies a passive, unshielded M8, eight-pin A-coded pair rated 30 V AC/DC and 1.5 A per pin at 40 °C, 3 A peak. It requires disconnection of power and elimination of residual energy **before either mating or separating**. Treat both power and communications as potential backfeeds. Keep the [48 V B601-RS motor bus](https://wiki.seeedstudio.com/rebot_arm_b601_rs_mit_control/) and its CAN pair completely separate. Never use the chassis for current return.

The tool changer supplies **no voltage of its own**. This design uses an external regulated 24 V DC supply. The table applies only to the named M8 modules. Check your part numbers before making any cable. The schematic is a design for bench qualification. No power or data connection was tested.

## Interface and harness

The local reference models are WM1-A-01-01-01 (robot, female) and WM1-A-01-02-01 (tool, male). They require a **male** arm-side plug and **female** tool-side plug. The alternative WM1-A-01-02-02a takes a male plug on the tool. Confirm labels and mating orientation. If the modules differ, stop before cabling and use the relevant manufacturer's drawing.

The following assignments belong only to this dedicated harness. They are proposed numbers on the **robot module's M8**. Verify the far end of each circuit individually, without power, with both modules and both cables assembled. Label the actual far-end pin and wire color in the blanks. Connector face and solder-side views are mirrored. Do not infer pass-through wiring, including from cable colors.

| Robot contact | Circuit | On-tool destination | Metered far end |
|---:|---|---|---|
| 1 | +24V_TOOL | Motor supply rail and buck input | ____ |
| 3 | 0V_TOOL | Power star return and serial reference | ____ |
| 4 | RS-485 A | MAX3485 pin 6 | ____ |
| 5 | RS-485 B | MAX3485 pin 7 | ____ |
| 2, 6, 7, 8 | Spare, individually isolated | No connection | ____ |

Check continuity through each path, absence of shorts to every other path and casing, and polarity on a dummy load with the tool electronics disconnected. Test with the same cable length and routing as the build. Use flex-rated wire with supported service loops. Keep both wires of each motor phase together. Test noise with the drivers switching.

## Circuit

    Bench side                                 Coupled tool
    regulated 24 V -> F1 -> protected switch -> K1a -- 1 --+-- VMOT on both carriers
                                                          +-- 5 V buck -> Schottky -> Pico VSYS
                                                          +-- 2.2 kΩ / 1 W -> 0V
    supply return / adapter signal common ---> K1b -- 3 ----- 0V star
    Mac -> dedicated USB/RS485 A -----------> K1c -- 4 ----- CH0 A
                               B -----------> K1d -- 5 ----- CH0 B

- F1 is a 1 A DC-rated branch fuse sized with the wire. Use an adjustable, reverse-blocking supply switch with inrush control, independently current-limited to ≤1 A. A fused lead alone does not control inrush. Check cable voltage drop, inrush and supply transients at the contacts, including deceleration. Reject peaks reaching 30 V. Design for the ejector moving while the plunger motor stays energized under full spring load. Measure their combined draw, minimum voltage at the tool, missed steps, heat and drift throughout this condition. A brownout may let the spring pull the plunger back. If input limiting trips or the hold slips, reject this configuration. Never reduce hold current during tip disposal. A 24 V, 1 A limit gives a 24 W input budget. Motor phase current differs from supply current.
- K1 denotes four normally open, DC-rated isolation poles on the stationary side, suitable for the load and low-level differential signals. For a bench trial, use a complete manual disconnection of the upstream harness while mechanically coupled. Automated exchange requires a separate verified interlock, contact and discharge monitoring and safe default off on controller failure. No latch sensor is assumed.
- Across **each** driver VMOT/GND place 100 µF, 50 V electrolytic and 100 nF ceramic with short leads per [Pololu](https://www.pololu.com/product/2133). Observe polarity. Use one common 2.2 kΩ, 1 W input bleeder, plus 1 kΩ across the buck output and 1 kΩ across 3V3 to provide defined discharge. The input resistor dissipates about 0.26 W at 24 V. The two bulk capacitors alone give an ideal 0.44 s time constant. Measure residuals on all rails and signal pins. A timer alone cannot establish isolation. Keep capacitors, hot parts and wiring away from the donor and exposed contacts.
- Per the [Pico 2 external supply diagram](https://pip-assets.raspberrypi.com/categories/1005-raspberry-pi-pico-2/documents/RP-008299-DS-1-pico-2-datasheet.pdf?disposition=inline#page=17), the [buck](https://www.pololu.com/product/2843) feeds VSYS via SS14 (anode at buck, band toward VSYS). Leave VBUS unconnected. Tie logic returns to the star, keep motor current out of sensor ground. Never attach a second USB lead, powered programmer, externally biased data lead or battery during exchange. Use separate 5 V and 3.3 V test points. Keep exposed board away from liquid and provide an insulating drip guard and strain relief before powered handling.

## Physical layout

The upper motor drives the plunger through 09. The lower motor presses the donor eject button through 10. Their controls must remain independent. Each magnet is 3 mm diameter by 2 mm thick, bonded flush in the slide with the active pole facing its stationary sensor in the cage wall. Adjust sensor locations for the real switching thresholds before bonding. A Hall switch gives a slide reference. It cannot detect tip loss, leakage, piston drift at full stroke or a jammed donor linkage.

The 11 carrier puts two 51 × 49 mm perfboards parallel to XZ. Four through holes are on 45 × 43 mm centers and pass through the two boards and insulating spacers. Short edges are 3 mm from the holes. From the outer (negative Y) side, the nominal internal stack is 2.7 spacer + 1.6 board + 28.4 spacer + 1.6 board + 2.9 spacer, all in mm. Match spacers to measured wall separation. Keep solder joints short, covered and isolated. The end is open for loading, before fitting the shell. The CAD represents bare boards only.

- On one board place the bare Pico 2 lengthwise between the fastener rows. Route flying leads to GP0/1/2, motor control and sensors. Use a soldered MAX3485CPA+ along one edge with local 100 nF, plus the 5 V regulator. Leave the USB receptacle disconnected. The Pico occupies almost the entire board length. Confirm edge clearance, access and the space for solder connections before trimming.
- Place two low-profile DRV8825 boards on the other board with 100 nF and 100 µF each close to VMOT. Put capacitors on their sides, secure separately with insulation, stagger the tallest components and check the assembled stack. Components face inward, with a combined height under 26 mm at opposing positions. Bench-test and temperature-test with the real, closed shell. If this fails, keep the assembly off-arm until redesigned.
- The four-wire pigtail passes through the deck at (−56, −21). Use a short grommet at the Ø7.2 opening, and a strain-relief tie through both slots. The M8 hardware stays outside. Two Ø9.2 ports face the motors. Keep harness loops and splices clear of both projecting screws. Route each probe's leads flat through its cage window along the stationary side. If the conductors cannot clear the shell, recess them in the outer frame before use. Never let the cover push a sensor toward a slide.

## Low-voltage connections

| Pico 2 GPIO name or net (use GPIO numbers) | Destination |
|---|---|
| GP0 UART0 TX, GP1 UART0 RX | [MAX3485CPA+](https://www.analog.com/media/en/technical-documentation/data-sheets/MAX3483-MAX3491.pdf#page=8) DI pin 4 and RO pin 1, respectively. 3V3 to pin 8, GND to pin 5. |
| GP2 | Tie DE pin 3 to active-low RE pin 2. Connect both to GP2 with 10 kΩ pulldown to ground. Low receives. Drive high only for a bounded reply, then wait for UART shift completion before deasserting. |
| GP6, GP7, GP8 | Plunger STEP, DIR, active-low ENABLE |
| GP9, GP10, GP11 | Eject STEP, DIR, active-low ENABLE |
| GP12, GP13 | Plunger and eject Hall OUT. One 10 kΩ pull-up to 3.3 V each. |
| GP14, GP15 | Separate driver FAULT inputs. Pull each to 3.3 V with 10 kΩ. |
| GP16, GP17 | Plunger and eject RESET respectively. Fit 4.7 kΩ pulldown on each RESET. |
| Both carriers | 10 kΩ ENABLE pull-up to 3V3, 10 kΩ STEP and DIR pulldowns. SLEEP to 3V3, RESET held low until authorized. MODE0/1/2 = low/low/high for 1/16 step. |
| Both motors | Per [drawing](https://files.omc-stepperonline.com/11N13S0754AA4-100RS_Full_Datasheet.pdf), red/brown to A1/A2, yellow/orange to B1/B2. Verify pairs unpowered. Verify motion signs with donor removed. |
| [US5881LUA](https://www.adafruit.com/product/158) × 2 | 1 supply from 5 V, 2 GND, 3 open-drain output pulled up to **3.3 V only**. Local 100 nF at each device. South pole toward marked face. |

Use a short point-to-point RS-485 link, initially 115200 8N1, with termination matching the twisted pair at each physical end as required. Count onboard resistors once. Use an adapter with a signal reference, connected to the isolated tool return on the stationary side. Provide switchable 120 Ω far-end termination for 120 Ω cable. Verify A/B polarity and idle bias off-tool first. Do not route USB through these contacts. The controller needs an independent watchdog and fault handling before unsupervised use.

[Pololu 2133](https://www.pololu.com/product/2133) uses I_limit = 2 × VREF. For this exact carrier the 0.75 A motor rating corresponds to **0.375 V maximum reference**. Start lower on the unloaded bench, verify limiting, heat and thrust, then qualify each setting. Recalculate for a different carrier. Never hot-plug windings. Supply power alone must leave both drivers inhibited. Test boot and brownout at a dummy load before fitting the pipette.

## Exchange sequence

1. Park only with no tip, empty known contents, both actuators clear, no reserved work and no held blowout. Close the control lease. Verify the mechanical state separately.
2. Disable drives, silence and isolate data, switch off tool power, isolate the harness and verify residual charge is gone at the interfaces on both sides. No robot-drive power changes are part of this design.
3. Only then allow tool exchange. For initial testing keep the robot off and supported, and fit the parts by hand at the bench. With an unsensed latch, require physical seat confirmation. Keep contacts de-energized when separated.
4. Once fully coupled and confirmed, reconnect the harness with supply disabled, power the tool, establish a fresh identity and lease, then permit explicit initialization at an appropriate location. Reconnect never triggers a stroke. Communication loss mid-stroke is a fault, not a request to disconnect a moving tool.
