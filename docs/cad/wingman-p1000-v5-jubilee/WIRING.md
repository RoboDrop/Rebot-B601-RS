# V5.3 · Jubilee electrical assembly

[Open the wiring sheet](wiring.svg) · [Purchasing list](BUY.md)

![Wiring diagram and M8 face views](wiring.png)

## Use only the identified pass-through

[TripleA V6.0, E-8 and E-9](https://triplea-robotics.com/wp-content/uploads/TripleA-robotics_WINGMAN_Brochure.pdf#page=32) identifies WM1-A-01-01-01 on the robot (female) and WM1-A-01-02-01 on the tool (male). These match the repository's two M8 models. The -02-02a tool variant is female. Match the part labels on your actual modules before choosing cables. Other variants, especially M12, need their own wiring. The M8 modules are passive, eight contacts, A-coded IEC 61076-2-104, unshielded. Rating is 30 V AC/DC, 1.5 A **per pin at 40 °C**, 3 A peak. No duration assumed for the peak. The modules supply no power.

[E-12, page 36](https://triplea-robotics.com/wp-content/uploads/TripleA-robotics_WINGMAN_Brochure.pdf#page=36) gives the pin numbers and colors for TripleA's cables. Viewed at their mating faces with key down, male 1 is lower left, female 1 lower right, both 5 at top and 8 central. Solder views are mirrored. For open leads the matching cable numbers are WM1-A-02-02-02 (male for robot) and WM1-A-02-02-01 (female for tool). Both listed as 5 m. Keep tool pigtail short, supported and strain relieved. Never coil a full cable on the tool.

| Robot M8 | TripleA wire | This harness only | Actual tool pin / color, fill before wiring |
|---|---|---|---|
|1|White|+12 V dedicated|____|
|2|Brown|Isolated spare|____|
|3|Green|0 V and signal common|____|
|4|Yellow|RS-485 A, noninverting|____|
|5|Gray|RS-485 B, inverting|____|
|6|Pink|Isolated spare|____|
|7|Blue|Isolated spare|____|
|8|Red|Isolated spare|____|

These circuit assignments are a design choice. TripleA's cable table gives no guaranteed application functions or continuity matrix for the installed pair. On a loose, fully mated and de-energized assembly, trace all eight paths end to end, check isolation to adjacent contacts and case, then label both ends. Confirm the pair and polarity with a meter. Insulate the four unused wires individually. Do not parallel pins. The arm bus, chassis and robot CAN are outside this circuit.

## Stationary side

* Use an isolated, regulated bench source with adjustable current limit, controlled voltage ramp and output isolation. Set **12 V, limit ≤1 A**, add a 1 A DC-rated series fuse to positive near the source. Keep the dedicated adapter's signal common on pin 3 at the source. Do not use a cable with a smaller rating than the branch protection. The fuse alone cannot control inrush. With the tool fully assembled test inrush, line drop and regeneration at the modules and drivers. Keep within the lowest component limit at all times. Reject rail dropouts, excess ripple, input overvoltage and any interrupted piston hold under peak eject load.
* Use a short point-to-point link with [Waveshare USB TO RS485 (B)](https://www.waveshare.com/usb-to-rs485-b.htm), initially 115200, 8N1, only after checking signal polarity, common and idle bias on the bench. Use twisted pair beyond the pass-through where possible. Provide 120 Ω termination between A and B at the two ends for 120 Ω lines as needed. Count built-in termination once. Verify at the actual cable length beside both running drives. A/B nomenclature differs between vendors.
* **Cold exchange only.** Manufacturer instructions require removing power and dissipating residual electricity before tool change. For supervised bench exchange, first verify empty, tip absent, P and E safely parked and no active work. Disable drives. Stop data, switch off the source and fully unplug the separate supply and adapter harness upstream. The four open paths on the sheet represent this physical disconnection. Prevent backfeed from USB, external pullups, test instruments and programming leads. Verify zero residual voltage on both sides, including data and rails, before mating or separating. Check seating before reconnecting the isolated harness, then ramp the supply and require fresh initialization. An elapsed time alone cannot prove isolation. No automatic exchange circuitry is included. Unattended exchange would require independent switched isolation, discharge and latch verification.

## On the 100 × 60 perfboard

![Component placement viewed into open cover](board.png)

Use short soldered point-to-point wiring, separate power returns and a star near the two driver capacitors. Use insulated wire links of adequate gauge for the fused input and each phase. Identify P and E at both ends. Fit no headers taller than the component budgets. Keep signal wiring away from screw exits. With the board at stations 49–149, Y ±30, the component face points toward the motors. Hole centers are at 4 and 96 by 4 and 56 from the board corner. Drill Ø3.0 with copper cleared around them. Check all four screw heads and use insulating film behind the board. The board is installed on the open cover first. The CAD reserves rectangular component footprints and two cylindrical bulk capacitors. Leads and passive components need a dry layout before soldering. Trim underside leads to <2 mm. Stay within 14 mm populated height. Stagger the serial and power harnesses.

| Net | Connect |
|---|---|
|12 V|Both driver VMOTs, regulator VIN. At **each** driver fit 100 µF 35 V electrolytic (+ to VMOT) and 100 nF across VMOT and power GND. Input bleed 1 kΩ ¼ W across 12 V and 0 V, about 0.144 W.|
|5 V|[Pololu 2843](https://www.pololu.com/product/2843) VOUT to Hall supplies and 1N5819 anode. Banded cathode to Pico 2 VSYS pin 39 per [Pico 2 figure 8](https://pip-assets.raspberrypi.com/categories/1005-raspberry-pi-pico-2/documents/RP-008299-DS-1-pico-2-datasheet.pdf?disposition=inline#page=17). Leave VBUS free. Fit 1 kΩ bleeds on 5 V and VSYS to 0 V.|
|3V3|Pico 2 pin 36 to VDD on both A4988 carriers, MAX3485 pin 8, all pull-ups, both SLP and all six mode pins. Fit another 1 kΩ bleed to ground. No 5 V logic at the Pico.|
|0 V|Regulator GND, both GNDs on each driver, Pico GND pin 38, Hall returns, MAX3485 pin 5. Keep phase returns out of logic traces. Local 100 nF decoupling on VDD at each driver, MAX rail and each Hall supply.|
|GP0, GP1|UART0 TX → [MAX3485](https://www.analog.com/media/en/technical-documentation/data-sheets/MAX3483-MAX3491.pdf#page=8) DI pin 4. RX ← RO pin 1.|
|GP2|DE pin 3 and active-low RE pin 2 joined. 10 kΩ to GND. High only through completion of a bounded transmit. A is pin 6, B pin 7.|
|GP6, 7, 8, 16|P STEP, DIR, active-low ENABLE, active-low RESET in that order.|
|GP9, 10, 11, 17|E STEP, DIR, active-low ENABLE, active-low RESET in that order.|
|Both carriers|10 kΩ ENABLE up to 3V3. Separate 10 kΩ STEP and DIR down to ground. 4.7 kΩ RESET down per carrier. Set control pins before raising RESET. Verify boot, brownout and watchdog reset leave both bridges inhibited.|
|GP12, 13|P and E [US5881LUA](https://www.adafruit.com/product/158) OUT respectively. Each pin 1 to 5 V, 2 to GND, 3 to GPIO with its own 10 kΩ pull-up to 3V3. Verify package orientation and south pole response before any permanent attachment. The two home references are provisional. Keep the magnet on the exposed flag tip, clear of the guide, and the sensor on a stationary support. Prove switching, polarity, wire strain relief and mechanical clearance at both ends on the bench. Their final mounting locations depend on verified travel and remain open.|
|Motor phases|For each [25LN48L01-334](https://www.omc-stepperonline.com/25-2x15mm-pm-captive-linear-stepper-motor-0-5a-lead-1-22mm-0-048-travel-13-5mm-25ln48l01-334), black/red to 1A/1B and blue/yellow to 2A/2B. Meter each winding cold. Verify direction with the donor removed.|

[Pololu 1182](https://www.pololu.com/product/1182) with **R068** current resistors uses VREF = 8 × 0.068 × Imax. At 0.50 A max this gives **0.272 V**. Start lower unloaded. Confirm on the actual board and measure winding current. Do not compensate for the full-step current factor by exceeding the peak rating. Never connect or disconnect a winding under power. High/high/high selects 1/16. Supply current differs from phase current. The 12 W input allowance must also cover conversion and driver losses. Qualify it with simultaneous P hold and E motion, including the closed-case temperature rise. The 1182 exposes no position, stall or fault output. Treat a driver reset, missed reference, unexpected spring return or lost link as unknown physical state. No blind retries.
