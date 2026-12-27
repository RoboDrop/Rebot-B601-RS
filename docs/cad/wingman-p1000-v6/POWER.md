# R5 · One fused supply lead

[Wiring](Wiring.svg) · [Controller pinout](ELECTRICAL.md) · [Parts list](Quote.html)

Use one [Triad WSU120-1000](https://catalog.triadmagnetics.com/Asset/WSU120-1000.pdf) US wall adapter and an [Adafruit 368](https://www.adafruit.com/product/368) female jack. The standard [positive-center version](https://www.digikey.com/en/products/detail/triad-magnetics/WSU120-1000/3094981) has a 5.5 × 2.1 mm plug. The -R variant reverses polarity. The adapter provides isolated 12 V DC ±5%, 1 A rated, with internal short-circuit and overvoltage protection. The supply, jack, fuse and USB adapter all stay off the tool. There is no stationary PCB, switch, box or connection to the arm's power bus.

|Fixed side|Connection to the robot M8 lead|
|---|---|
|Jack plus|24 AWG pigtail → paid [Littelfuse 0251001.MXL](https://www.digikey.com/en/products/detail/littelfuse-inc/0251001-MXL/700718) 1 A axial fuse → pin 1|
|Jack minus|24 AWG pigtail → insulated splice shared by pin 3 and USB adapter GND|
|DFRobot FIT0737 A+ and B−|Pins 4 and 5, respectively. Leave 5 V open.|
|Pins 2, 6, 7, 8|Individually insulated|

Use bare stranded ends in the terminal clamps. Place the fuse near the jack, sleeve each joint and cover the fuse and exposed terminals with insulating heat shrink. Anchor the jacket and both sides of the splice to stationary support, outside the moving loop. The fuse leads carry no strain. Reserve two of the eight listed ties for this. Use the spare three-core run for A, B and common if the breakout cannot reach the USB adapter. Trace the actual paths through both passive modules with power disconnected. Match by pin number and continuity. Cable colors may differ at either end. Use at most 0.25 m each for the extra 24 AWG pigtail and return. At 0.084 Ω/m assumed, 0.5 m of copper adds about 0.042 Ω or 0.041 V at 0.97 A. Include this in the total loop loss. Route the removable lead to the controller as shown in the diagram.

The adapter's nameplate and fuse do not provide a precise 1 A current clamp, controlled ramp or reverse-polarity protection. Its low voltage DC plug provides disconnection. Make the DC connections with mains unplugged to avoid hot plugging the driver capacitors. The Wingman changes with both power and data isolated and residual voltage discharged, per [TripleA](https://triplea-robotics.com/wp-content/uploads/TripleA-robotics_WINGMAN_Brochure.pdf#page=32).

The [hot estimate with both motors on](ELECTRICAL.md#electrical-feasibility) is 10.65 W, up from 7.83 W in R4. At 11 V on the board that is 0.97 A, close to the 1 A rating of both the supply and the fuse. With P at 0.30 A and E enabled only while it moves, long holds are 6.83 W and 0.62 A, and an ejection peaks at 9.33 W and 0.85 A. **Use those settings.** At the adapter's bottom tolerance of 11.4 V, 0.40 V of loss corresponds to 0.47 Ω total loop resistance at 0.85 A. That 11 V point is a calculation case, not a guaranteed bus minimum. For example, at 1 Ω total and constant 9.33 W, solving x² − 11.4x + 9.33 = 0 for the higher bus voltage x gives about 10.51 V and 0.89 A. The same sum at 10.65 W gives 1.03 A, over the rating. Actual cable, contact and fuse resistance, startup and motor transients remain unmeasured. Driver current settings still apply.
