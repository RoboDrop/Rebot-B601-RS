# Wingman V6 R4 · ONiLAB 7010101014

[Parts by supplier](Quote.html) · [Interactive model](Explorer.html) · [Assembly](ASSEMBLY.md) · [Wiring](Wiring.svg) · [Engineering](ENGINEERING.md)

**Keep the fitted Jubilee receiver and intact tube. Leave the thumb button off.** The holder uses two motors, two Hall references and five stored positions. There are no replacement button stops, adjustable stop screws, guide cap, heat-set inserts or custom power PCB. This is the current prototype design. It supersedes the earlier layouts and their shopping lists.

![P and E drives inside the enclosure](drive.png)

## Parts for one tool

**Three checkouts, four expected shipments, $203.27 estimated remaining.** With the original $42.53 DigiKey order the project estimate is $245.80. The 31 new lines cost $140.68 before freight, duty and tax. If all seven workshop items are missing, allow $274.35 remaining and $316.88 including the paid order. [Supplier list](Quote.md) · [DigiKey import](DigiKey-R4.csv) · [Delivered estimates](Delivered.csv)

The standard Wingman pair has a female robot module and a male tool module. The list assumes a 1.5 m moving lead and a 1 m fixed tool lead. Actual variants and routing remain unconfirmed. The [assembly notes](ASSEMBLY.md#parts-used-in-the-model) cover stacked magnets and the prototype side pins.

|Assembly|R4 selection|
|---|---|
|P|StepperOnline 28LN24L01-233, 120 mm screw. A guided split shoe prevents rotation.|
|E|StepperOnline 25LN48L01-334, captive. The stem passes through a closed guide printed as part of the P motor frame.|
|Electronics|Pico 2, MAX3485, two US5881 references, two Pololu 1182 drivers, Pololu 2843, DFRobot FIT0737.|
|Supply|Triad WSU120-1000 with Adafruit 368 and the paid 1 A fuse. Isolated from robot power.|
|Hardware|Seven new prints. M3 and M4 nuts load into printed pockets. The original receiver needs no reprint.|

## What was checked

The STEP assembly reopened with 79 valid solids. No overlap above 0.001 mm³ appeared in the 242,881 sampled relative positions or the 853 pairs swept over the independent travel ranges. P can stay depressed through E motion and return in the model. [Assembly checks](evidence/assembly.json) cover the closed guide, nut pockets, frame and cover placement. The guide tail clears the P motor by 2.29 mm, plug by 2.32 mm and regulator envelope by 2.30 mm.

**Prototype assumptions.** The original handle supplied the stops. The [calibration table](source/positions.h) leaves the five actual counts unset. The viewer uses the original 17 and 21.5 mm as travel scenarios and the measured 22.5 mm as a rest offset. Spring return, fitted clearances, forces, hold accuracy, power transients and loaded docking remain unmeasured. The largest uncertainty is a tight tip requiring more force than the ejector can deliver. See [force estimates](ENGINEERING.md#force-assumptions-and-motor-choice). No force gauge is included.

## Files

|Use|Open|
|---|---|
|CAD|[Assembled STEP](V6_review.step) · [GLB](V6_review.glb) · [Parameters](source/design.json) · [Editable CAD](source/build.py) · [Rebuild](ENGINEERING.md#reproducibility)|
|Views|[Closed](assembly.png) · [Exploded](explode.png) · [Plunger](pusher.png) · [Installed dimensions](Bench.pdf)|
|Print geometry|[Individual parts](parts/) · [Four MK3S 3MF layouts](MK3S/). Plate 01 is reference only. No G-code.|
|Controller|[Wiring and pinouts](ELECTRICAL.md) · [Fused lead](POWER.md) · [Position logic](ENGINEERING.md#software-travel-limits) · [Placement](Board.svg) · [Interactive pads](Pads.html) · [Holes](Pads.csv) · [Nets](Nets.csv)|
|Purchasing|[Supplier list](Quote.html) · [Quote CSV](Quote.csv) · [Full BOM](BOM.csv) · [Cost worksheet](Cost.html) · [Comparisons](COST.md)|

The STEP uses the original receiver triangles and reconstructed motor exteriors. Donor internals, the Wingman metal assembly and flexible wires are outside that file. The blue tab, rod, barrel and electronics include estimated geometry. The viewer and quote tools work offline. No orders, changes to carts, firmware installation, Motion Studio edits or robot commands are included.
