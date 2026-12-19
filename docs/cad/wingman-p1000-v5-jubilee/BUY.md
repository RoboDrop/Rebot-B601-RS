# Wingman V5.3 · Jubilee parts list

**Purchase hold · December 14, 2026.** The only order is DigiKey, $42.53. This list is historical. The [revised design and cost review](../wingman-p1000-cost-study/README.md) supersedes the motor, wiring and cost assumptions below. No additional orders or expedited shipping.

**Buy nothing for the first fit.** Use your PLA and the existing ONiLAB. Verify the barrel starts, seats squarely and backs out, the original rod latches and returns, and the piston solution has enough stroke and force. See the [fit checks](README.md) before ordering.

Retire the V5.2 NEMA 11 list, bearings, ground shafts, external screws and pushers. Do not order those parts for this revision. The exact Jubilee motor was backordered when checked December 13, 2026. Use the full suffix. The similarly named M01 variant has different windings.

Budget **about $138** for two drives, electronics and materials. This uses the direct motor price and December 12 estimates for the unchanged electronics. Assumes existing Wingman modules and leads, donor, power supply and tools. Whole packs, tax, shipping, unavailable parts, a spare donor and bench equipment can raise that. No order was placed.

## Drives and communications · $63.24

|Order qty|Item and supplier link|Specification|Line USD|
|---:|---|---|---:|
|2|StepperOnline [25LN48L01-334](https://www.omc-stepperonline.com/25-2x15mm-pm-captive-linear-stepper-motor-0-5a-lead-1-22mm-0-048-travel-13-5mm-25ln48l01-334)|Two identical captive units, one for P and one for E. $14.20 each, 0.5 A per phase, 1.22 mm/rev, 13.5 mm travel.|28.40|
|2|[Pololu 1182](https://www.pololu.com/product/1182)|A4988 carriers, R068, one per motor|17.90|
|1|[Pololu 2843](https://www.pololu.com/product/2843)|D24V5F5 5 V 500 mA step-down regulator|8.95|
|1|[Waveshare 22456](https://www.waveshare.com/usb-to-rs485-b.htm)|USB TO RS485 (B) host adapter|7.99|

[Manufacturer drawing](https://files.omc-stepperonline.com/25LN48L01-334.pdf) · [Electrical plan](WIRING.md) · [Import the electronics CSV](DigiKey.csv). Before ordering, verify the actual mounting ears, front boss, output thread and extension, rear projection, lead exit and travel. P uses the original printed seat. The second use of the connector as a button pusher is experimental.

## DigiKey · $24.08

For one unit, the CSV contains 11 lines. Ten ceramics and ten 10 kΩ resistors cost less at the listed quantity breaks than buying exactly seven and nine. Use the specified part numbers, through-hole packages and small-quantity packaging.

|Order qty|Item and supplier link|Specification|Line USD|
|---:|---|---|---:|
|1|[SC1631](https://www.digikey.com/en/products/detail/raspberry-pi/SC1631/24627142)|Raspberry Pi Pico 2, bare, no headers. Choose cut tape.|6.12|
|1|[MAX3485CPA+](https://www.digikey.com/en/products/detail/analog-devices-inc-maxim-integrated/MAX3485CPA/1702227)|3.3 V RS-485 transceiver, 8-PDIP|10.74|
|2|[US5881LUA-AAA-000-BU](https://www.digikey.com/en/products/detail/melexis-technologies-nv/US5881LUA-AAA-000-BU/431876)|Melexis through-hole Hall switch|1.26|
|1|[0251001.MXL](https://www.digikey.com/en/products/detail/littelfuse-inc/0251001-MXL/700718)|Littelfuse axial 1 A fuse, insulate near supply|1.24|
|2|[EEU-FC1V101](https://www.digikey.com/en/products/detail/panasonic-industry/EEU-FC1V101/266303)|Panasonic 100 µF 35 V radial, Ø8 mm|1.20|
|1|[1N5819RLG](https://www.digikey.com/en/products/detail/onsemi/1N5819RLG/917656)|onsemi axial Schottky, cut tape|0.56|
|10|[K104K15X7RF5TH5](https://www.digikey.com/en/products/detail/vishay-beyschlag-draloric-bc-components/K104K15X7RF5TH5/286555)|Vishay 100 nF 50 V ceramic, 7 used|1.70|
|10|[MFR-25FBF52-10K](https://www.digikey.com/en/products/detail/yageo/MFR-25FBF52-10K/13219)|Yageo 10 kΩ ¼ W 1%, 9 used|0.42|
|2|[MFR-25FBF52-4K7](https://www.digikey.com/en/products/detail/yageo/MFR-25FBF52-4K7/9138176)|Yageo 4.7 kΩ ¼ W 1%|0.22|
|4|[MFR-25FBF52-1K](https://www.digikey.com/en/products/detail/yageo/MFR-25FBF52-1K/13011)|Yageo 1 kΩ ¼ W 1%|0.40|
|2|[MFR-25FBF52-120R](https://www.digikey.com/en/products/detail/yageo/MFR-25FBF52-120R/9138050)|Yageo 120 Ω ¼ W 1%, check built-in termination before fitting|0.22|

## Other materials · about $51

|Order qty|Item and supplier link|Specification|Line USD|
|---:|---|---|---:|
|2|[AMF 20087](https://amfmagnets.com/products/neodymium-disc-3mm-x-2mm)|Axially magnetized neodymium discs, Ø3 × 2 mm. Confirm availability.|0.80|
|1|[Voptronics 100 × 150 mm perfboard](https://www.voptronics.com/double-sided-fr-4-prototype-pcb-perforated-board.html)|One two-pack, 2.54 mm pitch, 1.5 mm nominal. Trim one to 100 × 60 mm and check post seating against 1.6 mm CAD allowance.|2.99|
|0.33 kg|PLA|Approximate filament used at $25/kg.|8.28 est.|
|1 set|Fasteners and inserts below|Assorted hardware allowance.|22.00 est.|
|1 set|Wire, grommet and insulation|22 AWG power, 26 AWG signal, twisted pair, sleeves and strain relief.|9.00 est.|
|1 set|Removable sensor supports and magnet retention|Fit after validating flag travel.|8.00 est.|

## Hardware quantities for one tool

The screw lengths are CAD selections. Confirm the actual head, engagement and available depth on the loose components. The metal fasteners in the model show principally their occupied space. Check insert supplier pilots in scrap first.

|Qty|Specification|Use|
|---:|---|---|
|4 + 4|[M6×16 socket caps](https://www.accu.co.uk/metric-cap-head-screws/3867-SSCF-M6-16-A2) plus flat washers, ID 6.4, OD ≤12, 1.0 thick|Adapter to tool side, nominal 5 mm protrusion|
|2 + 2|[M4×16](https://www.accu.co.uk/metric-cap-head-screws/3841-SSCF-M4-16-A2) socket caps plus [M4 heat inserts](https://cnckitchen.store/products/heat-set-insert-m4-x-8-1-50-pieces), about 8 long, Ø5.7 pilot in model|Deck to adapter|
|4|[M2.5×5 pan head](https://www.accu.co.uk/pozi-pan-head-screws/9381-SPP-M2-5-5-A4)|Tapped Ø2.1 cover posts for board|
|8|[M3 inserts](https://cnckitchen.store/products/heat-set-insert-m3-x-5-7-100-pieces) · length 5.7, nominal Ø4.2 pilot|2 deck, 2 E slide, 4 cover|
|2|[M3×12 90° countersunk](https://www.amazon.com/s?k=M3x12+90+degree+flat+head+screw) · head OD about 6|Existing holes in the Jubilee ears|
|6|[M3×14 button heads](https://www.amazon.com/s?k=M3x14+button+head+ISO+7380) and [two 3.2 × 8 × 0.6 washers](https://www.amazon.com/s?k=M3+3.2+8+washer)|4 through deck into cover, 2 with washers through slots into E slide|
|2|[Ø2.5 × 8 straight dowels](https://www.amazon.com/s?k=2.5mm+x+8mm+dowel+pin)|Deck cheeks into original side sockets|
|4|[M2×6 plastic tapping screws](https://www.amazon.com/s?k=M2x6+pan+head+self+tapping+plastic)|P and E motor ears. Jubilee specifies M2 tapping screws. Verify real retention before loading. A nominal 2 mm pilot can give little purchase.|

Amazon fastener links are size searches. Match actual dimensions before purchase. The sensor placement and magnetic gap remain unverified. [Jubilee](https://github.com/zlite/Jubilee-drive) offers an optional mechanical switch. This electrical design uses the existing two Hall inputs for separate references.

## Already on hand or separately required

* [ONiLAB 7010101014, ASIN B07HPJQD5H](https://www.amazon.com/dp/B07HPJQD5H?th=1), 100–1000 µL. Already owned. Retain the original shaft, seal, piston, springs, collar, hook and universal cone. Keep every removed component for reassembly. Use the intended [universal 1000 µL tips](https://onilabus.com/products/onilab-lab-micropipette-adjustable-volume-single-channel-pipettors) for fit and water validation.
* Existing [TripleA](https://triplea-robotics.com/wp-content/uploads/TripleA-robotics_WINGMAN_Brochure.pdf#page=36) tool side WM1-P-02-01-01, pair of electrical modules and matching cable ends detailed in [WIRING](WIRING.md). If missing, the specified open leads are WM1-A-02-02-02 on the robot and WM1-A-02-02-01 on the tool. Verify part numbers first.
* Switched isolated 12 V bench source with current limiting and controlled startup, Micro-USB data cable for Pico programming, multimeter, calipers, M2.5 tap, insert iron, fine file, reamers, soldering tools. For qualification use an indicator, force gauge, thermometer and balance or external calibration service. No automatic exchange interlock or independent tip sensor is priced.
