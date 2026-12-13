# Wingman V5.2 · order list

**No purchases needed for the PLA receiver fit.** Use the existing ONiLAB and try the printed receiver and ejector finger off the arm. Check free ring and spring passage, shoulder seating, spring support, repeatable return and a positive sleeve latch. Use a dry universal 1000 µL tip to check ejection. Defer drive purchases until those checks pass.

[Check off items by supplier](Order.html) · [Amazon US options](Order.html#amazon) · [DigiKey import CSV](DigiKey.csv) · [Bench assembly](README.md) · [Wiring](WIRING.md)

**Estimated additional parts cost $159.22 USD.** Pricing reviewed December 12, 2026. Prices are extended for the listed quantities. Estimates cover material used and shop stock. Allow extra for minimums, whole packs, a full spool, shipping, duties and tax. A checkout from scratch can exceed $200. The budget assumes the existing donor, Wingman, correct open leads, current-limited supply and shop tools. No orders placed.

**Amazon US.** The [third-party motor listing](https://www.amazon.com/dp/B0GVYW7Z7T) showed $191.74 each, compared with $24.14 direct per motor. Prefer StepperOnline. The [LM4UU four-pack](https://www.amazon.com/dp/B0FK5PN431) appeared at $7.79 in Amazon results. Verify the selected 4 × 8 × 12 mm size. The checklist distinguishes these observations from catalog matches and search shortcuts. The costs below still use the original suppliers.

## Drives and communications · $83.12

|Order qty|Item and supplier link|Specification|Line USD|
|---:|---|---|---:|
|2|[StepperOnline 11N13S0754AA4-100RS](https://www.omc-stepperonline.com/nema-11-non-captive-34mm-stack-0-75a-lead-2mm-0-07874-length-100mm-11n13s0754aa4-100rs)|NEMA 11 non-captive, 0.75 A. Includes a 100 mm Tr5×2 screw in each motor assembly. Listing showed China stock.|48.28|
|2|[Pololu 1182](https://www.pololu.com/product/1182)|A4988 carriers, R068, one per motor|17.90|
|1|[Pololu 2843](https://www.pololu.com/product/2843)|D24V5F5 5 V 500 mA step-down regulator|8.95|
|1|[Waveshare 22456](https://www.waveshare.com/usb-to-rs485-b.htm)|USB TO RS485 (B) host adapter|7.99|

[Motor drawing](https://files.omc-stepperonline.com/11N13S0754AA4-100RS_Full_Datasheet.pdf). V5 retains the V4 motor face assumptions of 23 mm square centers, Ø22 × 2 pilot, M2.5 taps with ≥3.5 mm useful depth. Confirm these dimensions with the supplier and check lead exit before committing. No extra lead screws, nuts or couplers are required. Do not substitute a captive motor, rotating output shaft, or different screw length.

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

## Mechanical parts and supplies · $52.02

|Order qty|Item and supplier link|Specification|Line USD|
|---:|---|---|---:|
|2|[ABRA MP-LBB-4](https://abra-electronics.com/3d-printers-en/linear-movement/bearings/linear-ball-bearing/mp-lbb-4-lm4uu-linear-ball-bearing-for-4mm-rods.html)|LM4UU, 4 mm bore × 8 mm OD × 12 mm length|7.98|
|2|[MISUMI SFJ4-80](https://us.misumi-ec.com/vona2/detail/110302634310/?HissuCode=SFJ4-80)|Configure straight hardened ground linear shafts, Ø4 g6 × 80 mm, plain ends. Confirm length within ±0.2 mm and quote.|10.00 est.|
|2|[AMF 20087](https://amfmagnets.com/products/neodymium-disc-3mm-x-2mm)|Axially magnetized neodymium discs, Ø3 × 2 mm. Confirm availability.|0.80|
|1|[Voptronics 100 × 150 mm perfboard](https://www.voptronics.com/double-sided-fr-4-prototype-pcb-perforated-board.html)|One two-pack, 2.54 mm pitch, 1.5 mm nominal. Trim one to 100 × 60 mm and check post seating against 1.6 mm CAD allowance.|2.99|
|0.29 kg|[PETG](https://www.prusa3d.com/category/prusament-petg/)|Final parts at assumed $25/kg. A 500 g spool covers the reference slice. Use existing PLA for the dry fit.|7.25 est.|
|1 set|Fasteners and inserts|Quantities below. Allowance assumes assorted hardware on hand.|12.00 est.|
|1 set|Wire and insulation|22 AWG stranded power, 26 AWG signal, twisted pair, heat shrink, grommet, ties, header strip and insulating film|6.00 est.|
|1 set|Retaining adhesive|Compatible with printed plastic and metal. Keep away from bearing races and fluid path.|5.00 est.|

## Fasteners · included in allowance above

Buy to the actual dimensions. The CAD shows clearance or tap cores and the nominal occupied volume of inserts. Measure the real pilot requirement before printing. Heat-set inserts expand into plastic. Test a matching pilot on scrap material.

|Qty|Specification|Where used|
|---:|---|---|
|4 + 4|[M6×16 socket caps](https://www.accu.co.uk/metric-cap-head-screws/3867-SSCF-M6-16-A2) plus flat washers, ID 6.4, OD ≤12, 1.0 thick|01 to tool side, nominal 5 mm protrusion|
|2 + 2|[M4×16](https://www.accu.co.uk/metric-cap-head-screws/3841-SSCF-M4-16-A2) socket caps plus [M4 heat inserts](https://cnckitchen.store/products/heat-set-insert-m4-x-8-1-50-pieces), about 8 long, Ø5.7 pilot in model|02 to stalk|
|9 + 9|[M3×8 ISO 7380](https://www.accu.co.uk/socket-button-screws/8102-SSB-M3-8-A2) low buttons plus [M3 heat inserts](https://cnckitchen.store/products/heat-set-insert-m3-x-5-7-100-pieces), 5–5.7 long, Ø4.2 pilot|03 ×3, 04 ×2, 07 ×4|
|8|[M2.5×10 DIN 912](https://www.accu.co.uk/metric-cap-head-screws/3806-SSCF-M2-5-10-A2), head OD ≤4.5|04 to motors, 3 mm engagement|
|2|[M3×6 flat point](https://www.accu.co.uk/flat-point-set-screws/4514-SSF-M3-6-A2)|Tapped Ø2.5 cross holes in 05, 06|
|4|[M2.5×5 pan head](https://www.accu.co.uk/pozi-pan-head-screws/9381-SPP-M2-5-5-A4)|Tapped Ø2.1 cover posts for board|

## Already on hand or separately required

* [ONiLAB 7010101014, ASIN B07HPJQD5H](https://www.amazon.com/dp/B07HPJQD5H?th=1), 100–1000 µL. Already owned. Retain the original shaft, seal, piston, springs, collar, hook and universal cone. Keep every removed component for reassembly. Use the intended [universal 1000 µL tips](https://onilabus.com/products/onilab-lab-micropipette-adjustable-volume-single-channel-pipettors) for fit and water validation.
* Existing [TripleA](https://triplea-robotics.com/wp-content/uploads/TripleA-robotics_WINGMAN_Brochure.pdf#page=36) tool side WM1-P-02-01-01, pair of electrical modules and matching cable ends detailed in [WIRING](WIRING.md). If missing, the specified open leads are WM1-A-02-02-02 on the robot and WM1-A-02-02-01 on the tool. Verify part numbers first.
* Switched isolated 12 V bench source with current limiting and controlled startup, Micro-USB data cable for Pico programming, multimeter, calipers, M2.5 and M3 taps, insert iron, fine file, reamers, soldering tools. For qualification use an indicator, force gauge, thermometer and balance or external calibration service. No automatic exchange interlock or independent tip sensor is priced.
