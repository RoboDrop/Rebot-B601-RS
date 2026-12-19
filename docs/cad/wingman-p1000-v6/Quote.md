# R4 · Three checkouts for one prototype

[Interactive checklist](Quote.html) · [DigiKey import, 15 lines](DigiKey-R4.csv) · [Cost assumptions](COST.md) · [Full ledger](BOM.csv)

Estimated $203.27 remaining and $245.80 including the one order already placed. Excludes items listed separately under supplies. Assumes a female robot module and a male tool module, US outlet, 10.25% sales tax and the existing Jubilee print. Only the original receiver has been fitted. Check the [module variants and cable lengths](ELECTRICAL.md#fixed-end-and-removable-plug) before ordering. Both DigiKey rows go in one checkout. Pololu fulfills its own parcel. Freight, duty and tax are estimates.

The DigiKey import covers $109.98 in merchandise. Use one copy of the import. Do not repeat the three Pololu lines. The heat shrink, tape, solder, epoxy, PETG and USB items below are separate.

If the tool is the **female WM1-A-01-02-02a**, replace the one female CDM818 line with **1 × [CDM817-08A-01MRA-1M-67](https://www.digikey.com/en/products/detail/same-sky-formerly-cui-devices/CDM817-08A-01MRA-1M-67/16682039)**, DigiKey 2223-CDM817-08A-01MRA-1M-67-ND, $14.98. Keep the wrist lead. That variant is $201.51 estimated remaining under the same assumptions.

|Shipment|Merchandise|Shipping|Duty reserve|Tax|Estimated delivered|
|---|---:|---:|---:|---:|---:|
|1 · StepperOnline|$24.14|$15.00|$7.00|$3.19|$49.33|
|2 · DigiKey|$81.70|$4.99|$4.50|$8.84|$100.03|
|2 · DigiKey Marketplace (Pololu)|$28.28|$6.50|$0.00|$2.90|$37.68|
|3 · Bolt Depot|$6.56|$9.00|$0.00|$0.67|$16.23|
|**Remaining**|$140.68|$35.49|$11.50|$15.60|$203.27|

## 1 · StepperOnline · $24.14

|Qty|Direct part link|Description|Each|Line|Notes|
|---:|---|---|---:|---:|---|
|1|[28LN24L01-233](https://www.omc-stepperonline.com/27x30-8mm-pm-non-captive-linear-stepper-motor-0-46a-lead-1mm-0-039-length-120mm-28ln24l01-233)|Plunger motor with 120 mm screw|$9.94|$9.94|Harness parts in DigiKey order|
|1|[25LN48L01-334](https://www.omc-stepperonline.com/25-2x15mm-pm-captive-linear-stepper-motor-0-5a-lead-1-22mm-0-048-travel-13-5mm-25ln48l01-334)|Ejector motor with 230 mm leads|$14.20|$14.20||

## 2 · DigiKey · $81.70

|Qty|Direct part link|Description|Each|Line|Notes|
|---:|---|---|---:|---:|---|
|1|[0511100660](https://www.digikey.com/en/products/detail/molex/0511100660/1144838)|Molex 2x3 receptacle|$0.38|$0.38||
|2|[0797581096](https://www.digikey.com/en/products/detail/molex/0797581096/10483008)|Molex 24 AWG 300 mm socket/socket|$1.40|$2.80|Four half-leads after route and cavity checks|
|1|[EEU-FC1H470](https://www.digikey.com/en/products/detail/panasonic-industry/EEU-FC1H470/266330)|47 uF 50 V buck input|$0.49|$0.49||
|1|[1404182](https://www.digikey.com/en/products/detail/phoenix-contact/1404182/4080333)|Phoenix Contact male, M8 A, 8-pin right angle, 1.5 m PUR|$24.51|$24.51|Moving wrist. Standard female robot module.|
|1|[CDM818-08A-01FRA-1M-67](https://www.digikey.com/en/products/detail/same-sky-formerly-cui-devices/CDM818-08A-01FRA-1M-67/16682042)|Same Sky female, M8 A, 8-pin right angle, 1 m PVC|$16.57|$16.57|Fixed on removable tool. Requires male tool module.|
|1|[WSU120-1000](https://www.digikey.com/en/products/detail/triad-magnetics/WSU120-1000/3094981)|Triad 12 V 1 A US supply, 5.5 x 2.1 mm center positive|$8.00|$8.00|Standard positive center only. Paid axial fuse goes in the positive lead.|
|1|[Adafruit 368](https://www.digikey.com/en/products/detail/adafruit-industries-llc/368/1528-1386-ND/5629434)|2.1 mm female DC jack to screw terminals|$2.00|$2.00|Fixed end only, secure and insulate terminals|
|1|[Adafruit 6181](https://www.digikey.com/en/products/detail/adafruit-industries-llc/6181/26690434)|24 AWG silicone ribbon, 10 cores × 1 m|$2.95|$2.95|Split for short power leads, Hall wiring and jumpers. Mark both ends.|
|10|[109-UV100M-001](https://www.digikey.com/en/products/detail/cnc-tech/109-UV100M-001/24420780)|100 mm UV nylon cable ties|$0.032|$0.32|8 installed. The 10-piece price break costs less than 8 singles.|
|4|[8015](https://www.digikey.com/en/products/detail/radial-magnets-inc/8015/15276818)|Radial Magnets N35 discs, 3 × 1 mm axial|$0.29|$1.16|Two face-to-face pairs. One 3 × 2 mm stack per axis.|
|1|[PAD2](https://www.digikey.com/en/products/detail/busboard-prototype-systems/PAD2/19200351)|BusBoard PadBoard-2, 100 × 80 mm plated, 39 × 31|$14.02|$14.02|Trim to 100 × 60, retaining central 23 rows.|
|1|[FIT0737](https://www.digikey.com/en/products/detail/dfrobot/FIT0737/13688358)|DFRobot USB-A to RS485, CH340|$8.50|$8.50|Use A+, B− and GND. Leave 5 V disconnected.|

## 2 · DigiKey Marketplace (Pololu) · $28.28

|Qty|Direct part link|Description|Each|Line|Notes|
|---:|---|---|---:|---:|---|
|2|[1182](https://www.digikey.com/en/products/detail/pololu/1182/10450403)|A4988 driver with header strips|$9.19|$18.38||
|1|[2843](https://www.digikey.com/en/products/detail/pololu/2843/10451170)|D24V5F5 5 V regulator with header|$8.95|$8.95||
|1|[965](https://www.digikey.com/en/products/detail/pololu/965/26906582)|Pico header 1x40 split into 2x20|$0.95|$0.95||

## 3 · Bolt Depot · $6.56

|Qty|Direct part link|Description|Each|Line|Notes|
|---:|---|---|---:|---:|---|
|4|[22520](https://boltdepot.com/Product-Details?product=22520)|M6x16 cap, tool side|$0.44|$1.76|Order individual pieces|
|2|[22484](https://boltdepot.com/Product-Details?product=22484)|M4x12 cap, mount to deck|$0.17|$0.34|Order individual pieces|
|2|[22624](https://boltdepot.com/Product-Details?product=22624)|M3x12 90-degree flat head, body ears|$0.18|$0.36|Order individual pieces|
|2|[22779](https://boltdepot.com/Product-Details?product=22779)|M4x16 button, P flange|$0.21|$0.42|Order individual pieces|
|4|[22982](https://boltdepot.com/Product-Details?product=22982)|M4 hex nut, two P flange and two adapter|$0.06|$0.24|Order individual pieces|
|2|[22820](https://boltdepot.com/Product-Details?product=22820)|M3x12 button, E flange|$0.15|$0.30|Order individual pieces|
|12|[22981](https://boltdepot.com/Product-Details?product=22981)|M3 hex nut, two E flange, four cover, four feet, two ears|$0.05|$0.60|Order individual pieces|
|1|[22993](https://boltdepot.com/Product-Details?product=22993)|M3 DIN 985, P cross clamp only|$0.10|$0.10|Order individual pieces|
|1|[22991](https://boltdepot.com/Product-Details?product=22991)|M2.5 hex nut, E output|$0.05|$0.05|Order individual pieces|
|4|[4527](https://boltdepot.com/Product-Details?product=4527)|M6 zinc washer 6.4 ID, 12 OD, 1.4 to 1.8 thick|$0.05|$0.20|Order individual pieces|
|8|[18940](https://boltdepot.com/Product-Details?product=18940)|M3x14 button, 4 feet and 4 cover|$0.15|$1.20|Order individual pieces|
|1|[6383](https://boltdepot.com/Product-Details?product=6383)|M3x20 cap, P split clamp|$0.07|$0.07|Order individual pieces|
|4|[7689](https://boltdepot.com/Product-Details?product=7689)|M2.5x5 pan, board fasteners|$0.05|$0.20|Order individual pieces|
|2|[8702](https://boltdepot.com/Product-Details?product=8702)|M2.5 × 8 cup-point set screw, as captive side pin|$0.36|$0.72|Slip in by hand with socket out. No tapping or preload. See assembly note.|

## Supplies only if missing · $61.30

|Qty|Direct part link|Description|Each|Line|Notes|
|---:|---|---|---:|---:|---|
|1|[DigiKey Adafruit 4559](https://www.digikey.com/en/products/detail/adafruit-industries-llc/4559/12396896)|Multicolor heat shrink, 280 pieces|$9.95|$9.95|Insulation, fuse sleeves and wire ID. No marker needed.|
|1|[DigiKey CQT2-10MM](https://www.digikey.com/en/products/detail/chip-quik-inc/CQT2-10MM/27526855)|Chip Quik polyimide tape, 10 mm × 33 m|$4.90|$4.90|Board insulation, magnet retention and edge protection.|
|1|[DigiKey Adafruit 592](https://www.digikey.com/en/products/detail/adafruit-industries-llc/592/10669955)|USB-A to Micro-B data cable, 3 ft|$2.95|$2.95|Pico programming, only if missing.|
|1|[DigiKey Adafruit 5030](https://www.digikey.com/en/products/detail/adafruit-industries-llc/5030/14617347)|USB-C plug to USB-A socket adapter|$0.95|$0.95|Only for a USB-C host without an available USB-A port or hub.|
|1|[DigiKey HYPER-PETG TRANSPARENT 1KG](https://www.digikey.com/en/products/detail/creality-3d/HYPER-PETG-TRANSPARENT-1KG/25021665)|Creality Hyper PETG, 1.75 mm, 1 kg|$23.69|$23.69|Only if short of PETG. Allow about 0.4 kg plus contingency.|
|1|[Home Depot 1943587](https://www.homedepot.com/p/205761597)|Loctite Quick Set epoxy, 0.85 oz syringe|$8.98|$8.98|Bond magnet stacks and sensors. Check polymer compatibility.|
|1|[Home Depot 327788](https://www.homedepot.com/p/100494065)|Bernzomatic electronics rosin-core solder, 0.5 oz|$9.88|$9.88|Use electronics solder and a soldering iron. No plumbing flux.|

If all listed supplies are missing, estimate $274.35 remaining and $316.88 including the paid order. Includes a fourth checkout for Home Depot pickup and heavier DigiKey shipment. See [per-order estimates](Delivered.csv).
