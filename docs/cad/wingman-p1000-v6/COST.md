# R4 · Cost of one prototype

[Itemized ledger](BOM.csv) · [Editable cost check](Cost.html) · [Mechanical quantities](ASSEMBLY.md)

The only payment is **$42.53 delivered**. The receipt covers 11 lines at $24.52 merchandise, $13.99 freight, $2.65 tax and $1.37 estimated tariff charged. The receipt identifies MFR-25FRF52-4K7, where the [old CSV](../wingman-p1000-v5-jubilee/DigiKey.csv) used MFR-25FBF52-4K7. Both refer to 4.7 kΩ. The ledger uses the invoiced number and prices. No replacement of the paid parts is proposed. The donor, one fitted print, Wingman hardware and two electrical modules are credited as owned, excluding their historical capital cost. No other purchase or old cart is credited.

## Three checkouts

[Order checklist and editable costs](Quote.html) · [Item links](Quote.md) · [DigiKey import](DigiKey-R4.csv) · [Delivery calculations](Delivered.csv)

|Where to order|Lines|Goods|Freight allowance|Duty allowance|Estimated tax|Estimated delivered|
|---|---:|---:|---:|---:|---:|---:|
|StepperOnline|2|$24.14|$15.00|$7.00|$3.19|$49.33|
|DigiKey, including Pololu|15|$109.98|$11.49|$4.50|$11.74|$137.71|
|Bolt Depot|14|$6.56|$9.00|$0|$0.67|$16.23|
|Remaining|31|$140.68|$35.49|$11.50|$15.60|**$203.27**|

The project estimate is **$245.80** including the original order. This is a procurement estimate for one R4 prototype with existing workshop stock. No one has obtained a binding quote. The prices are US catalog observations at the listed quantities. A second Triad listing showed $7.56. The estimate uses the higher [$8.00 listing](https://www.digikey.com/en/products/detail/triad-magnetics/WSU120-1000/3094981). No carts were edited.

1. **StepperOnline** · Select one warehouse for both motors and economy delivery. The budget assumes China fulfillment. Allow $15 freight plus $7 for duties or brokerage. See [delivery and import terms](https://www.omc-stepperonline.com/import-tax-vat). If duty is included in a prepaid service, count it once. The $7 is a planning reserve, independent of any statutory tariff rate.
2. **DigiKey** · Import the 15 lines once. The 12 direct lines cost $81.70. [Ground Advantage starts at $4.99](https://www.digikey.com/en/help-support/delivery-information/delivery-time-and-cost) when eligible. Allow $4.50 for possible line tariffs, roughly the same proportion as the previous invoice. Actual countries of origin, exemptions and assessed amounts can differ. The three [Pololu](https://www.digikey.com/en/products/detail/pololu/1182/10450403) lines cost $28.28, incl. two drivers. DigiKey offers [one checkout](https://www.digikey.com/en/help-support/dk-marketplace/marketplace-payment-options) with [separate shipping](https://www.digikey.com/en/help-support/dk-marketplace/marketplace-shipping-options). Allow $6.50 for that shipment. If split out, the same parts are [1182 × 2](https://www.pololu.com/product/1182), [2843 × 1](https://www.pololu.com/product/2843) and [965 × 1](https://www.pololu.com/product/965) at $27.80 together before [direct freight](https://www.pololu.com/ordering). Buying direct saves $0.48 at equal freight and adds one checkout. These are alternatives, never both.
3. **Bolt Depot** · Order by the piece in one parcel. Allow $9 for standard domestic freight. The [catalog](https://boltdepot.com/Product-Details?product=8702) shows piece and package prices. Use the individual quantities in the checklist.

The budget applies the [CDTFA Fremont rate of 10.25%](https://cdtfa.ca.gov/taxes-and-fees/rates.aspx) to goods plus duty reserves, rounded separately by shipper. It excludes separately stated freight from the tax base for estimation. Actual tax treatment, stock, freight, order minimums, marketplace fees, import handling and delivery addresses can change checkout totals. Replace each allowance with the actual line once known. No expedited freight or extra items to reach thresholds. The rate and charges in the worksheet are editable.

## M8 pair

The [standard TripleA interface](https://triplea-robotics.com/wp-content/uploads/TripleA-robotics_WINGMAN_Brochure.pdf#page=32) uses robot WM1-A-01-01-01 female and tool WM1-A-01-02-01 male. Only the modules are on hand. If the tool is the **female WM1-A-01-02-02a**, replace the one female CDM818 line with **1 × [CDM817-08A-01MRA-1M-67](https://www.digikey.com/en/products/detail/same-sky-formerly-cui-devices/CDM817-08A-01MRA-1M-67/16682039)**, DigiKey 2223-CDM817-08A-01MRA-1M-67-ND, $14.98. Keep the wrist lead. That variant is $201.51 estimated remaining under the same assumptions. The mechanical set number alone does not identify the contact sex. Both recommended pigtails are 8-contact A-coded right-angle M8 × 1 with free wire ends, 26 AWG, 30 V and 1.5 A. The fitted key angle, wrist reach, service loop and enclosure route remain unverified. See [wiring](ELECTRICAL.md#fixed-end-and-removable-plug).

* **Order one of each, $41.08 combined.** [Phoenix 1404182](https://www.digikey.com/en/products/detail/phoenix-contact/1404182/4080333) male PUR 1.5 m costs $24.51, and [Same Sky CDM818-08A-01FRA-1M-67](https://www.digikey.com/en/products/detail/same-sky-formerly-cui-devices/CDM818-08A-01FRA-1M-67/16682042) female PVC 1 m costs $16.57. Securing PVC on the removable tool saves $8.80 compared with the earlier $49.88 pair. The [Phoenix specification](https://www.phoenixcontact.com/en-us/products/sensoractuator-cable-sac-8p-m-8mr-15-pur-1404182) gives cyclic bending data at 51 mm radius. This says nothing about torsional life.
* **Excluded comparison.** A [Same Sky CDM817-08A-01MRA-2M-67](https://www.digikey.com/en/products/detail/same-sky-formerly-cui-devices/CDM817-08A-01MRA-2M-67/16682111) male at $19.63 would bring the pair to $36.20. No comparable wrist flex rating was found. The recommended list retains the PUR lead for $4.88 more.

## Hardware

The two threaded pins cost $0.72 combined. The side pins provide secondary retention. The ear screws clamp the Jubilee body. See [assembly conditions](ASSEMBLY.md#parts-used-in-the-model). If smooth bearing surfaces are required, replace both 8702 items with two [WDS 662-200708 smooth pins](https://www.wdscomponents.com/en-us/2-5mm-x-8mm-steel-precision-dowel-pin), $0.29 each listed, plus a separate order with unknown freight and minimum. This alternate is excluded. The [four magnets](https://www.digikey.com/en/products/detail/radial-magnets-inc/8015/15276818) form two stacks. The [PAD2](https://busboard.com/PAD2) board is cut to size. Neither change requires additional printed parts. Fit and endurance of substitutions have not been demonstrated.

## Supplies and exclusions

The [seven stock items](Quote.html#stock) are heat shrink, polyimide tape, a Micro-B data cable, a USB-C host adapter if needed, PETG, epoxy and electronics solder. Existing stock is unconfirmed. Add only missing items. All seven together add $61.30 merchandise. With $8.49 for the heavier DigiKey shipment and local Home Depot pickup at no shipping charge, allow **$274.35 remaining, $316.88 including the paid order**. That case needs a fourth checkout. No value has been assigned to travel, labor, electricity or existing capital equipment. Both scenarios assume access to normal hand tools, appropriate metric taps, a cutter and drill for the board, heat source for sleeving, soldering equipment and multimeter. No replacement parts, powered testing, qualified flex harness redesign or subsequent build iterations are budgeted.
