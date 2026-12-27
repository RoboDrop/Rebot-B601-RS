# V6 R5 · Mechanical assembly

[What changed from R4](CHANGES.md)

Use the existing receiver. Seven new prints, regular metric nuts, no heat-set inserts and no separate travel stops. The build is a prototype. No changes to the donor are required.

![Exploded assembly](explode.png)

## Parts and orientation

The black shaft points toward decreasing station s. The wide flange on the white receiver is at s ≈ 0. The deck is the reference for height h. The electronics sit in the removable cover. In the viewer, hide the cover and select any part by name. P is the plunger and E is the ejector.

| File | Role | Print analysis only |
|---|---|---|
|body|Original device thread, slot, spring cavity and ears|Use the existing print. Plate 01 is for reference.|
|01_mount|Indexed Wingman adapter|Flange toward bed, support the overhang.|
|02_deck|Receiver cheeks, P rails, P sensor support, input and tie windows|Flat back down. Keep bores and rail surfaces clean.|
|03_P_frame|Angled P motor mount and one-piece E guide, new in R5|Guide end toward bed. Review support under the sensor extension and webs.|
|04_cover|Screw guard, pin restraint, board posts and vents|Outer face down. Inspect long walls for curl, splits and screw post creep.|
|05_P_clamp|P thrust pad, split screw clamp, guide key and magnet|Pad down. First layer flare and contact flatness matter.|
|06_E_frame|E motor plate with open bottom clearance for P screw, new in R5|Motor face down.|
|07_E_slider|New in R5. E contact, straight guide stem and M3 nut slot|Side down. Keep bridges and support away from the sliding faces.|

[Plate checks](evidence/plates.json) cover geometry and placement. 3MF files contain no printer settings. The catalog material is PETG for a later qualification. The PLA reference is only a geometric and mass estimate. Reference MK3 slicing used 0.4 nozzle, 1.75 material, 0.45 line width, 0.20 first layer, 0.15 on plates 01/03 and 0.20 on 02/04, 5 walls except 3 on 04, 30% gyroid and 5 top/bottom layers. Bed supports on 02/03. Estimates include supports. Recheck bridge sag, support access, hole compensation, wall adhesion and heat creep on the actual material before any release. No operator print is requested.

## Parts used in the model

The two Ø3 × 2 magnet envelopes each represent two [Radial 8015](https://radialmagnet.com/our-magnets/disk-n35-nicuni-plated-d3mm-x-1mma/) Ø3 × 1 discs. Bring the flat faces together so they attract, keep them concentric and bond around the outside. Do not add a layer between the discs. Establish the exposed pole before bonding. Field strength, stack height and the actual switch point must be checked on the assembled prototype.

The CAD shows two Ø2.5 × 8 pin envelopes. For one hardware shipment the list uses [Bolt Depot 8702](https://boltdepot.com/Product-Details?product=8702) as loose pins in the Ø2.72 printed deck holes. Slide in by hand, socket out. Do not tap the holes, drive the screws or tighten against the receiver. The two ear screws clamp the receiver. The cover ribs capture the lateral pins. Thread crests can wear the plastic and the cup end shortens the effective bearing length. This substitution has no demonstrated durability. If there is rocking, binding or marking, replace both with smooth Ø2.5 × 8 pins as detailed in [cost notes](COST.md#hardware). Never force a fit.

## Assembly order

1. **Adapter.** Slide two M4 nuts into 01 from +Y. The flats face the side walls of the slots. Seat the pilot, align the index and fit four M6×16 with 6.4 × 12 × 1.6 washers before attaching the deck. Nominal projection is 4.4 mm, ranging from 4.2 to 4.6 for washer variation alone. The [Wingman limit is 6.5 mm](https://triplea-robotics.com/wp-content/uploads/TripleA-robotics_WINGMAN_Brochure.pdf#page=27).
2. **Deck.** Load two M3 hex nuts from underneath 02 at the receiver ears. Seat them at the bottoms of their recesses. The other eight M3 pocket nuts enter sideways, four from the outside of the frame feet and four from inside the cover. Hold each loose nut in place with a temporary strip of tape until the screw engages. Mount 02 with two M4×12 caps. Keep their heads below the slide path. Bring the tool cable through the deck window and secure the jacket at the slots.
3. **P drive.** Turn the screw out of the 35 mm motor. Cut the 5.5 mm M3 tip off its end and deburr. Thread the screw back in from the rear, **uncut plain end** first, so that end faces the shoe and the cut end never passes through the motor. Fit the motor to 03 with two M3×12 button screws and M3 nuts. Center its boss in the bore before tightening. The wire block points up and toward −Y. M4 heads do not fit beside the can. Fit the Ø3 × 2 magnet in 05. Seat the plain screw end in the blind bore of the shoe. The single M3×20 goes across the slit from −Y into the nylon locknut on +Y. The screw end bears against the blind wall in compression. The tongue reacts torque between the two deck rails. The tube receives a flat axial push.
4. **E drive.** Use one of the four Haydon motors. Pick one whose shaft moves smoothly. With the donor absent and frames off the deck, fit the M3 nut sideways in 07 and its magnet on +Y. Feed the stem from the nozzle side through the closed guide on 03. The lower foot stays forward of the guide. Pass the E motor nose through the loose 06 plate from behind. Leave the connector unplugged. Hold the stem square and turn the **motor body** to engage the M3 thread. Stop within the last turn with the connector pointing down and toward −Y. One turn is 0.5 mm, so a gap of up to 0.5 mm can remain between the shaft shoulder and the stem. Thrust then passes through the nut, and the measured E park count absorbs the offset. The seated joint uses the captive nut without adhesive. Avoid forcing the captive shaft to turn.
5. **Frames.** Use two M3×12 button screws and M3 hex nuts on the E flange. Plug the E cable in and tie its wires to 06 so they cannot reach the P screw. Lower both frames onto 02 together with the P tongue inside the rails and the P screw through the open slot in 06. Install four M3×14 buttons from below. There is no guide lid. To separate the drives, lift the frame assembly off the deck and reverse the E motor threading step.
6. **References and receiver.** Place the two US5881 sensors in the fixed arms facing their respective magnet poles. The marked faces look toward −Y and the magnet south poles toward +Y. The nominal magnet-to-sensor gap is 1.5 mm. Bond in place with thin epoxy clear of all running faces. Secure the fitted Jubilee receiver with two M3×12 flat heads and two lateral 2.5 × 8 pins. Retain the pins until the cover ribs enclose them. The original ejector spring and donor plunger return provide the return forces. Leave the thumb handle off and the tube intact.
7. **Cover.** Fit the [controller](ELECTRICAL.md) to 04 with four M2.5×5 pan screws in tapped posts. The component face points toward the drives. Keep the solder tails short, route leads away from both screw ends and secure the service loops. Fit the four remaining M3×14 buttons through the deck. For service disconnect power and USB, support the cover and retain the pins as the cover lifts.

## Fastener fit

The M3 slots accept 5.5 across flats × 2.4 high hex nuts, the adapter M4 slots 7 × 3.2. Side slots have 0.4 mm total width allowance and 0.35 mm total height allowance. Correct minor print burrs before assembly. Nominal screw extension beyond the nut at full seating is 1.1 mm on the adapter, 0.6 mm at feet and lid and 0.20 mm at the original ears. The last joint is sensitive to countersink depth. Confirm full engagement. The motor flanges have about 2.4 mm of excess thread on P and 2.6 mm on E. The design uses one locknut only on the moving clamp. Plastic around the nut seats limits usable tightening torque.

[Access model](evidence/assembly.json) checks nut loading, slide entry, motor body rotation space and frame and cover placement. Screwdriver access, flexible cables, thread phase and printed fit are practical assembly considerations.
