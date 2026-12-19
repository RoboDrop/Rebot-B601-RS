# Wingman V5.3 · Jubilee P1000

**Print only [01_Jubilee_body.3mf](MK3S/01_Jubilee_body.3mf) for the first fit.** It contains one [original body.stl](parts/body.stl). Use either file. This supersedes the V5.2 receiver that would not start on the black barrel. Keep the donor intact and leave both motors off the shopping cart for now.

[Assembly viewer](Explorer.html) · [Assembly STEP](Jubilee_V53.step) · [GLB](Jubilee_V53.glb) · [Parts](parts/) · [Purchasing](BUY.md) · [Wiring](WIRING.md) · [Bench qualification](CONTROL.md)

## First print · MK3S with 0.4 mm nozzle

1. Open plate 01 in PrusaSlicer. Select the MK3S 0.4 profile and the PLA profile for your spool. Leave the wide flange on the bed and the **round threaded opening down**. Use 100% scale, 0.15 mm layers, a 0.20 mm first layer, 5 perimeters, 5 top and bottom layers, 30% gyroid and no supports, raft or inside brim. Use the profile's normal elephant-foot compensation, zero additional XY or hole offset and a clean, correctly set first layer. Keep the outer perimeter near 25–27 mm/s. The 3MF holds geometry and placement only.
2. Let the part cool. Look for a lip, seam blob, loose strands or a bridged first groove. Inspect the actual bore in the **Barrel entry** view in [Explorer](Explorer.html). Leave the thread profile alone.
3. **Do the fit on the bench.** Leave the motor, coupler, ejector linkage and housing off. Keep the white pusher uncut. Support the spring stack and make sure the ring and spring can pass without snagging. Present the black barrel squarely to the large round opening. Turn backwards gently to feel the start, then clockwise with fingertips. Stop if it binds, skips, feels loose, or needs force. A pass requires an easy start, flat shoulder contact without rocking, and easy removal. Repeat once. Do not use the donor as a tap.
4. Separately try the original ejector rod through the rectangular guide. Check the sleeve catches and returns on its spring without pinching. Verify a dry tip comes off while P stays still. Stop here if anything catches. If the barrel still refuses to start, the next useful evidence is a close-up of the cooled printed opening and black thread side by side. No fine caliper reading is needed.

![Thread sections from both meshes](thread-section.png)

The prior redraw reduced the nominal diameter at the thread crests by 0.80 mm, reduced the groove diameter by about 2.10 mm and changed the entry and runout. Those changes could prevent a start. They do not isolate the cause of this particular failed print. The new [body](parts/body.stl) and [connector](parts/connector.stl) match [zlite's original files at c1dcc98](https://github.com/zlite/Jubilee-drive/tree/c1dcc9846488e1d2ca3e23593f210ae45a7ee021) byte for byte. [Plate 01 verification](evidence/body-3mf.json) found zero coordinate difference across all 9,590 triangles before bed translation. No A–J reading drives this model.

## Compatibility and build order

The [author](https://github.com/zlite/Jubilee-drive/blob/c1dcc9846488e1d2ca3e23593f210ae45a7ee021/README.md) recommends a 100–1000 µL donor and shows a 10–100 µL example. The [lower assembly](https://github.com/zlite/Jubilee-drive/blob/c1dcc9846488e1d2ca3e23593f210ae45a7ee021/assembly5.jpg) and [coupling](https://github.com/zlite/Jubilee-drive/blob/c1dcc9846488e1d2ca3e23593f210ae45a7ee021/assembly6.jpg) explain how the original works. Interchangeability with this ONiLAB 7010101014 remains unproven.

**The intact white piston tube extends through the open motor end.** The stock powered arrangement relies on a shortened tube and a snap connection. Keep the tube intact. Do not close the motor over it. The STEP and viewer show the proposed powered layout with the internal piston tube omitted. Before modifying any donor, prove its spring seats, snap retention, axial locations, travel through blowout, available force and return on a compatible spare or reversible mock-up. If these cannot be established, keep the original working pipette recoverable and pause the powered build.

![Open case, nozzle on left and independent ejector on right](drive.png)

|Part|Origin and function|
|---|---|
|Teal holder at left|Original Jubilee body including thread, relief, slot, mounting ears, switch features and motor pilots.|
|P, immediately behind the holder|Jubilee [25LN48L01-334](https://www.omc-stepperonline.com/25-2x15mm-pm-captive-linear-stepper-motor-0-5a-lead-1-22mm-0-048-travel-13-5mm-25ln48l01-334) captive motor and unmodified amber connector. The connector flag travels in the original slot.|
|E, at right|Second identical motor and second stock connector. Its split nose is a proposed contact for the original ejector button. The custom slide guides the flag. The button, rod, latch, sleeve, return spring and cone remain ONiLAB parts. Check that the nose stays centered, resists buckling and leaves no mark.|
|Custom hardware|Direct Wingman adapter, deck, adjustable E bracket and cover. Blue and grey donor shapes are clearance estimates. No forearm or handle clamp.|

**Ejection does not command P.** Keep the piston physically down throughout the E press and spring return. Verify the tip actually dropped before releasing P. The [offline tests](evidence/offline-tests.txt) check the intended command order. They cannot demonstrate spring return, lost steps or hold under power loss. No controller or robot motion is included.

## Print planning

|Plate|PLA estimate|Settings and status|
|---|---|---|
|[01 · body](MK3S/01_Jubilee_body.3mf)|5 h 31 min · 44 g|First fit only, settings above.|
|[02 · two original connectors](MK3S/02_Jubilee_connectors.3mf)|56 min · 6 g|Defer. 0.15 mm, 5 walls. Split ends down. Add an outer brim and bed-only support under the projecting tabs. Keep supports out of the split and bore.|
|[03 · adapter, deck and E slide](MK3S/03_structure.3mf)|13 h 20 min · 139 g|Defer. 0.20 mm, 5 walls, support the adapter flange overhang from the bed. Inspect the locating spigot, side holes and slide rails.|
|[04 · cover](MK3S/04_cover.3mf)|13 h 36 min · 143 g|Defer. 0.20 mm, 3 walls, outside face down, no supports.|

[Reference slices](evidence/slices.json) used CuraEngine's MK3 profile, 0.20 mm first layer, 1.75 mm filament, nominal 45 mm/s printing and 27 mm/s external walls, 30% gyroid, 5 top and bottom layers. No brim in estimates. PrusaSlicer and actual temperatures will differ. [Plate 01 toolpath check](evidence/receiver-slice.json) covers 406 layers. A clear centerline cannot establish matching thread flanks. PLA is intended for supervised bench checks. Check creep, heat and load capacity independently before relying on printed parts under load.

## Mechanical assembly after fit checks

![Exploded view](explode.png)

1. Dry-fit the two existing front countersinks to the two M3 inserts on the underside of the deck. Align the rear side holes with the printed cheeks. Use two M3×12 flat heads and insert two Ø2.5 × 8 smooth pins laterally. The cover ribs retain the pins. Secure them temporarily on the bench with the cover off. Do not drill, retap, glue or file the Jubilee body.
2. Check P on the bare body without the donor. The two M2 pilots are on the small end. Align the flag with the diagonal slot before sliding it into the holder. Verify connector engagement with the actual output and check ear retention and screw length without forcing the pilots. Only combine with a proven compatible piston assembly.
3. Attach E to the flat face of the separate slide with two M2 screws. The tab passes between the rails. Attach the slide with two M3×14 buttons and washers through the deck slots. Position E just clear of the relaxed button. Check full dry ejection and return with P stationary. The 24 mm adjustment range accommodates different resting positions. The forward end can reduce available button travel against P. Check both end clearances before locking the bracket.
4. For the loose [Wingman tool side](https://triplea-robotics.com/wp-content/uploads/TripleA-robotics_WINGMAN_Brochure.pdf#page=27), seat the adapter index first, then use four M6×16 screws and 1 mm washers. Nominal projection is 5 mm. Respect the manufacturer's 6.5 mm insertion limit. Check actual engagement, load spreading, index and creep. Bolt the deck to the stalk with two M4×16 from below before closing the case. Keep the assembly supported off the arm.
5. Fit the board to the open cover with four M2.5×5 screws. Install strain relief through the deck window. Keep wires off moving parts and verify full travel and Hall edges with the cover open. Check pin retention, board height and cable bends. Close with four M3×14 from the top. Follow [wiring](WIRING.md) and [qualification](CONTROL.md) before any powered bench evaluation.

[Engineering checks and rebuild instructions](ENGINEERING.md) · [Stock mesh survey](evidence/Jubilee.json) · [Parameters](source/design.json) · [Hashes](SHA256SUMS.txt)
