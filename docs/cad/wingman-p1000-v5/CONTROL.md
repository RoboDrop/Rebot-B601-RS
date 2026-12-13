# Stroke control and qualification

V5 targets a dedicated Pico 2 controller and a separate host link. I reviewed the November 11 Vero / RoboSwap proposal at `/Users/neilson/Desktop/Loom Video Files/api_proposal.py`. The files below implement **offline calculations and acceptance logic**. There is no firmware, serial driver, live arm integration, tip detector, pressure sensor or independent proof of delivery. The prototype should remain off-arm.

## Motion contract

P increases toward the nozzle. After removing the handle there is no dial, counter or guaranteed first stop. Determine four positions on the installed mechanism with a displacement indicator and an empty air path. Establish the free spring return, light continuous contact, end of metering and safe blowout hold. The manual 1000 µL strokes K and L are comparison points. A hard stop is never a homing target. Keep E at its measured reference except during disposal.

| Operation in proposal | Implementation target |
|---|---|
|initialize|Explicit, dry and attended. Establish both magnetic edges using repeat approaches in one direction. Limit search by known initial position and travel. Do not search if state, sleeve location or safe spring support is unknown. Record homing uncertainty.|
|aspirate|Explicit pre-position at the metering end before immersion, which displaces air. Retract P over the calibrated interval with the spring following. Account for declared air and reserve. Reject if measured return cannot follow the peak rate.|
|dispense|Advance P proportionally to the independently fitted dispense map. Partial deliveries end at the commanded point. Keep a signed displacement and contents ledger.|
|mix, wait|Finite pairs of aspiration and dispensing with separately qualified rates. Avoid reversal lash, track temperature and include dwell on the device. No extra blowout.|
|blow_out|Apply the separately measured extra travel only when intended. Leave P loaded at that fixed position until the release conditions below. Reject an automatic return while a wet tip is present.|
|purge|Separate request at a confirmed safe destination. Do not silently discard liquid on reconnect.|
|eject_tip, release_blowout|Independent E motion while P stays fixed. See disposal contract below.|
|aspirate_batch, dispense_aliquot|Validate sum of deliveries, air and reverse reserve against actual tip capacity and piston displacement. Address each aliquot by batch and index. Invalidate uncertain residuals. Never replay an index.|
|prepare_for_swap|Reject unknown contents, tip, jam, held blowout or queued work. Require dry, no tip, verified park, loss of command authority and cold contacts. No latch sensing is implied.|

The control boundary follows the proposal. Verify serial, firmware and calibration ID. Bind a lease to the current boot ID. Prepare immutable step lists with method revision, tip epoch, state revision, accepted rates and time bounds. Deduplicate mutations before acting and reject conflicting IDs and expired timestamps. Start explicitly against a monotonic window only with measured clock/jitter bounds. Unsupported timing or synchronized motion remains disabled. On a timeout query the original ID. Treat lost history, pauses away from known boundaries, missed references and uncertain tip state as unknown. Block replay. On stop or lease loss cancel unstarted work, inhibit new motion, attempt to preserve the existing hold where electrically safe and report partial progress. Reconnect, reset and fault acknowledgement do not initialize or resume a stroke. Firmware must independently qualify stop latency, reset behavior and heating.

## Disposal interlock

1. At the end of dispensing, request blowout hold. Confirm physical P position.
2. Withdraw while holding P. Confirm clear over waste externally.
3. Issue eject_tip. Keep P enabled at the same step index and current. Give **zero P steps** through both E extension and return. A keyed hole in 06 drives the stock sleeve both ways. No mechanical return of P is involved.
4. Check that E is home, P has stayed down and the tip is physically gone. The operator must confirm on this version. A Hall edge cannot establish tip absence. Only then accept a new release_blowout request.
5. A jam, stall, slip, reset, loss of communication or missing tip evidence blocks release. Quarantine uncertain contents. A lead screw can backdrive or lose position during a brownout. This is a powered hold, with no passive anti-return guarantee. If passive protection is required, qualify a separate brake before allowing liquid.

[disposal.py](control/disposal.py) tests the required order and tip epoch. [flow.py](control/flow.py) integrates smooth ramps for gentle, short ramp and staged flow, checks peak acceleration, and accounts for aliquot capacity. Both derive from the offline V4 calculations. [Test results](evidence/offline-tests.txt) include hold loss, replay, incomplete tip evidence and low-volume rejection.

## Sizing

A 2 mm lead with 200 steps/revolution gives 100 full steps/mm and 1600 requested pulses/mm at 1/16. For a measured metering interval S mm, the linear starting estimate is 1000/S µL per mm. At a hypothetical S = 16 mm, 10 µL spans 0.16 mm or 16 full steps. A 0.05 mm reversal loss could cost 3.13 µL. Microstepping does not establish liquid accuracy. At 300 rpm the screw would move 10 mm/s, corresponding to 625 µL/s in that example before ramps. No speed or capacity is certified.

The motor listing supplies 0.060 N·m holding torque and no running thrust curve. Screen a measured axial load F with T = F × 0.002 / (2π η). An example 20 N at assumed 25% efficiency requires 0.0255 N·m while moving. The E axis has a roughly 16.8 mm offset from screw to blade. At that example load the slide carries an additional 0.34 N·m moment. The 12 mm bearing, 30 mm nose guide and latch need physical testing for binding and flex. Do not infer thrust from static torque alone.

## Bench qualification

* **Before the drives.** Confirm correct shoulder seating, full spring support, free axial return in every orientation, sleeve alignment and latch travel. If the handle supplied a missing stop, retaining feature or spring seat, stop and revise 03/05 from measurements. Compare the free stack to the manual donor. Never force or shorten the stem. Check that tips seal on the original cone and release without pulling the cone.
* **Before installing the donor.** Bench-test boot and brownout with a dummy spring. Check polarity, reference repeatability over 30 approaches, axial displacement versus pulses both ways, screw engagement, sliding friction, throughput and temperature. Establish hard independent commissioning limits inside the measured free range. Measure the peak force of the actual mechanism with a force gauge. Require at least 1.5× that force on a separate spring load at the chosen rate with no missed steps. Do not overload the donor. Verify that power, connector peak current and temperature remain within ratings with the cover closed.
* **Dry assembly.** Check the P free-end alignment, transfer point, blowout and margin to bottoming manually. Require at least 1 mm clearance beyond qualified P and E travel before any limit or interference. Indicate P during 30 E press/return cycles with representative tips and a warm hold. Reject detectable retraction, jam, lateral lift, retained tip or missed reference. Recheck the mounting hardware, guide retention and printed threads after cycling. Treat the E hook window as wear-sensitive. Repeat after a longer endurance run before operational use.
* **Water only.** Verify the assembled stock donor first if practical. Work vertically over a catch tray with distilled water equilibrated to room conditions. Check for leakage and air ingress. Use a calibrated balance suitable for the smallest volume, evaporation control and a documented temperature-dependent gravimetric conversion. At each tip type, loading approach and rate, take at least ten independent gravimetric deliveries per target at 100, 200, 500, 750 and 1000 µL. Record net mass, temperature, displacement, direction, dwell, time, tip lot, rate, bias and CV. Include fresh tips as well as repeated strokes. Establish separate monotone maps for aspiration, dispense and reversal loss. Confirm on independent data and intermediate points, with a repeat after warming and on a second day. Set acceptance limits for the intended application before use. If a point fails, exclude it from capabilities.
* **Experimental range.** Only after the above, evaluate 50, 20 and 10 µL separately with appropriate microbalance uncertainty and evaporation blanks. The manual donor is rated 100–1000 µL. Even that rating does not transfer to a motorized replacement body. A small step increment gives no assurance at 10 µL.
* **Mixing and blowout.** Increase rate incrementally on water while checking for bubbles, splash, incomplete return, changing mass and slip. Validate actual tip release over waste with held P, then explicit release. Use the fastest qualified profile only. Recalibrate after service, tip changes, deviations in reference, or changes to the mechanism.

Copy [water.csv](control/water.csv), use one row per independent weighing with net mass in mg and your measured conversion in µL/mg. Use a distinct method key for each tip, profile and condition. Run `python control/calibration.py measurements-water.csv results.csv` for mean, bias, sample SD and CV. The script writes only a new file and issues no commands. It makes no automatic pass decision.
