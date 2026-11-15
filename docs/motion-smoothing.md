# Motion smoothing and speed validation

Research and software validation: 2026-11-14. Physical validation is outstanding.

## Findings from primary sources

- Limit jerk explicitly, in addition to velocity and acceleration. MoveIt recommends Ruckig as a separate jerk-limiting stage after time parameterization. Path-changing smoothing requires renewed collision checking. [MoveIt documentation](https://moveit.picknik.ai/main/doc/examples/time_parameterization/time_parameterization_tutorial.html)
- Keep the trajectory derivatives consistent with the position reference. ROS documents discontinuous velocity from linear position interpolation and acceleration continuity from quintic interpolation with consistent position/velocity/acceleration inputs. [ROS trajectory representation](https://control.ros.org/master/doc/ros2_controllers/joint_trajectory_controller/doc/trajectory.html)
- Synchronize axes without unintentionally changing the path. Ruckig supports velocity/acceleration/jerk constraints and phase synchronization for straight-line motions. Its time-optimal state-to-state solver is a strong candidate for future throughput optimization. [Ruckig](https://docs.ruckig.com/) and [API/readme](https://github.com/pantor/ruckig)
- Tune the trajectory to the actual mechanics and payload, and measure settling time as well as travel time. Lower jerk does not guarantee the best settling for every mechanism. [Performance Motion Devices](https://www.pmdcorp.com/resources/type/articles/get/s-curve-profiles-deep-dive-article)

## Implemented profile

The previous quintic has zero endpoint velocity and acceleration, but nonzero endpoint jerk `60 Δq / T³`. Entering or leaving a dwell therefore jumps in jerk. Merely speeding it up amplifies acceleration by the square of the time scale and jerk by its cube.

New plans use the scalar seventh-order profile:

```text
q(t) = q0 + (q1 − q0) s(t/T)
s(u) = 35u⁴ − 84u⁵ + 70u⁶ − 20u⁷
```

Its first three derivatives vanish at both ends, giving continuous position, velocity, acceleration, and jerk across rest-to-rest moves. This is the fixed-duration minimum-integrated-squared-snap polynomial with those endpoint constraints. It is monotone and shared by all seven coordinates, so it remains on each checked edge. It does not blend around obstacles or pass through sharp corners at nonzero velocity.

Duration is chosen analytically from the exact derivative extrema:

```text
T ≥ max over joints of:
  (35/16) |Δq| / velocity_limit
  sqrt((84/(5√5)) |Δq| / acceleration_limit)
  cbrt(52.5 |Δq| / jerk_limit)
T ≥ 0.25 s
```

This bounds the complete continuous reference, including between command samples. Ruckig was researched but is not a dependency or an implementation claim here. The chosen polynomial offers continuous jerk at all rest boundaries, small inspectable formulas, and identical browser/controller evaluation. The tradeoff is longer travel than a time-optimal S-curve; even at the same velocity ceiling, some moves are slower than the old quintic. Higher speed ceilings recover throughput while explicit acceleration and jerk limits constrain the ramps.

At the normalized UI setting of 100%, arm velocity is capped at 2.5 rad/s (ten times the original 0.25 rad/s ceiling); acceleration and jerk remain capped at 0.5 rad/s² and 2 rad/s³. The gripper remains capped at 10 mm/s, 20 mm/s², and 80 mm/s³. The underlying saved speed factor remains compatible with old projects, so the old 1000% setting is displayed as 100%. Gentle and Extra gentle multiply acceleration and jerk limits by 0.5 and 0.25. Default jerk values are initial engineering settings, not a measured optimum for this robot. The 300% benchmark below records an older ceiling and is historical software data, not a physical speed validation.

MIT position and analytic velocity references remain matched. Control stays at the commissioned 50 Hz with existing gains. A continuous mathematical reference is still sampled and sent over a non-real-time desktop/CAN pipeline; these changes do not make the physical output continuously differentiable or guarantee vibration-free motion.

## Software results

The reproducible default sweep rotates J1 from −0.55 to +0.55 rad at the nominal Ready pose, using the real CAD collision model. It issues no CAN commands. Full results, including all seven derivative limits and peaks, are in [motion-benchmark.json](motion-benchmark.json).

| Speed setting | Duration | Peak arm velocity | Peak acceleration | Peak jerk |
| --- | ---: | ---: | ---: | ---: |
| 25% | 38.500 s | 0.0625 rad/s | 0.0056 rad/s² | 0.0010 rad/s³ |
| 50% | 19.250 s | 0.1250 rad/s | 0.0223 rad/s² | 0.0081 rad/s³ |
| 100% | 9.625 s | 0.2500 rad/s | 0.0892 rad/s² | 0.0648 rad/s³ |
| 150% | 6.417 s | 0.3750 rad/s | 0.2007 rad/s² | 0.2186 rad/s³ |
| 200% | 4.812 s | 0.5000 rad/s | 0.3568 rad/s² | 0.5181 rad/s³ |
| 300% | 4.066 s | 0.5919 rad/s | 0.5000 rad/s² | 0.8594 rad/s³ |

The 300% example is acceleration-limited. Its 2.37× speedup compares two settings of the new profile. The old quintic at 100% would take 8.250 s on this same direct edge; the new 300% setting is 2.03× faster than that baseline. These comparisons are reference travel times, not measured robot settling times.

Tests independently differentiate polynomial coefficients and solve extrema, exercise random edges across the expanded speed factors and multiple ramp settings, test stops/reversals/gripper transitions, retain old quintic playback, compare Python and JavaScript samples, and exercise velocity commands above the previous ceiling with fake motors. Existing collision and execution-interlock tests remain in place.

## Attended measurement procedure

1. Restart the local server, reload the page, and replan. Use a familiar unloaded path with generous clearance, starting from freshly read live positions. Review the exact path before every run. The offline benchmark pose is not an instruction to reposition the real robot automatically.
2. Use the same path, payload, gains, and ramp setting for 10%, 20%, 30%, then 40%, 50%, 75%, and 100% trials on the normalized display. Progress only when the preceding run tracks and settles acceptably. Do not interpret the slider as proof that the arm reaches its ceiling.
3. Let the final hold settle for at least one second, then use Stop with the arm supported as needed. Export the trace before the next run. Stop immediately for oscillation, unexpected motion, or contact; do not increase following-error tolerances to get a faster run through.
4. Compare measured/desired velocity, position error per joint, command intervals (nominal 20 ms), skipped ticks, and feedback ages. Feedback is asynchronous and errors use the previous command without delay compensation. Use age/timing fields when interpreting lag. The trace is capped at 32,000 rows and records the gain ramp, motion, and first second of settling; motion is not evicted by a long hold. Export after stopping so JSON serialization cannot disturb control.
5. If the faster run rings, compare Gentle and Extra gentle on that same path. Assess endpoint settling separately from travel time. For high-frequency vibration, use a suitable accelerometer or external measurement; differentiated, quantized 50 Hz encoder data is not a reliable jerk estimate.

Further improvements should follow the measurements: diagnose scheduling jitter before raising update rate; characterize resonances before input shaping; identify gravity/load torque before adding feedforward; and collision-check any future corner blends. Neither arbitrary gain changes nor bypassing tracking/collision interlocks establishes clean motion.
