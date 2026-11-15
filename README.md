# Rebot Motion Studio

Local motion planning, 3D preview, and supervised execution for the Rebot B601-RS.

## Run

On this configured Mac, double-click `start-motion-studio.command` or run:

```sh
./start-motion-studio.command
```

The launcher opens the existing server or starts one with the local hardware profile. Open [Motion Studio](http://127.0.0.1:8776). Starting the server does not connect CAN or enable motors.

For a fresh checkout, install Python 3.11, Node 22.12+ and uv, then:

```sh
uv sync --locked
npm ci
./start.sh
```

This starts simulation mode. Dependencies are pinned in `uv.lock` and `package-lock.json`. For development, run `npm start` for the API and `npm run dev` for the UI at port 5178.

## Connect this Rebot

`config/hardware.rebot.json` preserves this robot's commissioned profile, including adapter identity, gains, joint mapping, and its measured gripper offset. `config/hardware.local.json` is the active, ignored local copy. To restore it on a checkout used with **this same robot and adapter**:

```sh
cp config/hardware.rebot.json config/hardware.local.json
./start-motion-studio.command
```

For different hardware, start from `config/hardware.example.json`, identify the dedicated adapter, and verify calibration and the profile before enabling execution. Do not reuse another robot's calibration. The driver rejects missing, moved, or ambiguous adapters. Configuration is read at server startup.

To launch explicitly:

```sh
./start.sh --hardware config/hardware.local.json --allow-physical-execution
```

In **Hardware**, connect and read positions. Connection and planning do not enable motors. Preview a newly generated plan, then double-click **Execute on Rebot** to start. A single click does not execute. Keep the executing page open. **Stop & disable torque** ends a hold; **Disconnect & release adapter** also releases USB ownership. Do not run a second CAN controller or MotorBridge gateway at the same time.

| Connection | Value |
| --- | --- |
| Adapter | Dedicated UTC-T01 / XCAN-USB |
| USB identity | VID `0x0c72`, PID `0x000c`, location `0x01100000` |
| Transport | MotorBridge 0.6.0, native PCAN/PCBUSB, 1 Mbps |
| Channel | macOS `can0` = `PCAN_USBBUS1` |
| Motor IDs / host | 1–7 / `0xFD` |
| Motor models | J1–J3 RS06; J4–J7 RS00 |
| Control | MIT mode, 50 Hz, one-second gain ramp |
| CAN watchdog | 300 ms (`0x7028` = 6000 ticks), verified before enable |

`scripts/python.sh` extracts the bundled macOS PCBUSB 0.13 distribution to `.runtime/pcbusb` and sets the library path for that Python process. No Conda environment, system installation, or host networking changes are needed. Set `REBOT_PCBUSB_DIR` to use an existing compatible library directory instead. The same wrapper is used by both launch paths.

Arm mapping is `model = motor_radians * model_sign + model_offset`. J7 also multiplies by `gripper_m_per_rad`. Its nominal scale is 0–4.71 motor radians to 0–50 mm **per finger**, not jaw opening. This robot's measured closed-position offset is `+0.1594189703464508` rad; motor zero and arm offsets were preserved.

## Plan and execute

1. Adjust the six joints and finger travel, then save named poses.
2. Add poses to a sequence, with waits or gripper actions as needed. Each move stores a pose snapshot.
3. Add workcell boxes in **Scene**; interface dimensions use millimeters.
4. Choose speed and **Plan sequence**. Connected planning reads a fresh live start; otherwise the editor pose is the simulation start. Editing a target never changes the live start.
5. Play, pause, and scrub the virtual trajectory before executing.

Projects autosave in browser local storage. Export a project to back up the library, sequence, and scene; import it to restore them. Earlier user project exports are retained in `projects/`. Reloaded or edited projects require replanning. The example sequence is for simulation. Position IK finds a collision-free XYZ endpoint with unconstrained orientation; plan a sequence to check the path.

Execution requires the launch flag, verified profile, a double-click on Execute, a server-retained plan, and a live start within 0.035 rad / 1 mm of the plan. The driver checks feedback freshness, faults, run state, temperature, tracking error, and loop timing. Exact CAD checks run in a separate process with a 250 ms deadline. A client-specific heartbeat lease must stay alive every two seconds.

On completion, the robot **holds the final pose** while heartbeats continue. Stop, Escape, shutdown, faults, or loss of browser contact abort execution and attempt to disable all motors. Disabling torque can let an unsupported arm or payload fall; arrange support and a physical cutoff. This desktop controller is not safety-rated. There is no automatic return-to-zero, gravity feedforward, or force-controlled gripping. The app never writes encoder zero or stores motor parameters.

Execution failures retain a `last_fault` snapshot in `/api/status`, including the checked pose, feedback, last command, plan ID, and trajectory time. Use that snapshot to diagnose transient faults; it lasts until the next execution or server restart.

## Model and limits

The official Seeed RS URDF and meshes are in `public/robot`, with their source revision and CERN-OHL-W-2.0 license. Tesseract/Bullet checks self-collision, the floor, and enabled boxes. Connected parts are excluded; nonadjacent arm links and opposing fingers remain checked.

Collision assets enclose individual CAD shells for link2, link5, and the fingers. Five small concave patches retain exact triangles to avoid filling folded-arm recesses. Most collision pairs use a 2 mm margin; link2/link5 and opposing fingers use zero additional margin while still rejecting intersections. Start collisions must be resolved before planning. Measured or saved poses are never automatically exempted or moved.

Planning tries direct joint interpolation, then deterministic bidirectional RRT-Connect with shortcutting and revalidation. Arm motion holds the gripper fixed; any target finger change follows the arm move. Explicit gripper actions do not move the arm to avoid obstacles.

Edges are checked at no more than 0.025 rad per joint / 0.5 mm finger travel. Seventh-order trajectories are checked at at least 50 Hz with additional spatial samples. Execution and preview evaluate the same polynomial directly between samples. Velocity, acceleration, and jerk are continuous and zero at every stop, including detour corners, reversals, and waits. All joints share one progress function, preserving the collision-checked straight edges without overshoot or corner cutting.

**Motion speed** is shown on a normalized 0.5–100% scale: 100% now equals ten times the original 0.25 rad/s velocity ceiling, or 2.5 rad/s (143°/s). Existing saved speed values retain their meaning; for example, the old 1000% is now displayed as 100%. The gripper stays capped at 0.01 m/s. Acceleration is capped at 0.5 rad/s² / 0.02 m/s², and jerk at 2 rad/s³ / 0.08 m/s³. Below the original 100% speed factor (now 10% on the normalized display), speed scales all three ceilings; above it, only the arm velocity ceiling increases. **Motion ramps** offers Standard, Gentle (50% acceleration/jerk), and Extra gentle (25%). Short moves may remain acceleration- or jerk-limited; exported trajectories include the actual planned peaks. These are application limits for commissioning, not validated payload ratings. A higher speed setting is a ceiling, not an exact duration multiplier.

The MIT driver sends position and the matching analytic velocity, with zero velocity during the gain ramp, waits, and final hold. Velocity uses the calibrated joint signs and gripper scale, without position offsets. Sending zero velocity throughout a move makes the motor's damping oppose the desired motion; matching the reference velocity removes that contribution to tracking lag. This follows the motion-control diagrams in the [RS06 manual](https://files.seeedstudio.com/products/RobStride/Product%20Literature/RS06/RS06User%20Manual251112.pdf) and [RS00 manual](https://files.seeedstudio.com/products/RobStride/Product%20Literature/RS00/RS00User%20Manual251112.pdf). Missed 50 Hz command deadlines are skipped instead of being replayed in a burst; the 150 ms overrun cutoff still applies.

The smoothing change has software validation only; improvement on this robot has not been measured. Gains, control rate, and calibration remain at the commissioned values. Restart the Motion Studio server and replan to use it; opening the launcher while an old server is running only opens that existing server. Older quintic plans remain readable; legacy frame-only plans retain position-only behavior. Existing projects keep their speed setting and default to Standard ramps.

**Hardware → Export last motion trace** saves the gain ramp, trajectory, and first second of final settling. It includes commanded/measured position and velocity, feedback ages, command spacing, send time, skipped deadlines, and per-joint tracking-error summaries. The bounded trace survives Stop/fault/disconnect until the next accepted execution or server restart; export before starting the next run. Feedback is asynchronous: tracking error compares feedback with the preceding command and is not delay-compensated. It is not a physical vibration or jerk measurement. Export after stopping to avoid adding large JSON serialization work during control.

Run an offline CAD-checked speed sweep without connecting hardware:

```sh
./scripts/python.sh -m rebot_planner.benchmark --output docs/motion-benchmark.json
# Or use an exported project, from its saved editor pose:
./scripts/python.sh -m rebot_planner.benchmark --project /path/to/rebot-project.json --ramp 0.5
```

See [motion research and test procedure](docs/motion-smoothing.md) and the [recorded software sweep](docs/motion-benchmark.json). Smoother commanded derivatives cannot establish low vibration, good tracking, or safe payload behavior without attended measurements on the robot.

These discrete checks do not guarantee continuous clearance. Model errors, payloads, cables, unmodeled fixtures, thin obstacles, and tracking error can invalidate a plan. Internal units are radians, meters, and seconds; TCP XYZ refers to the URDF `gripper_end` origin.

## Recorded commissioning

`docs/hardware/` preserves the 2026-11-14 commissioning summary, original parameter backup, verified parameter baseline, subsequent profile audit, and closed-gripper measurement. All seven motors responded. A small unloaded J6 out-and-back trial measured a 0.03218 rad excursion and approximately 0.000035 rad return error; Stop disabled all seven motors. This historical trial does not validate full-workspace motion, payload operation, or measured jaw travel. Manufacturer gains remain a baseline.

## Validate and maintain

```sh
npm test
npm run build
```

Tests cover the real collision model, planning, bounds, timing, analytic derivatives through jerk, multi-speed limits, Python/browser trajectory agreement, gripper velocity conversion, high-speed commands with fake motors, trace summaries, command scheduling, IK, project validation, and hardware interlocks. They send no CAN traffic.

- `web/src/`: interface, project data, and 3D viewer.
- `rebot_planner/`: model, planner, HTTP server, and CAN driver.
- `scripts/fetch_model.py`: fetch the recorded official robot assets.
- `scripts/build_collision_parts.py`: reproduce collision parts and verify hull containment.
- `third_party/pcbusb-0.13.tar.gz`: complete original macOS CAN distribution, including its license and notices. SHA-256: `e06e5d650868b11ecb4c27f03749e61ab43825580c644ec593dd3e7ac7be0dd5`.

Installed dependencies (`.venv/`, `node_modules/`), the running build (`dist/`), and active runtime files are local and ignored by Git. Old setup experiments, duplicate source checkouts, debug captures, and the obsolete gateway launcher have been removed.

Sources: [Seeed RS model](https://github.com/Seeed-Projects/reBot-DevArm/tree/51694a3718585f33d3880cdfb6f19cea2501acc8/Rebot_Arm_description/RS), [RS controller profile](https://github.com/Seeed-Projects/reBotArm_control_py/blob/main/config/rebotarm_rs.yaml), [MotorBridge Studio mappings](https://github.com/motorbridge/motorbridge-studio), [PCBUSB library](https://github.com/mac-can/PCBUSB-Library/releases).
