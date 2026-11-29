#!/usr/bin/env python3
"""Offline rigid-body calculations for a pose or an exported Studio trajectory."""
import argparse
import json
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from rebot_planner.model import HOME, vector
from rebot_planner.physics import ArmPhysics, PhysicsParameters
from rebot_planner.planning import sample_plan_derivatives


def require_gripper_inertials(tool):
    if tool != "gripper":
        raise ValueError("Wingman inertials are not measured; the gripper physics model cannot analyze this tool")


def calculate(arm, q, velocity, acceleration):
    q = vector(q)
    mass, bias = arm.dynamics(q, velocity)
    acceleration = np.asarray(acceleration, dtype=float)
    if acceleration.shape != (7,) or not np.isfinite(acceleration).all():
        raise ValueError("Finite seven-coordinate acceleration required")
    effort = mass @ acceleration + bias
    position, rotation = arm.tcp()
    return {
        "q": q.tolist(), "velocity": list(velocity), "acceleration": list(acceleration),
        "tcp_m": position.tolist(), "tcp_rotation": rotation.tolist(),
        "mass_matrix": mass.tolist(), "bias_effort": bias.tolist(),
        "inverse_dynamics_effort": effort.tolist(),
    }


def trajectory_summary(arm, plan, interval):
    require_gripper_inertials(plan.get("tool", "gripper"))
    duration = float(plan["duration"])
    if not np.isfinite(duration) or not 0 < duration <= 600:
        raise ValueError("Trajectory duration must be between 0 and 600 seconds")
    if not np.isfinite(interval) or not .005 <= interval <= 1:
        raise ValueError("Sample interval must be between 0.005 and 1 second")
    if not plan.get("pieces"):
        raise ValueError("Export a new trajectory with polynomial motion pieces")
    times = np.unique(np.r_[np.linspace(0, duration, int(np.ceil(duration / interval)) + 1),
                            [p["end"] for p in plan["pieces"]]])
    peaks = np.zeros((4, 7))
    for t in times:
        q, v, a, jerk = sample_plan_derivatives(plan, t)
        vector(q)
        effort = arm.inverse(q, v, a)
        peaks = np.maximum(peaks, np.abs([v, a, jerk, effort]))
    return {"duration_s": duration, "samples": len(times), "max_interval_s": interval,
            "sampled_peak_velocity": peaks[0].tolist(),
            "sampled_peak_acceleration": peaks[1].tolist(),
            "sampled_peak_jerk": peaks[2].tolist(),
            "sampled_peak_effort": peaks[3].tolist()}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group()
    source.add_argument("--q", type=float, nargs=7, help="J1–J6 radians, J7 finger travel in meters")
    source.add_argument("--project", type=Path, help="Use the editor pose in an exported project")
    source.add_argument("--trajectory", type=Path, help="Sample an exported trajectory's derivatives and effort")
    parser.add_argument("--tool", choices=["gripper", "wingman"], default="gripper")
    parser.add_argument("--velocity", type=float, nargs=7, default=[0.] * 7)
    parser.add_argument("--acceleration", type=float, nargs=7, default=[0.] * 7)
    parser.add_argument("--payload-kg", type=float, default=0.)
    parser.add_argument("--payload-com", type=float, nargs=3, default=[0., 0., 0.], help="Meters in tool frame")
    parser.add_argument("--interval", type=float, default=.02, help="Trajectory sampling interval in seconds")
    parser.add_argument("--output", type=Path, help="Write JSON; otherwise print it")
    args = parser.parse_args()
    try:
        document = json.loads((args.project or args.trajectory).read_text()) if args.project or args.trajectory else {}
        require_gripper_inertials(document.get("tool", args.tool))
        parameters = PhysicsParameters(payload_kg=args.payload_kg, payload_com_m=tuple(args.payload_com))
        arm = ArmPhysics(parameters)
        if args.trajectory:
            result = trajectory_summary(arm, document, args.interval)
        else:
            q = document["q"] if args.project else args.q or HOME
            result = calculate(arm, q, args.velocity, args.acceleration)
        report = {
            "physical_execution": False,
            "units": "J1–J6 rad and N·m; J7 equal finger travel m and combined finger force N; time s",
            "model": arm.identity,
            "limitations": "Nominal rigid-body model; friction, flex, backlash, servo tracking and contact are not predicted. Sampled peaks are estimates, not certified maxima.",
            **result,
        }
        text = json.dumps(report, indent=2, allow_nan=False) + "\n"
        if args.output:
            args.output.parent.mkdir(parents=True, exist_ok=True)
            args.output.write_text(text)
        else:
            print(text, end="")
    except (ValueError, KeyError, TypeError, OSError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
