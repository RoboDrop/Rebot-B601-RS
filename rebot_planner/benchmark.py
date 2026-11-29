"""Offline speed sweep. Never constructs a Hardware object or sends CAN traffic.

./scripts/python.sh -m rebot_planner.benchmark --output .runtime/analysis/speed-sweep.json
Optional --project accepts an exported Motion Studio project (editor start).
"""

import argparse
import json
from pathlib import Path
import numpy as np

from .model import HOME, RobotModel
from .motion import motion_limits
from .planning import plan_sequence, sample_plan_derivatives


def sweep(payload, speeds=(0.25, 0.5, 1, 1.5, 2, 3, 4, 5, 6, 8, 10), ramp=1):
    model = RobotModel(payload.get("obstacles", []), tool=payload.get("tool", "gripper"))
    results = []
    for speed in speeds:
        limits = motion_limits(speed, ramp)
        plan = plan_sequence({**payload, "speed": speed, "ramp": ramp}, model)
        sampled_peaks = np.zeros((3, 7))
        max_boundary_jump = np.zeros(3)
        for piece in plan["pieces"]:
            # Include off-frame samples; the planner already checks its timed
            # and spatial collision samples against the actual CAD model.
            times = np.linspace(piece["start"], piece["end"], 1001)
            for t in times:
                state = sample_plan_derivatives(plan, t)
                sampled_peaks = np.maximum(sampled_peaks, np.abs(state[1:]))
            t = piece["end"]
            before = np.array(sample_plan_derivatives(plan, t - 1e-8)[1:])
            after = np.array(sample_plan_derivatives(plan, t + 1e-8)[1:])
            max_boundary_jump = np.maximum(max_boundary_jump, np.max(np.abs(after - before), axis=1))
        analytic = np.array([plan["peaks"][name] for name in ("velocity", "acceleration", "jerk")])
        if np.any(analytic > np.array(limits) + 1e-10) or np.any(sampled_peaks > analytic + 1e-10):
            raise AssertionError("Trajectory derivative limit exceeded")
        if np.any(max_boundary_jump > 1e-5):
            raise AssertionError("Trajectory derivative discontinuity")
        results.append({
            "speed": speed, "ramp": ramp, "duration": plan["duration"],
            "checked_frames": len(plan["frames"]), "pieces": len(plan["pieces"]),
            "peaks": plan["peaks"], "limits": plan["limits"],
            "sampled_peaks": sampled_peaks.tolist(),
            "boundary_difference_at_10ns": max_boundary_jump.tolist(),
            "limiting": sorted({p["limiting"] for p in plan["pieces"] if "limiting" in p}),
        })
    return {"kind": "offline_reference_validation", "physical_motion_tested": False,
            "description": "CAD-checked speed sweep; analytic and sampled velocity/acceleration/jerk limits and stop continuity. Does not model servo tracking, payload, or vibration.",
            "tool": payload.get("tool", "gripper"), "start": payload["start"], "steps": payload["steps"],
            "obstacles": payload.get("obstacles", []), "results": results}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--project", type=Path)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--speeds", type=float, nargs="+", default=[0.25, 0.5, 1, 1.5, 2, 3, 4, 5, 6, 8, 10])
    parser.add_argument("--ramp", type=float, default=1)
    args = parser.parse_args()
    if args.project:
        project = json.loads(args.project.read_text())
        payload = {"tool": project.get("tool", "gripper"), "start": project["q"], "steps": project["steps"],
                   "obstacles": project.get("obstacles", [])}
    else:
        a, b = list(HOME), list(HOME)
        a[0], b[0] = -0.55, 0.55
        payload = {"start": a, "steps": [{"kind": "move", "q": b}]}
    report = sweep(payload, args.speeds, args.ramp)
    print("Offline reference validation — no robot commands")
    print("Speed   Duration    Arm peak velocity / acceleration / jerk    Limited by")
    for result in report["results"]:
        peaks = [max(result["peaks"][name][:6]) for name in ("velocity", "acceleration", "jerk")]
        print(f"{result['speed']:5.2f}×  {result['duration']:8.3f}s   "
              f"{peaks[0]:.4f} rad/s  {peaks[1]:.4f} rad/s²  {peaks[2]:.4f} rad/s³  "
              + ", ".join(result["limiting"]))
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    main()
