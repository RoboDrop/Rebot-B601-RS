#!/usr/bin/env python3
"""Offline rigid-body calculations for a pose or an exported Studio trajectory."""
import argparse
import json
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from rebot_planner.model import HOME, vector, configure_limits
from rebot_planner.physics import ArmPhysics, PhysicsParameters
from rebot_planner.planning import sample_plan_derivatives


def calculate(arm, q, velocity, acceleration):
    q = vector(q)
    mass, bias = arm.dynamics(q, velocity)
    acceleration = np.asarray(acceleration, dtype=float)
    if acceleration.shape != (7,) or not np.isfinite(acceleration).all():
        raise ValueError("Finite seven-coordinate acceleration required")
    effort = arm.inverse(q, velocity, acceleration)
    position, rotation = arm.tcp()
    return {
        "q": q.tolist(), "velocity": list(velocity), "acceleration": list(acceleration),
        "tcp_m": position.tolist(), "tcp_rotation": rotation.tolist(),
        "mass_matrix": mass.tolist(), "bias_effort": bias.tolist(),
        "inverse_dynamics_effort": effort.tolist(),
    }


def trajectory_summary(arm, plan, interval):
    if plan.get('tool', 'gripper') != arm.tool:
        raise ValueError('Wingman inertials require a matching Wingman physics model')
    from rebot_planner.tool_loads import identity, tool_scene, plan_tool_scene
    if identity(tool_scene(plan.get('tool_scene'), arm.tool)) != identity(arm.tool_scene):
        raise ValueError('Trajectory and physics attachment models differ')
    duration = float(plan["duration"])
    if not np.isfinite(duration) or not 0 < duration <= 600:
        raise ValueError("Trajectory duration must be between 0 and 600 seconds")
    if not np.isfinite(interval) or not .005 <= interval <= 1:
        raise ValueError("Sample interval must be between 0.005 and 1 second")
    if not plan.get("pieces"):
        raise ValueError("Export a new trajectory with polynomial motion pieces")
    from rebot_planner.docking import capacity, CHANGE_MAX_N
    dock = [(i, move) for i, move in enumerate(plan.get('force_moves', [])) if move.get('dock')]
    availability = {}
    times = np.unique(np.r_[np.linspace(0, duration, int(np.ceil(duration / interval)) + 1),
                            [p["end"] for p in plan["pieces"]],
                            [max(0., np.nextafter(c['start'], -np.inf)) for c in plan.get('tool_changes', [])],
                            [max(0., np.nextafter(c['load_transfer']['start'], -np.inf))
                             for c in plan.get('tool_changes', []) if 'load_transfer' in c],
                            [t for _, m in dock for t in m['times']]])
    peaks = np.zeros((4, 7))
    envelope = (arm.tool_scene or {}).get('effort_envelope')
    static_peak = np.zeros(6)
    models = {identity(arm.tool_scene): arm}
    for change in plan.get('tool_changes', []):
        selected = tool_scene(change['tool_scene'], arm.tool)
        key = identity(selected)
        if key not in models:
            models[key] = ArmPhysics(arm.parameters, tool=arm.tool, tool_scene=selected)
    for t in times:
        q, v, a, jerk = sample_plan_derivatives(plan, t)
        vector(q)
        carried = plan_tool_scene(plan, t)
        supported = plan_tool_scene(plan, t, support=True)
        # Bound the overlap with both gravity extremes. The dynamic term for
        # availability excludes static gravity, which the planner already modeled.
        for scene in (carried, supported) if carried is not supported else (carried,):
            arm = models[identity(scene)]
            envelope = (carried or {}).get('effort_envelope')
            effort = arm.inverse(q, v, a)
            if arm.tool == 'wingman':
                gravity = arm.inverse(q, np.zeros(7), np.zeros(7))[:6]
                static_peak = np.maximum(static_peak, abs(gravity))
                if envelope and np.any(abs(gravity) > envelope['limit_nm']):
                    raise ValueError('Static gravity exceeds the declared effort envelope; slowing cannot make this route feasible')
                if envelope and np.any(abs(effort[:6]) > envelope['limit_nm']):
                    raise ValueError('Dynamic effort exceeds the declared envelope; reduce motion speed/ramps and replan')
            peaks = np.maximum(peaks, np.abs([v, a, jerk, effort]))
            if scene is not supported:
                continue
            for i, m in dock:
                if not m['start'] <= t <= m['end']:
                    continue
                k = min(len(m['times'])-2, max(0, int(np.searchsorted(m['times'], t))-1))
                w = (t - m['times'][k]) / (m['times'][k+1] - m['times'][k])
                def interpolate(key):
                    return (1-w)*np.asarray(m[key][k]) + w*np.asarray(m[key][k+1])
                base = interpolate('support_nm') + (effort[:6] - gravity)
                limits = np.asarray(m['limits_nm'])
                if np.any(np.abs(base) > limits):
                    raise ValueError('Dock line motion exceeds the joint effort envelope')
                force, joint = capacity(limits, base, interpolate('unit'))
                limiter = f'J{joint+1}'
                if m['flange_map'] and force > CHANGE_MAX_N:
                    force, limiter = CHANGE_MAX_N, 'flange'
                if str(i) not in availability or force < availability[str(i)]['available_n']:
                    availability[str(i)] = dict(available_n=force, limiter=limiter, position_m=float(interpolate('progress_m')))
    return {"duration_s": duration, "dock_availability": availability, "samples": len(times), "max_interval_s": interval,
            'effort_envelope': envelope, 'sampled_peak_gravity_nm': static_peak.tolist() if arm.tool == 'wingman' else None,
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
    parser.add_argument('--stdin-trajectory', action='store_true', help='Read a trajectory JSON from stdin; offline only')
    parser.add_argument("--velocity", type=float, nargs=7, default=[0.] * 7)
    parser.add_argument("--acceleration", type=float, nargs=7, default=[0.] * 7)
    parser.add_argument("--payload-kg", type=float, default=0.)
    parser.add_argument("--payload-com", type=float, nargs=3, default=[0., 0., 0.], help="Meters in tool frame")
    parser.add_argument("--interval", type=float, default=.02, help="Trajectory sampling interval in seconds")
    parser.add_argument("--output", type=Path, help="Write JSON; otherwise print it")
    args = parser.parse_args()
    try:
        document = json.load(sys.stdin) if args.stdin_trajectory else (json.loads((args.project or args.trajectory).read_text()) if args.project or args.trajectory else {})
        configure_limits(document.get('joint_limits'))
        parameters = PhysicsParameters(payload_kg=args.payload_kg, payload_com_m=tuple(args.payload_com))
        arm = ArmPhysics(parameters, tool=document.get('tool', args.tool), tool_scene=document.get('tool_scene'))
        if args.trajectory or args.stdin_trajectory:
            result = trajectory_summary(arm, document, args.interval)
        else:
            q = document["q"] if args.project else args.q or ([*HOME[:6], 0.] if arm.tool == 'wingman' else HOME)
            result = calculate(arm, q, args.velocity, args.acceleration)
        report = {
            "physical_execution": False,
            "units": ("J1–J6 rad and N·m; legacy J7 slot zero; time s" if arm.tool == 'wingman' else
                      "J1–J6 rad and N·m; J7 equal finger travel m and combined finger force N; time s"),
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
