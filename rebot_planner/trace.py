"""Bounded in-memory diagnostics; no file I/O in the motor loop."""

from collections import deque
from copy import deepcopy
import pickle
import threading
from time import monotonic, thread_time
import numpy as np
from .model import PROFILE


class MotionTrace:
    def __init__(self, plan, control_hz, capacity=32000):
        self.lock = threading.Lock()
        self.rows = deque(maxlen=capacity)
        self.total = 0
        self.legacy_ramp_seconds = 0.
        self.metadata = {
            "schema": 2,
            "storage_note": "Bounded trusted in-memory binary rows; decoded only for export. Avoids retaining nested GC-tracked containers in the control loop. Automatic garbage collection remains enabled.",
            "joint_profile": deepcopy(PROFILE),
            "plan_id": plan.get("id"), "speed": plan.get("speed"),
            "ramp": plan.get("ramp", 1), "duration": plan["duration"],
            "interpolation": plan.get("interpolation", "legacy"),
            "control_hz": control_hz, "limits": plan.get("limits"),
            "settling_seconds": 5.0,
            "units": "J1–J6 rad, J7 m, time s; derivatives per second",
            "feedback_note": "Asynchronous feedback; ages retained. Errors compare feedback to the previous command, without delay compensation.",
            "timing_note": "Motor send times bracket host API calls, not CAN wire arrival. Feedback timestamps estimate host cache receipt, not encoder capture.",
            "control_stages_note": "Optional stage tuples: name, monotonic seconds from trace start, control-thread CPU seconds. Wall-minus-CPU includes scheduling, GIL and I/O waits; it does not uniquely identify one cause.",
            "command_note": "motor_commands are actual send_mit inputs: motor rad, rad/s, Kp, Kd, N m. Native f32/packet encoding is reconstructed offline, not observed on wire.",
            # Execution owns an immutable copy; retain only enough to reproduce
            # the sampler and identify phases. Do not copy all preview frames
            # or serialize/hash anything in the continuation's motor loop.
            "plan": {key: plan[key] for key in ("id", "start", "duration", "interpolation", "pieces", "segments",
                                               "speed", "ramp", "limits", "tool_offset", "obstacles") if key in plan},
        }

    def append(self, row, *, timing_origin=None, clock=None):
        # Preserve startup alignment, move, and five seconds of settling. A long
        # final hold must not evict the motion that the operator wants to inspect.
        # Older controllers record a one-second initial gain ramp; held
        # continuations have no ramp. Explicit alignment metadata takes priority.
        if row.get("phase") == "ramp":
            self.legacy_ramp_seconds = 1.
        startup = self.metadata.get("startup_alignment", {}).get("duration", self.legacy_ramp_seconds)
        if row["wall_time"] > self.metadata["duration"] + startup + self.metadata["settling_seconds"]:
            return
        # The payload comes only from our own control worker. Never load
        # external pickle data. Keeping bytes instead of nested live lists
        # prevents diagnostic retention from driving long cyclic-GC scans.
        # This small atomic-value dict is itself untracked by cyclic GC.
        stored = {"payload": pickle.dumps(row, protocol=5)}
        with self.lock:
            self.rows.append(stored)
            self.total += 1
            if timing_origin is not None and row.get("control_stages"):
                stored["trace_done_wall"] = (clock or monotonic)() - timing_origin
                stored["trace_done_cpu"] = thread_time()

    def snapshot(self):
        with self.lock:
            packed = list(self.rows)
            dropped = self.total - len(packed)
        rows = []
        for stored in packed:
            row = pickle.loads(stored["payload"])
            if "trace_done_wall" in stored:
                row["control_stages"].append(("trace_done", stored["trace_done_wall"], stored["trace_done_cpu"]))
            rows.append(row)
        motion = [r for r in rows if r["phase"] == "motion"]
        summary = {"samples": len(rows), "motion_samples": len(motion),
                   "dropped_samples": dropped}
        if motion:
            errors = np.array([r["tracking_error"] for r in motion])
            intervals = [r["command_interval"] for r in motion if r["command_interval"] is not None]
            summary.update({
                "rms_tracking_error": np.sqrt(np.mean(errors**2, axis=0)).tolist(),
                "max_tracking_error": np.max(np.abs(errors), axis=0).tolist(),
                "max_command_interval_ms": max(intervals, default=0) * 1000,
                "p99_command_interval_ms": float(np.percentile(intervals, 99)) * 1000 if intervals else 0,
                "skipped_ticks": sum(r["skipped_ticks"] for r in motion),
                "max_feedback_age_ms": max(max(r["feedback_age"]) for r in motion) * 1000,
            })
        return {**self.metadata, "summary": summary, "samples": rows}
