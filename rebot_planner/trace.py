"""Bounded in-memory diagnostics; no file I/O in the motor loop."""

from collections import deque
import threading
import numpy as np


class MotionTrace:
    def __init__(self, plan, control_hz, capacity=32000):
        self.lock = threading.Lock()
        self.rows = deque(maxlen=capacity)
        self.total = 0
        self.metadata = {
            "plan_id": plan.get("id"), "speed": plan.get("speed"),
            "ramp": plan.get("ramp", 1), "duration": plan["duration"],
            "interpolation": plan.get("interpolation", "legacy"),
            "control_hz": control_hz, "limits": plan.get("limits"),
            "units": "J1–J6 rad, J7 m, time s; derivatives per second",
            "feedback_note": "Asynchronous feedback; ages retained. Errors compare feedback to the previous command, without delay compensation.",
        }

    def append(self, row):
        # Preserve the gain ramp, move, and first second of settling. A long
        # final hold must not evict the motion that the operator wants to inspect.
        if row["wall_time"] > self.metadata["duration"] + 2:
            return
        with self.lock:
            self.rows.append(row)
            self.total += 1

    def snapshot(self):
        with self.lock:
            rows = list(self.rows)
            dropped = self.total - len(rows)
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
