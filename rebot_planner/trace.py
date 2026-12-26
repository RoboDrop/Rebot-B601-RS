"""Bounded in-memory diagnostics; no file I/O in the motor loop."""

from copy import deepcopy
import threading
import math
from time import monotonic, thread_time
import numpy as np
from .model import PROFILE
from .docking import SEAT_PUSH_S
from .tool_loads import DOCK_SETTLE_TIMEOUT_S


# Fixed numeric storage keeps JSON/pickle work and retained Python object graphs
# out of the control loop. Sequence IDs use int64, never floating point.
_VECTOR_FIELDS = ("desired_position", "desired_velocity", "actual_position", "actual_velocity",
    "raw_position", "temperatures_c", "tracking_error", "feedback_age", "torque_nm",
    "feedback_received_time", "feedback_timestamp_uncertainty", "gravity_nm", "force_nm",
    "guard_baseline_nm")
_SCALAR_FIELDS = ("wall_time", "trajectory_time", "sample_time", "command_time", "command_interval",
    "command_latency", "send_duration", "deadline_lateness", "cycle_elapsed_s", "process_cpu_s",
    "guard_force_n", "guard_ratio", "live_progress")
_DOCK_FIELDS = ("dock_cross_m", "dock_tilt_rad", "dock_available_n", "dock_integral_n",
    "dock_transverse_n", "dock_transverse_integral_n", "dock_advance",
    "dock_spin_rad", "dock_requested_n", "dock_delivered_n", "dock_push_n", "dock_alignment", "dock_limiter")
_STAGES = ("loop_start", "feedback_done", "collision_done", "state_done", "sample_done",
           "commands_ready", "sends_done", "cycle_done", "trace_done")
_PHASES = ("ramp", "alignment", "motion", "settling", "teaching", "support_hold", "teaching_transition")
_FIELDS = {**{k: (float, (7,)) for k in _VECTOR_FIELDS},
           **{k: (float, ()) for k in _SCALAR_FIELDS},
           **{k: (np.int64, (7,)) for k in ("feedback_sequence", "motor_states", "fault_codes")},
           "skipped_ticks": (np.int64, ()), "tool_index": (np.int64, ()), "control_overrun": (bool, ()),
           "motor_commands": (float, (7, 5)), "motor_send_times": (float, (7, 2)),
           "control_stages": (float, (len(_STAGES), 2)), "phase": (np.int8, ())}


class MotionTrace:
    def __init__(self, plan, control_hz, capacity=None):
        self.lock = threading.Lock()
        if plan.get('jog'):
            plan = {**plan, 'duration': 300.}
        # Five-minute plan + <=15 s worst permitted startup alignment + settling.
        # Retain extra diagnostics during powered pauses; never extends motion.
        self.support_trace_seconds = 60 if plan.get('gravity_compensation') else 0
        self.dock_wait_seconds = ((len(plan.get('tool_changes', [])) +
                                  sum('dock' in m for m in plan.get('force_moves', []))) * DOCK_SETTLE_TIMEOUT_S
                                  + SEAT_PUSH_S * sum(bool((m.get('dock') or {}).get('seat_force_n')) for m in plan.get('force_moves', [])))
        self.capacity = capacity or math.ceil((min(plan["duration"], 300) + 20 + self.support_trace_seconds + self.dock_wait_seconds) * control_hz) + 1
        self.motor_count = 6 if plan.get("tool", "gripper") == "wingman" else 7
        model_fields = {"desired_position", "desired_velocity", "actual_position", "actual_velocity", "tracking_error"}
        fields = {key: (dtype, ((self.motor_count, *shape[1:]) if shape and shape[0] == 7 and key not in model_fields else shape))
                  for key, (dtype, shape) in _FIELDS.items()}
        if plan.get('dock_protocol'):
            fields.update({key: (float, ()) for key in _DOCK_FIELDS})
            fields['support_index'] = (np.int64, ())
        self.columns = {key: np.empty((self.capacity, *shape), dtype=dtype)
                        for key, (dtype, shape) in fields.items()}
        self.present = {key: np.zeros(self.capacity, dtype=bool) for key in fields}
        self.nulls = {key: np.zeros((self.capacity, *shape), dtype=bool)
                      for key, (dtype, shape) in fields.items()}
        self.total = 0
        self.legacy_ramp_seconds = 0.
        self.metadata = {
            "schema": 2, "tool": plan.get("tool", "gripper"), "motor_count": self.motor_count,
            "storage_note": "Bounded preallocated numeric columns; row reconstruction and serialization only on export. No retained per-tick Python container graph; automatic garbage collection remains enabled.",
            "joint_profile": deepcopy(PROFILE),
            "plan_id": plan.get("id"), "speed": plan.get("speed"),
            "ramp": plan.get("ramp", 1), "duration": plan["duration"],
            "interpolation": plan.get("interpolation", "legacy"),
            "collision_checking": plan.get('collision_checking', True),
            "collision_scope": "self" if plan.get("collision_checking", True) else "none",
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
                                               "speed", "ramp", "limits", "tool", "tool_offset", "obstacles", "tool_scene", "tool_context", "tool_identity", "tool_generation", "tool_changes", "end_tool_context",
                                               "blending", "dock_protocol") if key in plan},
        }

    def append(self, row, *, timing_origin=None, clock=None):
        # Preserve startup alignment, move, and five seconds of settling. A long
        # final hold must not evict the motion that the operator wants to inspect.
        # Older controllers record a one-second initial gain ramp; held
        # continuations have no ramp. Explicit alignment metadata takes priority.
        if row.get("phase") == "ramp":
            self.legacy_ramp_seconds = 1.
        startup = self.metadata.get("startup_alignment", {}).get("duration", self.legacy_ramp_seconds)
        dock_wait = sum(wait['wait_seconds'] for wait in self.metadata.get('dock_waits', []))
        if row["wall_time"] > self.metadata["duration"] + startup + dock_wait + self.metadata["settling_seconds"] + self.support_trace_seconds:
            return
        if row.keys() - self.columns.keys():
            raise ValueError("Unknown motion trace fields")
        with self.lock:
            index = self.total % self.capacity
            for key, column in self.columns.items():
                self.present[key][index] = key in row
                self.nulls[key][index] = False
                if key not in row:
                    continue
                value = row[key]
                if key == "phase":
                    column[index] = _PHASES.index(value)
                elif key == "control_stages":
                    column[index] = np.nan
                    for name, wall, cpu in value:
                        column[index, _STAGES.index(name)] = wall, cpu
                elif value is None:
                    self.nulls[key][index] = True
                    column[index] = 0
                elif key in ("feedback_sequence", "torque_nm"):
                    self.nulls[key][index] = [v is None for v in value]
                    column[index] = [0 if v is None else v for v in value]
                else:
                    column[index] = value
            self.total += 1
            if timing_origin is not None and row.get("control_stages"):
                self.columns["control_stages"][index, -1] = (clock or monotonic)() - timing_origin, thread_time()

    def snapshot(self):
        # Copy the bounded columns under lock; reconstruct/serialize after release.
        with self.lock:
            count = min(self.total, self.capacity)
            indices = np.arange(self.total - count, self.total) % self.capacity
            columns = {key: value[indices].copy() for key, value in self.columns.items()}
            present = {key: value[indices].copy() for key, value in self.present.items()}
            nulls = {key: value[indices].copy() for key, value in self.nulls.items()}
            dropped = self.total - count
        rows = []
        for i in range(count):
            row = {}
            for key, column in columns.items():
                if not present[key][i]:
                    continue
                value = column[i]
                if key == "phase":
                    value = _PHASES[value]
                elif key == "control_stages":
                    value = [(name, float(wall), float(cpu)) for name, (wall, cpu)
                             in zip(_STAGES, value) if np.isfinite(wall)]
                elif key in ("feedback_sequence", "torque_nm"):
                    cast = int if key == "feedback_sequence" else float
                    value = [None if missing else cast(v) for v, missing in zip(value, nulls[key][i])]
                elif key in ("motor_commands", "motor_send_times"):
                    value = [tuple(v) for v in value.tolist()]
                elif np.all(nulls[key][i]):
                    value = None
                else:
                    value = value.tolist()
                row[key] = value
            rows.append(row)
        motion = [r for r in rows if r["phase"] == "motion"]
        summary = {"samples": len(rows), "motion_samples": len(motion),
                   "dropped_samples": dropped}
        overruns = self.metadata.get('control_overruns', {})
        # A late wake cancels before another motion sample exists. Do not hide
        # that outage behind the normal-sample command interval statistics.
        interruption_age = max([overruns.get('max_command_age_s', 0.)] +
            [age for key in ('first', 'last')
             for age in overruns.get(key, {}).get('command_age_s', []) if age is not None])
        summary.update(control_overruns=overruns.get('count', 0),
                       max_interruption_command_age_ms=interruption_age * 1000)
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
