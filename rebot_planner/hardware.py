"""Explicitly enabled MotorBridge driver. Never opens CAN on import/startup.

All bus operations belong to one worker. STOP sets an event without waiting
for a UI request, planner lock, or CAN I/O lock. No network configuration.
"""

import fcntl
import hashlib
import importlib.metadata
from copy import deepcopy
from collections import deque
import json
import math
import plistlib
import secrets
import socket
import subprocess
import sys
import threading
import time
from time import thread_time

import numpy as np

from .collision_monitor import CollisionMonitor
from .command_limits import motor_position_window
from .model import LOWER, ROOT, UPPER, bounded, vector
from .motion import MAX_VELOCITY
from .planning import plan_start_alignment, sample_plan_state
from .trace import MotionTrace
from .joint_recording import JointRecording


TORQUE_FEEDBACK_NOTE = "Reported motor output torque estimate in N·m. Jaw force is unmeasured."
# Existing running-controller cutoff, also used when authorizing a continuation.
# Initial motor enable has a separate, tighter start-pose check below.
TRACKING_TOLERANCE = np.array([0.18] * 6 + [0.004])
HOLD_TARGET_TOLERANCE = np.array([0.015] * 6 + [0.0005])
HOLD_SLOPE_LIMIT = np.array([0.01] * 6 + [0.0005])
HOLD_RANGE_LIMIT = np.array([0.003] * 6 + [0.0003])


class _HoldPositionWindow:
    """Confirm rest from unique encoder reports, independent of noisy firmware velocity."""

    def __init__(self):
        self.samples = [deque(maxlen=64) for _ in range(7)]
        self.sequences = [None] * 7

    def update(self, sequences, ages, positions, sampled_at):
        slopes, ranges, spans, counts = [], [], [], []
        for joint, history in enumerate(self.samples):
            sequence = sequences[joint]
            captured = sampled_at - ages[joint]
            if type(sequence) is not int or sequence < 0:
                history.clear()
                self.sequences[joint] = None
                return {"settled": False, "reason": f"J{joint+1} lacks sequenced position feedback"}
            previous = self.sequences[joint]
            if previous is not None and sequence < previous:
                history.clear()
            if previous != sequence:
                if history and captured <= history[-1][0]:
                    history.clear()
                history.append((captured, positions[joint]))
                self.sequences[joint] = sequence
            while history and sampled_at - history[0][0] > .35:
                history.popleft()
            if (len(history) < 6 or sampled_at - history[-1][0] > .1
                    or history[-1][0] - history[0][0] < .2):
                # Continue collecting every joint, even before a full window exists.
                slopes.append(None)
                ranges.append(None)
                spans.append(history[-1][0] - history[0][0] if history else 0)
                counts.append(len(history))
                continue
            timestamps, values = np.asarray(history).T
            times = timestamps - timestamps.mean()
            slopes.append(float(np.dot(times, values - values.mean()) / np.dot(times, times)))
            ranges.append(float(np.ptp(values)))
            spans.append(float(timestamps[-1] - timestamps[0]))
            counts.append(len(history))
        complete = all(value is not None for value in slopes)
        settled = bool(complete and np.all(np.abs(slopes) <= HOLD_SLOPE_LIMIT)
                       and np.all(np.asarray(ranges) <= HOLD_RANGE_LIMIT))
        return {"settled": settled, "reason": ("stable encoder window" if settled else
                "encoder motion exceeds hold limit" if complete else "collecting fresh encoder window"),
                "slope_rad_m_s": slopes, "range_rad_m": ranges,
                "span_s": spans, "unique_reports": counts}


def next_control_tick(tick, finished, period):
    """Skip expired deadlines instead of sending catch-up command bursts."""
    if finished - tick > 0.15:
        raise RuntimeError("Control loop overrun")
    return tick + max(1, math.floor((finished - tick) / period) + 1) * period


def wait_control_deadline(abort, deadline, clock=None):
    """Cancellable deadline wait, without busy spinning or catch-up sends.

    macOS coalesces a single ~20 ms Condition wait by several milliseconds.
    Short final waits reduce that avoidable slack; this is still a 50 Hz command
    loop and is not a hard real-time guarantee. Abort wakes every wait directly.
    """
    clock = clock or time.monotonic
    while not abort.is_set():
        remaining = deadline - clock()
        if remaining <= 0:
            return
        abort.wait(remaining - .006 if remaining > .007 else min(.001, remaining))


class Hardware:
    def __init__(
        self, config_path=None, allow_execution=False, controller_factory=None
    ):
        self.config = json.loads(config_path.read_text()) if config_path else None
        self.control_hz = (self.config or {}).get("control_hz", 50)
        self.config_path = config_path
        self.allow_execution = allow_execution
        self.factory = controller_factory
        self.controller = None
        self.motors = []
        self.abort = threading.Event()
        self.lock = threading.RLock()
        self.worker = None
        self.last_heartbeat = 0.0
        self.lease = None
        self.phase = "disconnected"
        self.error = ""
        self.pose_warning = ""
        self.last_fault = None
        self.actual = None
        self.raw = None
        self.measured = None
        self.temperatures = []
        self.elapsed = 0.0
        self.feedback_ages = []
        self.feedback_sample_at = None
        self.feedback_received_at = []
        self.feedback_timestamp_uncertainty = []
        self.torque_nm = []
        self.feedback_sequence = []
        self.motor_states = []
        self.parameters = []
        self.actual_velocity = None
        self.trace = None
        self.survey = None
        self.record_stop = threading.Event()
        self.recording_active = False
        self.recording_warning = ""
        self.survey_directory = ROOT / ".runtime" / "joint-surveys"
        self.bus_lock = None
        self.transition_lock = threading.Lock()
        self.pending_plan = None
        self.active_plan_id = None
        self.hold_generation = 0
        self.hold_target = None
        self.hold_position_check = {"settled": False, "reason": "no hold window"}
        self.run_deadline = None
        self.deadline_expired = False
        self.active_obstacles = []
        self.continuation_error = ""
        self.trace_archive = deque(maxlen=8)
        # File reads and hashes belong to construction, never to the motor loop.
        self.software = {
            "source_sha256": {name: hashlib.sha256((ROOT / "rebot_planner" / name).read_bytes()).hexdigest()
                              for name in ("hardware.py", "server.py", "collision_monitor.py", "planning_worker.py", "joint_recording.py", "planning.py", "motion.py", "cartesian_motion.py", "trace.py", "command_limits.py", "model.py")},
            "joint_profile_sha256": hashlib.sha256((ROOT / "public/robot/joint_profile.json").read_bytes()).hexdigest(),
            "motorbridge_version": importlib.metadata.version("motorbridge"),
            "hardware_config_sha256": hashlib.sha256(config_path.read_bytes()).hexdigest() if config_path else None,
        }
        if self.config:
            c = self.config
            for key in ("model_sign", "model_offset", "kp", "kd"):
                values = c.get(key)
                if (
                    not isinstance(values, list)
                    or len(values) != 7
                    or not all(
                        isinstance(n, (int, float)) and math.isfinite(n) for n in values
                    )
                ):
                    raise ValueError(f"Hardware {key} needs seven finite values")
            if any(x not in (-1, 1) for x in c["model_sign"]):
                raise ValueError("model_sign values must be -1 or 1")
            for x in c["kp"]:
                bounded(x, 0, 200, "KP")
            for x in c["kd"]:
                bounded(x, 0, 10, "KD")
            bounded(c.get("gripper_m_per_rad"), 0.0001, 0.05, "Gripper meters/radian")
            bounded(self.control_hz, 20, 100, "Control frequency")
            bounded(c.get("watchdog_ms"), 100, 500, "CAN watchdog")
            bounded(c.get("max_temperature_c"), 20, 80, "Temperature cutoff")

    def status(self):
        sample_elapsed = (time.monotonic() - self.feedback_sample_at
                          if self.feedback_sample_at is not None else None)
        current_ages = ([age + sample_elapsed for age in self.feedback_ages]
                        if sample_elapsed is not None else [])
        feedback_valid = bool(len(current_ages) == 7 and max(current_ages) <= 0.3)
        return {
            "configured": bool(self.config),
            "software": self.software,
            "control_hz": self.control_hz,
            "configured_control_hz": (self.config or {}).get("control_hz", 50),
            "loaded_profile": {key: deepcopy(self.config.get(key)) for key in
                ("kp", "kd", "model_sign", "model_offset", "gripper_m_per_rad",
                 "channel", "host_id", "adapter_usb", "watchdog_ms", "max_temperature_c")} if self.config else None,
            "allowed": self.allow_execution,
            "calibrated": bool(
                self.config
                and self.config.get("calibration_verified") is True
                and self.config.get("profile_verified") is True
            ),
            "phase": self.phase,
            "error": self.error,
            "pose_warning": self.pose_warning,
            "last_fault": self.last_fault,
            "actual": self.actual,
            "raw": self.raw,
            "measured": self.measured,
            "temperatures": self.temperatures,
            "elapsed": self.elapsed,
            "feedback_ages_ms": [round(x * 1000, 1) for x in current_ages],
            "feedback_valid": feedback_valid,
            "torque_nm": self.torque_nm if feedback_valid else [],
            "feedback_sequence": self.feedback_sequence if feedback_valid else [],
            "torque_feedback_note": TORQUE_FEEDBACK_NOTE,
            "motor_states": self.motor_states if feedback_valid else [],
            "parameters": self.parameters,
            "actual_velocity": self.actual_velocity,
            "trace_available": self.trace is not None,
            "survey": self.survey.summary() if self.survey else None,
            "recording_warning": self.recording_warning,
            "adapter": self.config.get("adapter_label") if self.config else None,
            "profile": self.config.get("profile_name") if self.config else None,
            "plan_id": self.active_plan_id,
            "hold_generation": self.hold_generation,
            "hold_target": self.hold_target,
            "hold_settled": bool(self.phase == "holding" and feedback_valid
                                 and self.hold_position_check.get("settled")),
            "hold_position_check": self.hold_position_check,
            "continuation_pending": self.pending_plan is not None,
            "deadline_expired": self.deadline_expired,
            "continuation_error": self.continuation_error,
            "run_seconds_remaining": (max(0, self.run_deadline - time.monotonic())
                                      if self.run_deadline is not None else None),
        }

    def to_model(self, raw, check_limits=True):
        raw = np.asarray(raw, dtype=float)
        if raw.shape != (7,) or not np.all(np.isfinite(raw)):
            raise ValueError("Motor feedback must contain seven finite positions")
        q = raw * self.config["model_sign"] + self.config["model_offset"]
        q[6] *= self.config["gripper_m_per_rad"]
        if not check_limits:
            return q
        # Feedback noise allowance around the operator-confirmed recorded endpoints.
        # Command limits remain the exact measured profile bounds.
        tolerance = np.array([0.002, 0.003, 0.002, 0.002, 0.002, 0.002, 0.00005])
        outside = np.flatnonzero((q < LOWER - tolerance) | (q > UPPER + tolerance))
        if len(outside):
            details = []
            for i in outside:
                if i == 6:
                    details.append(
                        f"Gripper J7 maps to {q[i] * 1000:.3f} mm finger travel "
                        f"(motor {raw[i]:.5f} rad); expected 0–50 mm. "
                        "Check the gripper closed-position reference"
                    )
                else:
                    details.append(
                        f"J{i + 1} is {q[i]:.5f} rad "
                        f"({math.degrees(q[i]):.2f}°); expected "
                        f"{LOWER[i]:.5f}–{UPPER[i]:.5f} rad"
                    )
            raise ValueError("Live pose outside model limits: " + "; ".join(details))
        return vector(np.clip(q, LOWER, UPPER))

    def to_motor(self, q):
        q = vector(q).copy()
        q[6] /= self.config["gripper_m_per_rad"]
        return (q - self.config["model_offset"]) * self.config["model_sign"]

    def to_motor_velocity(self, velocity):
        velocity = np.asarray(velocity, dtype=float)
        if velocity.shape != (7,) or not np.all(np.isfinite(velocity)):
            raise ValueError("Command velocity must contain seven finite values")
        if np.any(np.abs(velocity) > MAX_VELOCITY + 1e-9):
            raise ValueError("Command velocity exceeds motion limits")
        raw = velocity.copy()
        raw[6] /= self.config["gripper_m_per_rad"]
        # Offsets calibrate position only; signs and units also apply to speed.
        return raw * self.config["model_sign"]

    def position_commands(self, target, velocity, ramp=1.0):
        """Convert a checked model target into seven MIT position commands."""
        raw, speed = self.to_motor_command_position(target), self.to_motor_velocity(velocity)
        return [(float(raw[i]), float(speed[i]),
                 self.config["kp"][i] * ramp,
                 self.config["kd"][i], 0.)
                for i in range(7)]

    def to_motor_command_position(self, target):
        raw = self.to_motor(target)
        low, high = motor_position_window(tuple(self.config['model_sign']),
            tuple(self.config['model_offset']), self.config['gripper_m_per_rad'], tuple(LOWER), tuple(UPPER))
        return np.clip(raw, low, high)

    def motion_trace(self):
        trace = self.trace
        previous = list(self.trace_archive)
        return ({**trace.snapshot(), "previous_traces": [item.snapshot() for item in previous]}
                if trace else {"samples": [], "summary": {"samples": 0}})

    def _claim_adapter(self):
        identity = self.config.get("adapter_usb")
        if sys.platform == "darwin":
            if not identity or self.config["channel"] != "can0":
                raise ValueError(
                    "Configure the dedicated USB adapter identity for macOS can0"
                )
            tree = plistlib.loads(
                subprocess.check_output(["ioreg", "-a", "-p", "IOUSB", "-l"], timeout=5)
            )
            devices = []

            def walk(nodes):
                if isinstance(nodes, dict):
                    nodes = [nodes]
                for node in nodes:
                    if (
                        node.get("idVendor") == identity["vendor_id"]
                        and node.get("idProduct") == identity["product_id"]
                    ):
                        devices.append(node)
                    walk(node.get("IORegistryEntryChildren", []))

            walk(tree)
            if (
                len(devices) != 1
                or devices[0].get("locationID") != identity["location_id"]
            ):
                raise ValueError(
                    "The dedicated Rebot USB CAN adapter is missing, moved, or ambiguous"
                )
            if devices[0].get("UsbExclusiveOwner"):
                raise ValueError(
                    "Rebot adapter is owned by " + devices[0]["UsbExclusiveOwner"]
                )
        runtime = ROOT / ".runtime"
        runtime.mkdir(exist_ok=True)
        self.bus_lock = (runtime / "can.lock").open("w")
        try:
            fcntl.flock(self.bus_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            self.bus_lock.close()
            self.bus_lock = None
            raise ValueError(
                "Another Motion Studio process owns the CAN adapter"
            ) from None

    def set_control_rate(self, hz):
        """Apply to the next worker only; never write motor or profile settings."""
        if type(hz) not in (int, float) or hz not in (50, 100):
            raise ValueError("Command update rate must be 50 or 100 Hz")
        with self.lock:
            if (self.phase != "ready" or not self.controller or self.recording_active
                    or (self.worker and self.worker.is_alive())):
                raise ValueError("Connect with torque disabled and no active execution before changing command rate")
            self._feedback(check_limits=False)
            if any(self.motor_states) or not self.status()["feedback_valid"]:
                raise ValueError("Fresh feedback must confirm all seven motors disabled")
            self.control_hz = int(hz)
            return self.status()

    def connect(self):
        with self.lock:
            if self.phase not in ("disconnected", "ready", "fault"):
                raise ValueError("Controller is busy")
            if not self.config:
                raise ValueError(
                    "Start with --hardware config/hardware.local.json to connect the dedicated CAN adapter"
                )
            if self.controller:
                return self.read()
            # MotorBridge Studio and this driver must never command the same bus.
            if not self.factory:
                with socket.socket() as probe:
                    probe.settimeout(0.1)
                    if probe.connect_ex(("127.0.0.1", 9002)) == 0:
                        raise ValueError(
                            "MotorBridge gateway is running on port 9002. Stop it before giving this app exclusive CAN access."
                        )
            try:
                if self.factory:
                    self.controller = self.factory(self.config["channel"])
                else:
                    from motorbridge import Controller

                    self._claim_adapter()
                    self.controller = Controller(self.config["channel"])
                self.motors = [
                    self.controller.add_robstride_motor(
                        i, self.config["host_id"], "rs-06" if i <= 3 else "rs-00"
                    )
                    for i in range(1, 8)
                ]
                self.phase = "ready"
                self.error = ""
                return self.read()
            except Exception:
                self._close()
                raise

    def read(self):
        with self.lock:
            if self.worker and self.worker.is_alive():
                return self.status()
            if not self.controller:
                raise ValueError("Connect the CAN adapter first")
            raw = []
            parameters = []
            for i, motor in enumerate(self.motors):
                raw.append(float(motor.robstride_get_param_f32(0x7019, timeout_ms=500)))
                parameters.append(
                    {
                        "joint": i + 1,
                        "run_mode": motor.robstride_get_param_i8(
                            0x7005, timeout_ms=500
                        ),
                        "watchdog_ms": motor.robstride_get_param_u32(
                            0x7028, timeout_ms=500
                        )
                        / 20,
                    }
                )
            if not np.all(np.isfinite(raw)):
                raise ValueError("Non-finite motor feedback")
            # Active reporting defaults to off after a motor power cycle.
            # Type 24 enables telemetry only: no torque, mode, zero, or flash write.
            # Repeat on explicit reads so Connect also recovers a powered-cycled arm.
            for motor in self.motors:
                motor.robstride_set_active_report(True)
            self._wait_for_reports()
            self._feedback(check_limits=False)
            self.parameters = parameters
            self.phase = "ready"
            self.error = ""
            return self.status()

    def diagnostics(self):
        """Fixed, read-only type-17 survey through the existing CAN owner.

        Never probes undocumented addresses, changes a parameter, or enables
        reporting/motors. Unsupported firmware fields remain explicit errors.
        """
        with self.lock:
            if (self.phase != "ready" or not self.controller
                    or (self.worker and self.worker.is_alive())):
                raise ValueError("Diagnostics require connected, idle motors")
            self._feedback(check_limits=False)
            if any(s != 0 for s in self.motor_states):
                raise ValueError("Diagnostics require all motors disabled")
            fields = (
                (0x7005, "run_mode", "i8"), (0x700B, "limit_torque_nm", "f32"),
                (0x7010, "current_kp", "f32"), (0x7011, "current_ki", "f32"),
                (0x7014, "current_filter_gain", "f32"), (0x7018, "limit_current_a", "f32"),
                (0x701C, "bus_voltage_v", "f32"), (0x701E, "position_kp", "f32"),
                (0x701F, "speed_kp", "f32"), (0x7020, "speed_ki", "f32"),
                (0x7021, "speed_filter_gain", "f32"), (0x7026, "report_interval_code", "u16"),
                (0x7028, "watchdog_50us_ticks", "u32"), (0x7029, "zero_range_flag", "u8"),
                (0x702B, "position_offset_rad", "f32"),
                (0x702C, "cogging_compensation_enabled", "u8"),
                (0x702D, "precise_initialization_enabled", "u8"),
            )
            motors = []
            for i, motor in enumerate(self.motors):
                values = {}
                for address, name, kind in fields:
                    self._feedback(check_limits=False)
                    if any(s != 0 for s in self.motor_states):
                        raise ValueError("Motor state changed during diagnostics")
                    try:
                        value = getattr(motor, "robstride_get_param_" + kind)(address, timeout_ms=150)
                        if not math.isfinite(value):
                            raise ValueError("Non-finite parameter value")
                        values[name] = {"address": hex(address), "value": value}
                    except Exception as exc:
                        values[name] = {"address": hex(address), "unavailable": str(exc)}
                motors.append({"joint": i + 1, "model": "rs-06" if i < 3 else "rs-00", "parameters": values})
            self._feedback(check_limits=False)
            return {"read_only": True, "motors": motors, "status": self.status(),
                    "firmware_version": None,
                    "firmware_note": "Type 26 version query is not exposed by installed MotorBridge 0.6.0; no alternative controller opened.",
                    "calibration_note": "zero_range_flag is a power-on angle-range setting, not encoder calibration quality or completion."}

    def zero_joint3_reference(self, expected_raw):
        """Explicit maintenance only: mechanical zero, never encoder calibration.

        Persistently disarm execution before the write. A caller must reconcile
        the saved coordinate mapping and recorded stop before re-verification.
        """
        with self.lock:
            if (not self.allow_execution or not self.config_path or not self.controller
                    or self.phase not in ("ready", "fault")
                    or (self.worker and self.worker.is_alive())):
                raise ValueError("J3 zero requires an idle, connected maintenance session")
            expected_raw = bounded(expected_raw, -0.05, 0.05, "Expected folded J3 raw position")
            samples = []
            for _ in range(6):
                self._feedback(check_limits=False)
                if any(s != 0 for s in self.motor_states) or max(self.feedback_ages) > .1:
                    raise ValueError("J3 zero requires fresh all-motors-off feedback")
                samples.append(list(self.raw))
                time.sleep(.1)
            if (np.ptp(np.asarray(samples)[:, 2]) > .001
                    or abs(samples[-1][2] - expected_raw) > .001):
                raise ValueError("J3 moved or differs from the authorized zero reference")
            motor = self.motors[2]
            if motor.robstride_get_param_i8(0x7005, timeout_ms=150) != 0:
                raise ValueError("J3 must already be in disabled MIT mode")
            if motor.robstride_get_param_u8(0x7029, timeout_ms=150) != 1:
                raise ValueError("J3 zero would change the existing range flag; refusing")
            before = float(motor.robstride_get_param_f32(0x7019, timeout_ms=150))
            if abs(before - expected_raw) > .001:
                raise ValueError("J3 changed before zero command")
            backup = ROOT / ".runtime" / "joint3-zero" / str(time.time_ns())
            backup.mkdir(parents=True, exist_ok=False)
            receipt = {"joint": 3, "before_raw_rad": before, "samples_before": samples,
                       "config_before": deepcopy(self.config), "status_before": self.status(),
                       "operation": "MotorBridge set_zero_position: type 6, then existing zero_sta=1",
                       "authorization": "User removed J3 bumper pad and explicitly requested J3 zero and continuation",
                       "other_motor_writes": False, "firmware_or_magnetic_calibration": False}
            try:
                receipt["mechanical_offset_before"] = motor.robstride_get_param_f32(0x2005, timeout_ms=150)
            except Exception as exc:
                receipt["mechanical_offset_read_error"] = str(exc)
            (backup / "before.json").write_text(json.dumps(receipt, indent=2) + "\n")
            # A process restart must not permit old coordinates after a partly
            # successful zero write. Keep disarmed until explicit reconciliation.
            self.config["calibration_verified"] = False
            self.config_path.write_text(json.dumps(self.config, indent=2) + "\n")
            try:
                motor.set_zero_position()
                after = []
                for _ in range(10):
                    time.sleep(.1)
                    after.append(float(motor.robstride_get_param_f32(0x7019, timeout_ms=150)))
                    self._feedback(check_limits=False)
                    if any(s != 0 for s in self.motor_states):
                        raise RuntimeError("Unexpected enabled motor after J3 zero")
                if max(abs(x) for x in after[-5:]) > .002:
                    raise RuntimeError("J3 zero readback is not within 0.002 rad of zero")
                receipt.update(after_raw_rad=after, zero_verified=True,
                               coordinate_shift_rad=before-float(np.median(after[-5:])))
            except Exception as exc:
                receipt.update(zero_verified=False, error=str(exc))
                self.phase = "fault"
                self.error = "J3 reference change requires inspection: " + str(exc)
                raise
            finally:
                receipt["status_after"] = self.status()
                (backup / "receipt.json").write_text(json.dumps(receipt, indent=2) + "\n")
            self.phase = "ready"
            self.error = ""
            return {**receipt, "backup_directory": str(backup),
                    "execution_disarmed": True, "status_after": self.status()}

    def refresh(self):
        # Active-report CAN frames are received by MotorBridge's own RX thread.
        # Never block the control worker with UI telemetry requests.
        if not self.lock.acquire(blocking=False):
            return self.status()
        try:
            if self.controller and not (self.worker and self.worker.is_alive()):
                try:
                    self._feedback(check_limits=False)
                except Exception as exc:
                    self.actual = None
                    self.measured = None
                    self.actual_velocity = None
                    self.feedback_ages = []
                    self.feedback_sample_at = None
                    self.torque_nm = []
                    self.feedback_sequence = []
                    self.motor_states = []
                    self.temperatures = []
                    self.error = str(exc)
                    self.phase = "fault"
            return self.status()
        finally:
            self.lock.release()

    def heartbeat(self, lease=None):
        # A heartbeat already in flight can arrive just after Stop retires the
        # lease. Report the stopped state without renewing any deadline.
        if self.lease is None:
            return self.status()
        if not secrets.compare_digest(lease or "", self.lease):
            raise ValueError("Heartbeat belongs to a different execution session")
        self.last_heartbeat = time.monotonic()
        return self.status()

    def held_state(self, lease):
        """Read a healthy hold without competing with the worker for CAN I/O."""
        with self.transition_lock:
            if not self.lease or not secrets.compare_digest(lease or "", self.lease):
                raise ValueError("Held planning belongs to a different execution session")
            state = self.status()
            if (self.abort.is_set() or not self.worker or not self.worker.is_alive()
                    or not state["hold_settled"] or state["motor_states"] != [2] * 7
                    or state["pose_warning"] or state["error"]
                    or state["hold_target"] is None):
                raise ValueError("Wait for a healthy settled hold before continuing")
            if self.deadline_expired or (self.run_deadline is not None
                                         and time.monotonic() >= self.run_deadline):
                raise ValueError("Run deadline reached; robot is holding until explicitly stopped")
            if np.any(np.abs(np.asarray(state["measured"])
                             - np.asarray(state["hold_target"])) > TRACKING_TOLERANCE):
                raise ValueError("Tracking error exceeded 0.18 rad / 4 mm")
            if self.pending_plan is not None:
                raise ValueError("A continuation is already pending")
            return deepcopy(state)

    def continue_plan(self, plan, lease):
        """Queue a checked plan; only the existing CAN worker may apply it."""
        state = self.held_state(lease)
        if plan.get("simulation_only"):
            raise ValueError("Only ordinary physical plans can continue a hold")
        if (plan.get("start_source") != "held"
                or plan.get("hold_generation") != state["hold_generation"]):
            raise ValueError("Continuation was not planned from this held pose")
        if not np.array_equal(vector(plan["start"]), state["hold_target"]):
            raise ValueError("Continuation must preserve the held command at its start")
        if plan.get("obstacles", []) != self.active_obstacles:
            raise ValueError("Continuation must retain the active collision geometry")
        queued_plan = deepcopy(plan)
        with self.transition_lock:
            # Recheck the session after validation, without renewing its lease.
            if (self.abort.is_set() or self.phase != "holding" or self.lease != lease
                    or self.pending_plan is not None
                    or self.hold_generation != state["hold_generation"]):
                raise ValueError("Held execution changed; capture the held pose again")
            self.pending_plan = (queued_plan, lease)
            self.continuation_error = ""
            return self.status()

    def execute(self, plan, max_run_seconds=None):
        with self.lock:
            if max_run_seconds is not None:
                if (type(max_run_seconds) not in (int, float)
                        or not math.isfinite(max_run_seconds) or not 1 <= max_run_seconds <= 1800):
                    raise ValueError("Run deadline must be between 1 and 1800 seconds")
            if plan.get("simulation_only"):
                raise ValueError("Simulation-only plans cannot execute on physical hardware")
            if not self.allow_execution:
                raise ValueError(
                    "Physical execution is disabled; restart with --allow-physical-execution"
                )
            if not self.status()["calibrated"]:
                raise ValueError(
                    "Verify the Rebot calibration and manufacturer control profile first"
                )
            if not self.controller:
                raise ValueError("Connect the CAN adapter first")
            if self.worker and self.worker.is_alive():
                raise ValueError("A physical run is already active")
            # Clear a previous stop before any setup/model/preflight work. A Stop
            # arriving during that work must remain set through motor enable.
            self.abort.clear()
            self.read()
            # Communication is allowed at any measured pose; motion is not.
            self.to_model(self.raw)
            if self.abort.is_set():
                raise ValueError("Stopped during execution preflight")
            if any(state != 0 for state in self.motor_states):
                raise ValueError(
                    "Motors are already enabled outside this run. Stop them before executing."
                )
            tolerance = np.array([0.035] * 6 + [0.001])
            if np.any(np.abs(np.array(self.actual) - plan["start"]) > tolerance):
                raise ValueError(
                    "Live pose differs from plan start. Capture the live pose and replan."
                )
            self.lease = secrets.token_urlsafe(24)
            self.last_heartbeat = time.monotonic()
            self.error = ""
            self.last_fault = None
            self.elapsed = 0.0
            self.pending_plan = None
            self.active_plan_id = plan.get("id")
            self.hold_generation += 1
            self.hold_target = None
            self.hold_position_check = {"settled": False, "reason": "new execution"}
            self.run_deadline = (time.monotonic() + max_run_seconds
                                 if max_run_seconds is not None else None)
            self.deadline_expired = False
            self.active_obstacles = deepcopy(plan.get("obstacles", []))
            self.continuation_error = ""
            self.trace_archive.clear()
            self.trace = MotionTrace(plan, self.control_hz)
            self.trace.metadata["software"] = self.software
            self.trace.metadata["torque_feedback_note"] = TORQUE_FEEDBACK_NOTE
            self.trace.metadata["hardware"] = {
                key: self.config.get(key) for key in
                ("profile_name", "kp", "kd", "model_sign", "model_offset", "gripper_m_per_rad",
                 "channel", "host_id", "adapter_usb", "watchdog_ms", "max_temperature_c")
            }
            self.phase = "preparing"
            self.worker = threading.Thread(
                target=self._run, args=(plan,), daemon=True, name="rebot-execution"
            )
            self.worker.start()
            return {**self.status(), "lease": self.lease}

    def _check_abort(self):
        if self.abort.is_set():
            raise InterruptedError("Stopped by operator")
        if time.monotonic() - self.last_heartbeat > 2.0:
            raise InterruptedError("Browser heartbeat lost")

    def start_recording(self):
        with self.lock:
            if not self.controller:
                raise ValueError("Connect the CAN adapter first")
            if self.worker and self.worker.is_alive():
                raise ValueError("Stop the current run or recording first")
            # No execution permission/calibration/pose checks: this is a logger.
            # Do not call read(), enable(), disable(), ensure_mode(), or send_mit().
            self.survey = JointRecording(self.config, self.survey_directory)
            self.record_stop.clear()
            self.recording_active = True
            self.recording_warning = ""
            self.error = ""
            self.phase = "recording"
            self.worker = threading.Thread(target=self._record_positions, daemon=True,
                                           name="rebot-passive-recording")
            self.worker.start()
            return self.status()

    def stop_recording(self):
        self.record_stop.set()
        if self.recording_active and self.worker:
            self.worker.join(timeout=5)
            if self.worker.is_alive():
                raise ValueError("Recording is still finishing its disk write")
        return self.status()

    def mark_recording(self, joint, endpoint):
        if not self.recording_active or not self.survey:
            raise ValueError("Start recording before marking endpoints")
        self.survey.mark(joint, endpoint)
        return self.status()

    def survey_snapshot(self):
        if not self.survey:
            raise ValueError("No joint recording available in this session")
        return self.survey.summary()

    def _record_positions(self):
        began = time.monotonic()
        checkpoint = began
        try:
            while not self.record_stop.is_set():
                tick = time.monotonic()
                raw, measured, ages, fresh, states, faults, temperatures, errors = ([] for _ in range(8))
                for i, motor in enumerate(self.motors):
                    position = age = state = fault = temperature = None
                    error = ""
                    try:
                        snap = motor.get_state_snapshot()
                        feedback = motor.get_state()
                        if snap is not None and math.isfinite(snap.feedback_age_s):
                            age = float(snap.feedback_age_s)
                        if feedback is not None:
                            if math.isfinite(feedback.pos):
                                position = float(feedback.pos)
                            state, fault = int(feedback.status_code), int(feedback.fault_code)
                            if math.isfinite(feedback.t_mos) and math.isfinite(feedback.t_rotor):
                                temperature = max(float(feedback.t_mos), float(feedback.t_rotor))
                    except Exception as exc:
                        error = str(exc)
                    raw.append(position)
                    q = None if position is None else position * self.config['model_sign'][i] + self.config['model_offset'][i]
                    measured.append(q * self.config['gripper_m_per_rad'] if i == 6 and q is not None else q)
                    ages.append(age)
                    fresh.append(position is not None and age is not None and 0 <= age <= .3 and not error)
                    states.append(state)
                    faults.append(fault)
                    temperatures.append(temperature)
                    errors.append(error)
                self.survey.append({'raw_rad': raw, 'measured': measured, 'feedback_age_s': ages,
                                    'fresh': fresh, 'motor_states': states, 'motor_faults': faults,
                                    'temperatures_c': temperatures, 'read_errors': errors})
                self.recording_warning = "" if all(fresh) else "Telemetry gap recorded; waiting for fresh readings. Recording continues."
                # Partial samples remain in the file; don't feed nulls to the UI's 3D renderer.
                if all(fresh):
                    self.raw = raw
                    self.measured = self.actual = measured
                self.motor_states = states
                self.elapsed = tick - began
                if tick - checkpoint >= 1:
                    self.survey.checkpoint()
                    checkpoint = tick
                self.record_stop.wait(max(0, .02 - (time.monotonic() - tick)))
        except Exception as exc:
            self.error = f"Recording storage error: {exc}"
        finally:
            try:
                self.survey.finish(self.error or "Recording stopped")
            except Exception as exc:
                self.error = f"Recording save error: {exc}; captured JSONL rows remain on disk"
            self.recording_active = False
            self.phase = "fault" if self.error else "ready"
            # Deliberately NO motor enable/disable, torque, mode or watchdog writes.

    def _feedback(self, target=None, check_limits=True):
        raw = []
        raw_velocity = []
        temperatures = []
        torques = []
        sequences = []
        states = []
        received, uncertainty = [], []
        self.controller.poll_feedback_once()
        for i, motor in enumerate(self.motors):
            lookup_start = time.monotonic()
            snap = motor.get_state_snapshot()
            lookup_end = time.monotonic()
            if (
                snap is None
                or not math.isfinite(snap.feedback_age_s)
                or snap.feedback_age_s > 0.3
            ):
                raise RuntimeError(f"J{i + 1} feedback stale or missing")
            received.append((lookup_start + lookup_end) / 2 - snap.feedback_age_s)
            uncertainty.append((lookup_end - lookup_start) / 2)
            # motorbridge 0.6.0 get_state_snapshot() drops fault_code when
            # constructing Python MotorState. get_state() preserves the field.
            s = motor.get_state()
            if s is None:
                raise RuntimeError(f"J{i + 1} missing motor state")
            if not all(math.isfinite(v) for v in (s.pos, s.vel, s.t_mos, s.t_rotor)):
                raise RuntimeError(f"J{i + 1} non-finite telemetry")
            if s.fault_code:
                raise RuntimeError(f"J{i + 1} motor fault {s.fault_code}")
            if max(s.t_mos, s.t_rotor) >= self.config["max_temperature_c"]:
                raise RuntimeError(f"J{i + 1} temperature cutoff")
            # Pair torque with the same cached sample as its age and sequence.
            torque = getattr(getattr(snap, "state", None), "torq", getattr(s, "torq", None))
            sequence = getattr(snap, "feedback_sequence", None)
            if torque is not None and not math.isfinite(torque):
                raise RuntimeError(f"J{i + 1} non-finite motor torque telemetry")
            if sequence is not None and (type(sequence) is not int or sequence < 0):
                raise RuntimeError(f"J{i + 1} invalid feedback sequence")
            position = s.pos
            if sequence is not None:
                position = snap.state.pos
                if not math.isfinite(position):
                    raise RuntimeError(f"J{i + 1} non-finite snapshot position")
            raw.append(position)
            # Position, velocity, torque and sequence must describe one snapshot.
            sample_velocity = snap.state.vel if sequence is not None else s.vel
            if not math.isfinite(sample_velocity):
                raise RuntimeError(f"J{i + 1} non-finite snapshot velocity")
            raw_velocity.append(sample_velocity)
            temperatures.append(max(s.t_mos, s.t_rotor))
            torques.append(float(torque) if torque is not None else None)
            sequences.append(sequence)
            states.append(s.status_code)
        q = None
        self.pose_warning = ""
        if self.config.get("calibration_verified"):
            try:
                q = self.to_model(raw)
            except ValueError as exc:
                if check_limits:
                    raise
                q = self.to_model(raw, check_limits=False)
                self.pose_warning = str(exc)
        measured = self.to_model(raw, check_limits=False) if q is not None else None
        if target is not None and np.any(np.abs(measured - np.asarray(target))
                                         > TRACKING_TOLERANCE):
            raise RuntimeError("Tracking error exceeded 0.18 rad / 4 mm")
        self.raw = raw
        self.measured = measured.tolist() if measured is not None else None
        self.actual = q.tolist() if q is not None else None
        velocity = np.array(raw_velocity) * self.config["model_sign"]
        velocity[6] *= self.config["gripper_m_per_rad"]
        self.actual_velocity = velocity.tolist() if q is not None else None
        self.temperatures = temperatures
        self.feedback_sample_at = time.monotonic()
        self.feedback_received_at = received
        self.feedback_timestamp_uncertainty = uncertainty
        # Conservative age at ONE common instant for existing safety consumers.
        self.feedback_ages = [self.feedback_sample_at - at + error
                              for at, error in zip(received, uncertainty)]
        self.torque_nm = torques
        self.feedback_sequence = sequences
        self.motor_states = states
        return q

    def _wait_for_reports(self):
        # A just-registered motor may not have its first 10–25 ms broadcast yet.
        deadline = time.monotonic() + 0.2
        while time.monotonic() < deadline:
            snapshots = [m.get_state_snapshot() for m in self.motors]
            if all(
                s is not None and math.isfinite(s.feedback_age_s)
                and s.feedback_age_s <= 0.3 for s in snapshots
            ):
                return
            time.sleep(0.005)
        if all(m.get_state_snapshot() is not None for m in self.motors):
            return  # _feedback supplies the specific stale joint error.
        raise RuntimeError("Missing RobStride active-report telemetry")

    def _run(self, plan):
        from motorbridge import Mode

        monitor = None
        last_target = None
        hold_window = _HoldPositionWindow()
        tolerance = np.array([0.035] * 6 + [0.001])
        plan_start = np.asarray(plan["start"])
        try:
            monitor = CollisionMonitor(plan.get("obstacles", []), self._check_abort)
            # RobStride request_feedback() is a no-op. Explicit mechPos reads
            # prove all IDs respond; active-report timestamps prove live status.
            for motor in self.motors:
                self._check_abort()
                motor.robstride_get_param_f32(0x7019, timeout_ms=150)
            q = self._feedback()
            if np.any(np.abs(q - plan_start) > tolerance):
                raise RuntimeError(
                    "Arm moved during preflight; replan from the current pose"
                )
            self.parameters = []
            for i, motor in enumerate(self.motors):
                self._check_abort()
                motor.ensure_mode(Mode.MIT, 500)
                if motor.robstride_get_param_i8(0x7005, timeout_ms=150) != 0:
                    raise RuntimeError(f"J{i + 1} MIT mode verification failed")
                # RobStride 0x7028 uses 50 us ticks (20000 = 1 s).
                # motorbridge 0.6.0 set_can_timeout_ms writes ms unconverted
                # for RobStride. Use the typed parameter API and read back.
                ticks = int(self.config["watchdog_ms"] * 20)
                motor.robstride_write_param_u32(0x7028, ticks)
                value = motor.robstride_get_param_u32(0x7028, timeout_ms=150)
                if value != ticks:
                    raise RuntimeError(f"J{i + 1} CAN watchdog verification failed")
                self.parameters.append(
                    {"joint": i + 1, "run_mode": 0, "watchdog_ms": value / 20}
                )
            self._check_abort()
            # Mode setup can take time. Re-read before enabling any motor.
            for motor in self.motors:
                self._check_abort()
                motor.robstride_get_param_f32(0x7019, timeout_ms=150)
            q = self._feedback()
            if np.any(np.abs(q - plan_start) > tolerance):
                raise RuntimeError(
                    "Arm moved during mode setup; capture the live pose and replan"
                )
            monitor.initial(self.measured, self._check_abort)
            alignment = plan_start_alignment(q, plan)
            # Native geometry stays in the existing isolated worker. Check the
            # full short alignment before any motor is enabled, including both
            # bounded endpoints. Do not blend unchecked targets in the loop.
            for u in np.linspace(0, 1, 17):
                monitor.initial(q + (plan_start - q) * u, self._check_abort)
            self._feedback()
            if np.any(np.abs(np.array(self.actual) - q) > np.array([.001] * 6 + [.00005])):
                raise RuntimeError("Arm moved during startup checks; replan from the current pose")
            monitor.initial(self.measured, self._check_abort)
            self.trace.metadata["startup_alignment"] = alignment
            # Preload a hold at the checked live pose with the already verified
            # profile gains. A zero-Kp enable lets a gravity-loaded joint sag
            # before the old one-second gain ramp can support it.
            initial_commands = self.position_commands(q, np.zeros(7))
            for i, motor in enumerate(self.motors):
                self._check_abort()
                motor.send_mit(*initial_commands[i])
                self._check_abort()
                motor.enable()
            period = 1 / self.control_hz
            began = time.monotonic()
            trajectory_began = began + alignment["duration"]
            trace_began = began
            tick = began
            self.phase = "running"
            last_target = q
            last_command_at = None
            while True:
                self._check_abort()
                now = time.monotonic()
                stages = [("loop_start", now - trace_began, thread_time())]
                if now - tick > 0.15:
                    raise RuntimeError("Control loop overrun")
                self._feedback(last_target)
                stages.append(("feedback_done", time.monotonic() - trace_began, thread_time()))
                if now - began > 0.15 and any(s != 2 for s in self.motor_states):
                    raise RuntimeError("A motor left run mode unexpectedly")
                measured = np.array(self.measured)
                monitor.check(measured)
                stages.append(("collision_done", time.monotonic() - trace_began, thread_time()))
                hold_check = hold_window.update(self.feedback_sequence, self.feedback_ages,
                                                measured, self.feedback_sample_at)
                with self.transition_lock:
                    pending, self.pending_plan = self.pending_plan, None
                    if pending is not None:
                        candidate, owner = pending
                        if (self.abort.is_set() or owner != self.lease or self.phase != "holding"
                                or not self.status()["hold_settled"]
                                or not hold_check["settled"]
                                or candidate.get("hold_generation") != self.hold_generation
                                or not np.array_equal(candidate["start"], last_target)
                                or np.any(np.abs(measured - last_target)
                                          > TRACKING_TOLERANCE)
                                or candidate.get("obstacles", []) != self.active_obstacles
                                or self.deadline_expired or (self.run_deadline is not None
                                                            and now >= self.run_deadline)):
                            self.continuation_error = "Held pose or run changed before continuation; replan"
                        else:
                            previous = self.trace
                            self.trace_archive.append(previous)
                            self.trace = MotionTrace(candidate, self.control_hz)
                            for key in ("hardware", "torque_feedback_note", "software"):
                                self.trace.metadata[key] = previous.metadata[key]
                            plan = candidate
                            trajectory_began = trace_began = now
                            self.active_plan_id = plan.get("id")
                            self.hold_generation += 1
                            self.hold_target = None
                            hold_window = _HoldPositionWindow()
                            hold_check = {"settled": False, "reason": "new trajectory"}
                            self.phase = "running"
                # Only the initial run aligns the target. Holding gains stay at
                # the commissioned values throughout startup and continuations.
                elapsed = max(0.0, now - trajectory_began)
                stages.append(("state_done", time.monotonic() - trace_began, thread_time()))
                if self.run_deadline is not None and now >= self.run_deadline:
                    self.deadline_expired = True
                    target, velocity = last_target.copy(), np.zeros(7)
                elif now < trajectory_began:
                    target, velocity = sample_plan_state(alignment, now - began)
                else:
                    target, velocity = sample_plan_state(plan, min(elapsed, plan["duration"]))
                stages.append(("sample_done", time.monotonic() - trace_began, thread_time()))
                commands = self.position_commands(target, velocity)
                command_at = time.monotonic()
                stages.append(("commands_ready", command_at - trace_began, thread_time()))
                motor_sends = []
                for i, motor in enumerate(self.motors):
                    self._check_abort()
                    send_start = time.monotonic()
                    try:
                        motor.send_mit(*commands[i])
                    except Exception:
                        self.trace.metadata["failed_send"] = {
                            "joint": i + 1, "command": commands[i],
                            "start": send_start - trace_began, "end": time.monotonic() - trace_began,
                            "completed_sends": motor_sends, "commands": commands,
                        }
                        raise
                    motor_sends.append((send_start - trace_began, time.monotonic() - trace_began))
                sent_at = time.monotonic()
                stages.append(("sends_done", sent_at - trace_began, thread_time()))
                row = {
                    "control_stages": stages,
                    "wall_time": now - trace_began, "trajectory_time": min(elapsed, plan["duration"]),
                    "phase": ("alignment" if now < trajectory_began else "motion"
                              if elapsed < plan["duration"] and not self.deadline_expired else "settling"),
                    "desired_position": target.tolist(), "desired_velocity": velocity.tolist(),
                    "actual_position": measured.tolist(), "actual_velocity": list(self.actual_velocity),
                    "raw_position": list(self.raw),
                    "temperatures_c": list(self.temperatures),
                    "motor_states": list(self.motor_states),
                    # _feedback rejects any nonzero fault before commanding.
                    "fault_codes": [0] * 7,
                    "tracking_error": (measured - last_target).tolist(),
                    "feedback_age": list(self.feedback_ages),
                    "torque_nm": list(self.torque_nm),
                    "feedback_sequence": list(self.feedback_sequence),
                    "feedback_received_time": [at - trace_began for at in self.feedback_received_at],
                    "feedback_timestamp_uncertainty": list(self.feedback_timestamp_uncertainty),
                    "sample_time": now - trace_began,
                    "command_time": command_at - trace_began,
                    "motor_commands": commands,
                    "motor_send_times": motor_sends,
                    "command_interval": command_at - last_command_at if last_command_at is not None else None,
                    "command_latency": command_at - now,
                    "send_duration": sent_at - command_at,
                    "deadline_lateness": max(0, now - tick),
                }
                last_command_at = command_at
                last_target = target
                self.elapsed = min(elapsed, plan["duration"])
                with self.transition_lock:
                    if elapsed >= plan["duration"] or self.deadline_expired:
                        self.phase = "holding"
                        self.hold_target = target.tolist()
                        if np.any(np.abs(measured - target) > TRACKING_TOLERANCE):
                            hold_check = {**hold_check, "settled": False, "reason": "tracking error exceeds existing motion limit"}
                        hold_check = {**hold_check, "target_error_rad_m": (measured-target).tolist(),
                                      "target_reached": bool(np.all(np.abs(measured-target) <= HOLD_TARGET_TOLERANCE))}
                        self.hold_position_check = hold_check
                    else:
                        self.hold_position_check = {"settled": False, "reason": "trajectory active"}
                finished_at = time.monotonic()
                stages.append(("cycle_done", finished_at - trace_began, thread_time()))
                try:
                    next_tick = next_control_tick(tick, finished_at, period)
                except RuntimeError:
                    row.update(control_overrun=True, cycle_elapsed_s=finished_at - tick, skipped_ticks=0)
                    # Also keep the fault sample when the normal trace window
                    # has ended during a long final hold.
                    self.trace.metadata["overrun_sample"] = row
                    self.trace.append(row)
                    raise
                row["skipped_ticks"] = max(0, round((next_tick - tick) / period) - 1)
                self.trace.append(row, timing_origin=trace_began, clock=time.monotonic)
                tick = next_tick
                wait_control_deadline(self.abort, tick)
        except InterruptedError as exc:
            self.error = str(exc) if str(exc) != "Stopped by operator" else ""
        except Exception as exc:
            self.error = str(exc)
            # Idle refreshes continue after torque is disabled and can change
            # actual/raw. Preserve what failed, including the asynchronous
            # monitor's exact checked pose, instead of diagnosing a settled pose.
            self.last_fault = {
                "error": self.error,
                "plan_id": plan.get("id"),
                "elapsed": self.elapsed,
                "checked_q": getattr(exc, "pose", None),
                "latest_feedback_q": list(self.actual) if self.actual is not None else None,
                "last_commanded_q": last_target.tolist() if last_target is not None else None,
            }
            if self.trace is not None:
                self.trace.metadata["fault"] = deepcopy(self.last_fault)
        finally:
            # Always attempt every motor, even if an earlier disable fails.
            self._disable_all()
            if monitor:
                monitor.close()

    def _disable_all(self):
        with self.lock:
            self.lease = None
            self.pending_plan = None
            self.hold_position_check = {"settled": False, "reason": "motors disabled"}
            errors = []
            for motor in self.motors:
                try:
                    motor.disable()
                except Exception as exc:
                    errors.append(str(exc))
            if errors:
                self.error = "Disable failed: " + "; ".join(errors)
            self.phase = "fault" if self.error else "ready"

    def stop(self):
        if self.recording_active:
            return self.stop_recording()
        self.abort.set()
        if self.controller and not (self.worker and self.worker.is_alive()):
            self.phase = "stopping"
            self.worker = threading.Thread(target=self._disable_all, daemon=True)
            self.worker.start()
        return self.status()

    def disconnect(self):
        self.stop()
        if self.worker:
            self.worker.join(timeout=5)
            if self.worker.is_alive():
                raise ValueError("Still stopping the motor worker")
        with self.lock:
            self._close()
        return self.status()

    def _close(self):
        for motor in self.motors:
            try:
                motor.close()
            except Exception:
                pass
        self.motors = []
        if self.controller:
            self.controller.close()
        self.controller = None
        if self.bus_lock:
            self.bus_lock.close()
            self.bus_lock = None
        self.actual = None
        self.raw = None
        self.measured = None
        self.feedback_ages = []
        self.feedback_sample_at = None
        self.torque_nm = []
        self.feedback_sequence = []
        self.pose_warning = ""
        self.phase = "disconnected"

    def shutdown(self):
        self.record_stop.set()
        self.abort.set()
        if self.worker:
            self.worker.join(timeout=5)
        if not self.worker or not self.worker.is_alive():
            self._close()
