"""Explicitly enabled MotorBridge driver. Never opens CAN on import/startup.

All bus operations belong to one worker. STOP sets an event without waiting
for a UI request, planner lock, or CAN I/O lock. No network configuration.
"""

import fcntl
import json
import math
import plistlib
import secrets
import socket
import subprocess
import sys
import threading
import time

import numpy as np

from .collision_monitor import CollisionMonitor
from .model import LOWER, ROOT, UPPER, bounded, vector
from .motion import MAX_VELOCITY
from .planning import sample_plan_state
from .trace import MotionTrace


def next_control_tick(tick, finished, period):
    """Skip expired deadlines instead of sending catch-up command bursts."""
    if finished - tick > 0.15:
        raise RuntimeError("Control loop overrun")
    return tick + max(1, math.floor((finished - tick) / period) + 1) * period


class Hardware:
    def __init__(
        self, config_path=None, allow_execution=False, controller_factory=None
    ):
        self.config = json.loads(config_path.read_text()) if config_path else None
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
        self.last_fault = None
        self.actual = None
        self.raw = None
        self.temperatures = []
        self.elapsed = 0.0
        self.feedback_ages = []
        self.motor_states = []
        self.parameters = []
        self.actual_velocity = None
        self.trace = None
        self.bus_lock = None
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
            bounded(c.get("control_hz"), 20, 100, "Control frequency")
            bounded(c.get("watchdog_ms"), 100, 500, "CAN watchdog")
            bounded(c.get("max_temperature_c"), 20, 80, "Temperature cutoff")

    def status(self):
        return {
            "configured": bool(self.config),
            "allowed": self.allow_execution,
            "calibrated": bool(
                self.config
                and self.config.get("calibration_verified") is True
                and self.config.get("profile_verified") is True
            ),
            "phase": self.phase,
            "error": self.error,
            "last_fault": self.last_fault,
            "actual": self.actual,
            "raw": self.raw,
            "temperatures": self.temperatures,
            "elapsed": self.elapsed,
            "feedback_ages_ms": [round(x * 1000, 1) for x in self.feedback_ages],
            "motor_states": self.motor_states,
            "parameters": self.parameters,
            "actual_velocity": self.actual_velocity,
            "trace_available": self.trace is not None,
            "adapter": self.config.get("adapter_label") if self.config else None,
            "profile": self.config.get("profile_name") if self.config else None,
        }

    def to_model(self, raw):
        raw = np.asarray(raw, dtype=float)
        if raw.shape != (7,) or not np.all(np.isfinite(raw)):
            raise ValueError("Motor feedback must contain seven finite positions")
        q = raw * self.config["model_sign"] + self.config["model_offset"]
        q[6] *= self.config["gripper_m_per_rad"]
        # Encoders quantize around zero (~0.0004 rad). Accept only this small
        # measurement tolerance; planner inputs and commanded limits stay strict.
        tolerance = np.array([0.002] * 6 + [0.00005])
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

    def motion_trace(self):
        trace = self.trace
        return trace.snapshot() if trace else {"samples": [], "summary": {"samples": 0}}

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
            self._wait_for_reports()
            self._feedback()
            self.raw = raw
            self.parameters = parameters
            self.actual = (
                self.to_model(raw).tolist()
                if self.config.get("calibration_verified") is True
                else None
            )
            self.phase = "ready"
            self.error = ""
            return self.status()

    def refresh(self):
        # Active-report CAN frames are received by MotorBridge's own RX thread.
        # Never block the control worker with UI telemetry requests.
        with self.lock:
            if self.controller and not (self.worker and self.worker.is_alive()):
                try:
                    self._feedback()
                except Exception as exc:
                    self.actual = None
                    self.error = str(exc)
                    self.phase = "fault"
            return self.status()

    def heartbeat(self, lease=None):
        # A heartbeat already in flight can arrive just after Stop retires the
        # lease. Report the stopped state without renewing any deadline.
        if self.lease is None:
            return self.status()
        if not secrets.compare_digest(lease or "", self.lease):
            raise ValueError("Heartbeat belongs to a different execution session")
        self.last_heartbeat = time.monotonic()
        return self.status()

    def execute(self, plan):
        with self.lock:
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
            # Clear a previous stop before starting any preflight I/O. A stop
            # arriving during the reads below must not be cleared afterward.
            self.abort.clear()
            self.read()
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
            self.trace = MotionTrace(plan, self.config["control_hz"])
            self.trace.metadata["hardware"] = {
                key: self.config.get(key) for key in
                ("profile_name", "kp", "kd", "model_sign", "model_offset", "gripper_m_per_rad")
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

    def _feedback(self, target=None):
        raw = []
        raw_velocity = []
        temperatures = []
        ages = []
        states = []
        self.controller.poll_feedback_once()
        for i, motor in enumerate(self.motors):
            snap = motor.get_state_snapshot()
            if (
                snap is None
                or not math.isfinite(snap.feedback_age_s)
                or snap.feedback_age_s > 0.3
            ):
                raise RuntimeError(f"J{i + 1} feedback stale or missing")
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
            raw.append(s.pos)
            raw_velocity.append(s.vel)
            temperatures.append(max(s.t_mos, s.t_rotor))
            ages.append(snap.feedback_age_s)
            states.append(s.status_code)
        q = self.to_model(raw) if self.config.get("calibration_verified") else None
        if target is not None and np.any(
            np.abs(q - target) > np.array([0.18] * 6 + [0.004])
        ):
            raise RuntimeError("Tracking error exceeded 0.18 rad / 4 mm")
        self.raw = raw
        self.actual = q.tolist() if q is not None else None
        velocity = np.array(raw_velocity) * self.config["model_sign"]
        velocity[6] *= self.config["gripper_m_per_rad"]
        self.actual_velocity = velocity.tolist() if q is not None else None
        self.temperatures = temperatures
        self.feedback_ages = ages
        self.motor_states = states
        return q

    def _wait_for_reports(self):
        # A just-registered motor may not have its first 10–25 ms broadcast yet.
        deadline = time.monotonic() + 0.2
        while time.monotonic() < deadline:
            if all(m.get_state_snapshot() is not None for m in self.motors):
                return
            time.sleep(0.005)
        raise RuntimeError("Missing RobStride active-report telemetry")

    def _run(self, plan):
        from motorbridge import Mode

        monitor = None
        last_target = None
        try:
            monitor = CollisionMonitor(plan.get("obstacles", []), self._check_abort)
            # RobStride request_feedback() is a no-op. Explicit mechPos reads
            # prove all IDs respond; active-report timestamps prove live status.
            for motor in self.motors:
                self._check_abort()
                motor.robstride_get_param_f32(0x7019, timeout_ms=150)
            q = self._feedback()
            if np.any(np.abs(q - plan["start"]) > np.array([0.035] * 6 + [0.001])):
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
            if np.any(np.abs(q - plan["start"]) > np.array([0.035] * 6 + [0.001])):
                raise RuntimeError(
                    "Arm moved during mode setup; capture the live pose and replan"
                )
            monitor.initial(q, self._check_abort)
            # Queue measured positions with zero gains before each enable.
            raw = self.to_motor(q)
            for i, motor in enumerate(self.motors):
                self._check_abort()
                motor.send_mit(float(raw[i]), 0, 0, 0, 0)
                motor.enable()
            period = 1 / self.config["control_hz"]
            began = time.monotonic()
            tick = began
            self.phase = "running"
            last_target = q
            last_command_at = None
            while True:
                self._check_abort()
                now = time.monotonic()
                if now - tick > 0.15:
                    raise RuntimeError("Control loop overrun")
                # Ramp gains while holding the measured start; then execute.
                elapsed = max(0.0, now - began - 1.0)
                target, velocity = sample_plan_state(
                    plan, min(elapsed, plan["duration"])
                )
                actual = self._feedback(last_target)
                if now - began > 0.15 and any(s != 2 for s in self.motor_states):
                    raise RuntimeError("A motor left run mode unexpectedly")
                monitor.check(actual)
                raw = self.to_motor(target)
                raw_velocity = self.to_motor_velocity(velocity)
                ramp = min(1.0, now - began)
                command_at = time.monotonic()
                for i, motor in enumerate(self.motors):
                    self._check_abort()
                    motor.send_mit(
                        float(raw[i]),
                        float(raw_velocity[i]),
                        self.config["kp"][i] * ramp,
                        self.config["kd"][i],
                        0,
                    )
                sent_at = time.monotonic()
                row = {
                    "wall_time": now - began, "trajectory_time": min(elapsed, plan["duration"]),
                    "phase": "ramp" if now - began < 1 else "motion" if elapsed < plan["duration"] else "settling",
                    "desired_position": target.tolist(), "desired_velocity": velocity.tolist(),
                    "actual_position": actual.tolist(), "actual_velocity": list(self.actual_velocity),
                    "tracking_error": (actual - last_target).tolist(),
                    "feedback_age": list(self.feedback_ages),
                    "command_interval": command_at - last_command_at if last_command_at is not None else None,
                    "command_latency": command_at - now,
                    "send_duration": sent_at - command_at,
                    "deadline_lateness": max(0, now - tick),
                }
                last_command_at = command_at
                last_target = target
                self.elapsed = min(elapsed, plan["duration"])
                if elapsed >= plan["duration"]:
                    self.phase = "holding"
                next_tick = next_control_tick(tick, time.monotonic(), period)
                row["skipped_ticks"] = max(0, round((next_tick - tick) / period) - 1)
                self.trace.append(row)
                tick = next_tick
                self.abort.wait(max(0, tick - time.monotonic()))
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
        finally:
            # Always attempt every motor, even if an earlier disable fails.
            self._disable_all()
            if monitor:
                monitor.close()

    def _disable_all(self):
        with self.lock:
            self.lease = None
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
        self.phase = "disconnected"

    def shutdown(self):
        self.abort.set()
        if self.worker:
            self.worker.join(timeout=5)
        if not self.worker or not self.worker.is_alive():
            self._close()
