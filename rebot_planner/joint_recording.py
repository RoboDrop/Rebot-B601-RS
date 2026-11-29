"""Passive encoder evidence and recorded setup proposals. No CAN access."""
from copy import deepcopy
from datetime import datetime, timezone
import hashlib
import json
import math
import os
from pathlib import Path
import secrets
import threading
import time
import uuid
import numpy as np
from .model import PROFILE, validate_limits, TOOLS, tool_name
from .command_limits import motor_position_window


def fingerprint(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, allow_nan=False).encode()).hexdigest()


def mapping(config):
    return {key: deepcopy(config[key]) for key in ("model_sign", "model_offset", "gripper_m_per_rad")}


def atomic_json(path, value):
    path = Path(path)
    temporary = path.with_name(path.name + "." + secrets.token_hex(8) + ".tmp")
    try:
        with temporary.open("x") as output:
            json.dump(value, output, indent=2, allow_nan=False)
            output.write("\n")
            output.flush()
            os.fsync(output.fileno())
        os.replace(temporary, path)
        directory = os.open(path.parent, os.O_RDONLY)
        try:
            os.fsync(directory)
        finally:
            os.close(directory)
    finally:
        temporary.unlink(missing_ok=True)


def check_command_window(config):
    limits = config.get("joint_limits", PROFILE)
    lower, upper = validate_limits(limits)
    motor_position_window(tuple(config["model_sign"]), tuple(config["model_offset"]),
                          config["gripper_m_per_rad"], tuple(lower), tuple(upper))


def propose_setup(config, survey):
    if not survey.get("finished"):
        raise ValueError("Finish recording before reviewing limits")
    if survey.get("calibration") != mapping(config):
        raise ValueError("Motor coordinates changed since this recording. Make a new recording.")
    if survey.get("setup_config_sha256") != fingerprint(config):
        raise ValueError("Setup changed since this recording. Make a new recording.")
    count = TOOLS[tool_name(config.get("tool", "gripper"))]["motor_count"]
    low, high = survey.get("setup_min_rad", [None] * 7), survey.get("setup_max_rad", [None] * 7)
    counts = survey.get("setup_samples_per_joint", [0] * 7)
    missing = [f"J{i+1}" for i in range(count) if counts[i] < 6 or low[i] is None
               or high[i] is None or high[i] - low[i] < .05]
    if missing:
        raise ValueError("Record the full travel of " + ", ".join(missing) + " with motors off and healthy feedback")
    proposed = deepcopy(config)
    signs = np.asarray(config["model_sign"])
    signed_low = np.zeros(7)
    signed_high = np.zeros(7)
    signed_low[:count] = np.minimum(np.asarray(low[:count]) * signs[:count], np.asarray(high[:count]) * signs[:count])
    signed_high[:count] = np.maximum(np.asarray(low[:count]) * signs[:count], np.asarray(high[:count]) * signs[:count])
    offsets = np.asarray(config["model_offset"], dtype=float).copy()
    # Existing verified coordinates stay fixed. For an unreferenced arm, the
    # operator-confirmed full travel identifies the commissioned minimum stops.
    if not config.get("calibration_verified"):
        offsets[:6] = np.asarray(PROFILE["lower"][:6]) - signed_low[:6]
    scale = config["gripper_m_per_rad"]
    if count == 7:
        offsets[6] = -signed_low[6]
        scale = .05 / (signed_high[6] - signed_low[6])
        if not .0001 <= scale <= .05:
            raise ValueError("Record the empty gripper fully closed and fully open")
    lower, upper = signed_low + offsets, signed_high + offsets
    lower[6], upper[6] = 0., .05
    proposed.update(model_offset=offsets.tolist(), gripper_m_per_rad=float(scale),
                    joint_limits={"lower": lower.tolist(), "upper": upper.tolist()},
                    calibration_verified=True)
    proposed.pop("reference_calibration", None)
    proposed.pop("zero_pending", None)
    check_command_window(proposed)
    return proposed


class JointRecording:
    def __init__(self, config, directory):
        self.motor_count = TOOLS[tool_name(config.get("tool", "gripper"))]["motor_count"]
        self.lock = threading.RLock()
        self.id = uuid.uuid4().hex
        self.started = time.monotonic()
        self.count = 0
        self.minimum = [None] * 7
        self.maximum = [None] * 7
        self.valid_counts = [0] * 7
        self.setup_minimum = [None] * 7
        self.setup_maximum = [None] * 7
        self.setup_counts = [0] * 7
        self.sequences = [None] * 7
        self.gap_count = 0
        self.last = None
        self.markers = []
        self.finished = False
        directory.mkdir(parents=True, exist_ok=True)
        self.path = directory / f"joint-recording-{self.id}.jsonl"
        self.summary_path = directory / f"joint-recording-{self.id}.json"
        self.file = self.path.open('x', buffering=1)
        self.metadata = {
            "tool": config.get("tool", "gripper"), "motor_count": self.motor_count,
            "id": self.id, "mode": "passive", "started_at": datetime.now(timezone.utc).isoformat(),
            "purpose": "Full manual travel; review and apply to update planning limits and references",
            "calibration": mapping(config),
            "setup_config_sha256": fingerprint(config),
            "calibration_verified": config.get('calibration_verified', False),
        }
        self._write({"type": "metadata", **self.metadata})
        self.checkpoint()

    def _write(self, row):
        self.file.write(json.dumps(row, allow_nan=False) + '\n')

    def append(self, row):
        with self.lock:
            row = {"type": "sample", "t": time.monotonic() - self.started, **row}
            # Each captured position is retained, even if stale or outside the
            # model. Only fresh finite measurements contribute to extrema.
            self._write(row)
            self.last = row
            self.count += 1
            for i, (raw, fresh) in enumerate(zip(row['raw_rad'], row['fresh'])):
                if fresh and raw is not None and math.isfinite(raw):
                    self.valid_counts[i] += 1
                    self.minimum[i] = raw if self.minimum[i] is None else min(self.minimum[i], raw)
                    self.maximum[i] = raw if self.maximum[i] is None else max(self.maximum[i], raw)
                    sequence = row.get('feedback_sequence', [None] * 7)[i]
                    if (row.get('motor_states', [None] * 7)[i] == 0
                            and row.get('motor_faults', [None] * 7)[i] == 0
                            and row.get('temperatures_c', [float('inf')] * 7)[i] is not None
                            and row['temperatures_c'][i] < row.get('temperature_limit_c', 70)
                            and type(sequence) is int and sequence >= 0 and sequence != self.sequences[i]):
                        self.setup_counts[i] += 1
                        self.setup_minimum[i] = raw if self.setup_minimum[i] is None else min(self.setup_minimum[i], raw)
                        self.setup_maximum[i] = raw if self.setup_maximum[i] is None else max(self.setup_maximum[i], raw)
                        self.sequences[i] = sequence
            if not all(row['fresh']):
                self.gap_count += 1

    def mark(self, joint, endpoint):
        if type(joint) is not int or not 1 <= joint <= self.motor_count or endpoint not in ('minimum', 'maximum'):
            raise ValueError('Choose an installed joint and minimum or maximum')
        with self.lock:
            if self.finished or self.last is None or not self.last['fresh'][joint - 1] or time.monotonic() - self.started - self.last['t'] > .3:
                raise ValueError('No fresh reading for this joint; recording continues')
            marker = {**self.last, 'type': 'endpoint', 'joint': joint, 'endpoint': endpoint}
            self._write(marker)
            self.markers = [m for m in self.markers if (m['joint'], m['endpoint']) != (joint, endpoint)]
            self.markers.append(marker)
            self.checkpoint()

    def summary(self):
        with self.lock:
            return {**self.metadata, 'samples': self.count, 'raw_min_rad': list(self.minimum),
                    'raw_max_rad': list(self.maximum), 'valid_samples_per_joint': list(self.valid_counts),
                    'setup_min_rad': list(self.setup_minimum), 'setup_max_rad': list(self.setup_maximum),
                    'setup_samples_per_joint': list(self.setup_counts),
                    'gap_samples': self.gap_count, 'markers': list(self.markers),
                    'finished': self.finished, 'saved_path': str(self.path),
                    'summary_path': str(self.summary_path),
                    'latest': self.last}

    def checkpoint(self):
        with self.lock:
            temp = self.summary_path.with_suffix('.tmp')
            temp.write_text(json.dumps(self.summary(), allow_nan=False))
            temp.replace(self.summary_path)

    def finish(self, reason):
        with self.lock:
            self.finished = True
            self.metadata.update(ended_at=datetime.now(timezone.utc).isoformat(), end_reason=reason)
            try:
                self._write({'type': 'finished', **self.summary()})
                self.checkpoint()
            finally:
                self.file.close()
