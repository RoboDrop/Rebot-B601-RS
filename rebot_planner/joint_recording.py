"""Passive, append-only encoder recording. No motor control or model limits."""
from datetime import datetime, timezone
import json
import math
import threading
import time
import uuid


class JointRecording:
    def __init__(self, config, directory):
        self.lock = threading.RLock()
        self.id = uuid.uuid4().hex
        self.started = time.monotonic()
        self.count = 0
        self.minimum = [None] * 7
        self.maximum = [None] * 7
        self.valid_counts = [0] * 7
        self.gap_count = 0
        self.last = None
        self.markers = []
        self.finished = False
        directory.mkdir(parents=True, exist_ok=True)
        self.path = directory / f"joint-recording-{self.id}.jsonl"
        self.summary_path = directory / f"joint-recording-{self.id}.json"
        self.file = self.path.open('x', buffering=1)
        self.metadata = {
            "id": self.id, "mode": "passive", "started_at": datetime.now(timezone.utc).isoformat(),
            "purpose": "Raw manual travel recording; observed extrema are not automatically approved limits",
            "calibration": {key: config[key] for key in ('model_sign', 'model_offset', 'gripper_m_per_rad')},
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
            if not all(row['fresh']):
                self.gap_count += 1

    def mark(self, joint, endpoint):
        if type(joint) is not int or not 1 <= joint <= 7 or endpoint not in ('minimum', 'maximum'):
            raise ValueError('Choose J1–J7 and minimum or maximum')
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
