"""Replay the archived sweep offline; exit nonzero for bounds or collisions."""
import hashlib
import json
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from rebot_planner.model import RobotModel, PROFILE, vector


def main():
    path = ROOT / 'docs/hardware/recordings' / f"joint-recording-{PROFILE['recording_id']}.jsonl"
    content = path.read_bytes()
    digest = hashlib.sha256(content).hexdigest()
    if digest != PROFILE['recording_sha256']:
        raise ValueError('Recording checksum differs from the calibrated profile')
    rows = [r for line in content.splitlines()
            if (r := json.loads(line)).get('type') == 'sample']
    g = PROFILE['gripper']
    unique = {}
    for row in rows:
        q = tuple([*row['raw_rad'][:6],
                   (row['raw_rad'][6] + g['model_offset_rad']) * g['meters_per_motor_rad']])
        vector(q)
        unique.setdefault(q, []).append(row['t'])
    model = RobotModel()
    failures = []
    began = time.monotonic()
    longest = 0
    for index, (q, times) in enumerate(unique.items()):
        start = time.monotonic()
        hit = model.collision_report(q)
        longest = max(longest, time.monotonic() - start)
        if hit:
            failures.append({'q': list(q), 'times_s': times, **hit})
        if index % 500 == 0:
            print(index, len(unique), round(time.monotonic() - began, 1), flush=True)
    report = {
        'recording_sha256': digest,
        'profile_sha256': hashlib.sha256((ROOT / 'public/robot/joint_profile.json').read_bytes()).hexdigest(),
        'collision_manifest_sha256': hashlib.sha256((ROOT / 'public/robot/collision_parts/manifest.json').read_bytes()).hexdigest(),
        'cad_joint_origins': PROFILE.get('cad_joint_origins', {}),
        'samples': len(rows), 'unique_poses': len(unique),
        'bounds_failures': 0, 'collision_failures': failures,
        'blocked_samples': sum(len(f['times_s']) for f in failures),
        'maximum_check_seconds': longest, 'seconds': time.monotonic() - began,
    }
    (ROOT / 'docs/hardware/collision-recorded-profile-replay.json').write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps(report, indent=2))
    return bool(failures)


if __name__ == '__main__':
    sys.exit(main())
