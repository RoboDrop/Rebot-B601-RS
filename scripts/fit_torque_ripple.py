"""Fit J1-J3 drive torque ripple cancellation from slow powered sweeps. Offline only.

Method (the 2026-12-02 fit, docs/hardware/drive-torque-ripple-2026-12-02.json, made
repeatable and rate-independent):
- Per joint, use the trace rows inside that joint's sweep segments (names starting
  "J<n> sweep", 0.3 s trimmed at each end) whose ripple frequency (speed x 126/rev)
  lies well inside the band (1.2-8 Hz), resampled onto a uniform grid at the trace's
  command rate.
- Ripple torque the drive needed = the servo's correction kp*e + kd*de/dt (e =
  desired - measured, de/dt from the low-passed error) PLUS the ripple feedforward
  already sent in that trace (rebuilt from the hardware profile it ran with, whose
  SHA-256 must match the trace). The fit therefore replaces, not stacks on, the
  installed coefficients.
- Band-pass 0.8-10 Hz and regress on an inertia term (the PLANNED acceleration:
  one taken from the tracking error carries the ripple itself and absorbed ~20% of
  it on synthetic data, as the 2026-12-02 fit did) plus 3 harmonics of 126
  cycles/rev of the commanded angle, unsigned and direction-signed (the controller's
  ripple_feedforward basis).
- --samples moving (2026-12-06) uses every stretch where the joint moves instead of
  only its sweep segments, so ordinary multi-joint runs can be fitted: J2's needed
  ripple phase was -99 deg in single-joint sweeps but -120 to -130 deg whenever other
  joints moved with it (cause not identified; not load, angle, speed or coupling).
- Several traces may come from different hardware profiles: give each profile with
  --profile; every trace must match one of them by SHA-256, and its sent feedforward
  is rebuilt from that profile. All profiles must share the ripple model_offset.
- Hold-out: fitted on the first half of each joint's segments (per trace), scored on
  the second; the exported coefficients use all of them.
- Remaining ripple: RMS of the band-passed servo correction alone, the torque the
  feedforward left for the servo to fight (lower is better cancellation).

Writes report.json and torque_ripple.json (a drop-in `torque_ripple` block) to --out;
never edits a hardware profile.

Usage: ./scripts/python.sh scripts/fit_torque_ripple.py --trace T.json [--trace ...] --profile P.json [--profile ...]
       [--samples sweeps|moving] [--out DIR]
"""
import argparse
import hashlib
import json
import sys
from pathlib import Path

import numpy as np
from scipy.signal import butter, filtfilt

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from rebot_planner.hardware import RIPPLE_COEFFICIENT_LIMIT_NM, ripple_feedforward, torque_ripple_spec  # noqa: E402
from rebot_planner.model import ROOT  # noqa: E402

CYCLES = 126
HARMONICS = 3
BAND_HZ = (0.8, 10.)
TRIM_S = 0.3
FIT_RIPPLE_HZ = (1.2, 8.)  # ripple frequency (speed x 126/rev) kept clear of the band edges
COEFFICIENT_LIMIT_NM = RIPPLE_COEFFICIENT_LIMIT_NM


def moving_segments(grid, velocity):
    """(start, end) of each stretch where the commanded joint speed is non-zero."""
    moving = np.abs(velocity) > 1e-4
    edges = np.flatnonzero(np.diff(np.r_[0, moving.astype(int), 0]))
    return [{'start': grid[a], 'end': grid[b - 1]} for a, b in zip(edges[::2], edges[1::2])]


def joint_samples(trace, spec, joint, samples='sweeps'):
    """Uniformly resampled rows of one joint's sweep (or moving) segments: dict of arrays and a segment index."""
    rate = float(trace['control_hz'])
    rows = [r for r in trace['samples'] if r.get('phase') == 'motion']
    t = np.array([r['trajectory_time'] for r in rows])
    keep = np.r_[True, np.diff(t) > 0]
    rows = [r for r, k in zip(rows, keep) if k]
    t = t[keep]
    grid = np.arange(t[0], t[-1], 1 / rate)
    columns = {name: np.array([r[name] for r in rows]) for name in ('desired_position', 'actual_position', 'desired_velocity')}
    qd = np.stack([np.interp(grid, t, columns['desired_position'][:, k]) for k in range(7)], 1)
    qa = np.interp(grid, t, columns['actual_position'][:, joint])
    vd = np.stack([np.interp(grid, t, columns['desired_velocity'][:, k]) for k in range(7)], 1)
    kp, kd = trace['hardware']['kp'][joint], trace['hardware']['kd'][joint]
    low = butter(2, BAND_HZ[1], fs=rate)
    band = butter(2, BAND_HZ, btype='band', fs=rate)
    e = qd[:, joint] - qa
    de = np.gradient(filtfilt(*low, e), grid)
    servo = kp * e + kd * de
    sent = np.array([ripple_feedforward(spec, q, v)[joint] for q, v in zip(qd, vd)]) if spec else np.zeros(len(grid))
    acceleration = np.gradient(vd[:, joint], grid)
    segment = np.full(len(grid), -1)
    if samples == 'moving':
        sweeps = moving_segments(grid, vd[:, joint])
    else:
        sweeps = [g for g in trace['plan']['segments'] if g['name'].startswith(f'J{joint + 1} sweep')]
    for n, g in enumerate(sweeps):
        segment[(grid >= g['start'] + TRIM_S) & (grid <= g['end'] - TRIM_S)] = n
    frequency = np.abs(vd[:, joint]) * CYCLES / (2 * np.pi)
    mask = (segment >= 0) & (frequency >= FIT_RIPPLE_HZ[0]) & (frequency <= FIT_RIPPLE_HZ[1])
    # The regressors pass through the same band-pass as the torque, so its gain and
    # phase at each ripple frequency cancel out of the fit instead of biasing it.
    x = filtfilt(*band, design(acceleration, qd[:, joint], np.tanh(vd[:, joint] / .01)), axis=0)
    return {'x': x[mask], 'total': filtfilt(*band, servo + sent)[mask], 'servo': filtfilt(*band, servo)[mask],
            'segment': segment[mask], 'segments': len(sweeps)}


def design(acceleration, theta, direction):
    """Inertia, then per harmonic cos, sin, direction*cos, direction*sin (ripple_feedforward's basis)."""
    columns = [acceleration]
    for h in range(1, HARMONICS + 1):
        w = h * CYCLES * theta
        columns += [np.cos(w), np.sin(w), direction * np.cos(w), direction * np.sin(w)]
    return np.stack(columns, 1)


def r2(y, prediction):
    return float(1 - np.var(y - prediction) / np.var(y))


def concat(parts):
    return {k: np.concatenate([p[k] for p in parts]) for k in parts[0] if k != 'segments'}


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--trace', type=Path, action='append', required=True)
    parser.add_argument('--profile', type=Path, action='append', required=True,
                        help='hardware profile(s) the traces ran with (each trace must match one by SHA-256)')
    parser.add_argument('--samples', choices=('sweeps', 'moving'), default='sweeps',
                        help="'sweeps': only 'J<n> sweep' segments; 'moving': every stretch the joint moves")
    parser.add_argument('--out', type=Path, default=ROOT / '.runtime/analysis/torque-ripple-fit')
    args = parser.parse_args()
    profiles = {}
    for path in args.profile:
        raw = path.read_bytes()
        profiles[hashlib.sha256(raw).hexdigest()] = json.loads(raw)
    profile = next(iter(profiles.values()))
    offsets = {tuple(p['model_offset'][:3]) for p in profiles.values()}
    if len(offsets) > 1:
        raise SystemExit(f'The profiles disagree on the J1-J3 model_offset {sorted(offsets)}; the ripple phase is tied to it')
    traces = [json.loads(p.read_text()) for p in args.trace]
    specs = []
    for path, trace in zip(args.trace, traces):
        recorded = trace.get('software', {}).get('hardware_config_sha256')
        if recorded not in profiles:
            raise SystemExit(f'{path}: ran with hardware profile {recorded}, not any of '
                             f'{", ".join(f"{p} ({d})" for p, d in zip(args.profile, profiles))}')
        specs.append(torque_ripple_spec(profiles[recorded]))
    spec = specs[0]

    report = {'traces': [str(p) for p in args.trace], 'profile_sha256': list(profiles), 'samples': args.samples,
              'control_hz': sorted({t['control_hz'] for t in traces}), 'joints': []}
    block = {'cycles_per_rev': CYCLES, 'harmonics': HARMONICS, 'model_offset': profile['model_offset'][:3], 'joints': []}
    for joint in range(3):
        parts = [joint_samples(t, s, joint, args.samples) for t, s in zip(traces, specs)]
        data = concat(parts)
        if not len(data['total']):
            raise SystemExit(f'No J{joint + 1} {args.samples} samples in the traces')
        x, y = data['x'], data['total']
        half = np.concatenate([p['segment'] < max(1, p['segments'] // 2) for p in parts])
        coefficients_half, *_ = np.linalg.lstsq(x[half], y[half], rcond=None)
        coefficients, *_ = np.linalg.lstsq(x, y, rcond=None)
        unsigned = [float(v) for h in range(HARMONICS) for v in coefficients[1 + 4 * h:3 + 4 * h]]
        signed = [float(v) for h in range(HARMONICS) for v in coefficients[3 + 4 * h:5 + 4 * h]]
        if max(map(abs, unsigned + signed)) > COEFFICIENT_LIMIT_NM:
            raise SystemExit(f'J{joint + 1}: a coefficient exceeds ±{COEFFICIENT_LIMIT_NM} N·m; not exported')
        installed = None  # the first profile's coefficients
        if spec is not None:
            unsigned_now, signed_now = spec['rows'][joint]
            current = np.zeros(1 + 4 * HARMONICS)
            for h in range(HARMONICS):
                current[1 + 4 * h:3 + 4 * h] = unsigned_now[2 * h:2 * h + 2]
                current[3 + 4 * h:5 + 4 * h] = signed_now[2 * h:2 * h + 2]
            installed = x @ current
        ripple_only = x[:, 1:] @ coefficients[1:]
        result = {
            'joint': joint + 1, 'samples': int(len(y)),
            'fit_r2': round(r2(y, x @ coefficients), 3),
            'holdout_r2_second_half': round(r2(y[~half], x[~half] @ coefficients_half), 3) if (~half).any() else None,
            'first_harmonic_nm': {'unsigned': round(float(np.hypot(*unsigned[:2])), 3),
                                  'signed': round(float(np.hypot(*signed[:2])), 3)},
            'ripple_needed_rms_nm': round(float(np.sqrt(np.mean(ripple_only ** 2))), 4),
            'servo_band_rms_nm': round(float(np.sqrt(np.mean(data['servo'] ** 2))), 4),
            'installed_explains_r2': round(r2(y, installed), 3) if installed is not None else None,
            # Ripple the servo would still fight (band RMS) with the installed or this fit's feedforward.
            'left_with_installed_rms_nm': round(float(np.std(y - installed)), 4) if installed is not None else None,
            'left_with_fit_rms_nm': round(float(np.std(y - ripple_only)), 4),
        }
        report['joints'].append(result)
        block['joints'].append({'joint': joint + 1, 'unsigned_nm': [round(v, 5) for v in unsigned],
                                'signed_nm': [round(v, 5) for v in signed],
                                'sweep_r2': result['fit_r2'], 'holdout_r2': result['holdout_r2_second_half']})
    block['source'] = (f"{', '.join(p.name for p in args.trace)} at {report['control_hz']} Hz, {args.samples} samples; "
                       "scripts/fit_torque_ripple.py: servo correction plus the sent ripple feedforward, "
                       "0.8-10 Hz, inertia + 3 harmonics of 126/rev unsigned and signed.")
    torque_ripple_spec({**profile, 'torque_ripple': block})  # the controller must accept it
    args.out.mkdir(parents=True, exist_ok=True)
    (args.out / 'report.json').write_text(json.dumps(report, indent=1))
    (args.out / 'torque_ripple.json').write_text(json.dumps(block, indent=1))
    for result in report['joints']:
        print(json.dumps(result))
    print('wrote', args.out / 'torque_ripple.json')


if __name__ == '__main__':
    main()
