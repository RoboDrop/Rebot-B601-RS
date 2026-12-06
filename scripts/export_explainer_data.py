"""Export recorded runs for the Explain page (web/explain/runs.json). Offline, read-only.

For each run and joint J1-J6 it keeps, at 20 Hz (block means):
  angle (rad, model frame), gravity (model gravity the controller computed),
  ff (feedforward actually sent: gravity + friction + ripple), spring = kp*(target - position),
  damper = kd*(target velocity - velocity), cmd = ff + spring + damper (what the motor was told),
  rep (torque the motor reported), kp.
Usage: ./scripts/python.sh scripts/export_explainer_data.py
"""
import json
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
A = ROOT / '.runtime/analysis'
RUNS = [
    dict(id='holds', file=A / 'j3-torque-2026-12-06/trace-j3A.json',
         title='Stiff holds at six poses (6 Dec)',
         story='The arm moves to six poses and holds each one stiffly, approaching once from above and once from '
               'below. In a stiff hold the motor acts like a strong spring pulling toward a target angle, so it '
               'always stays put. This is the cleanest place to compare what each motor was told with what it reports.'),
    dict(id='guide_old', file=A / 'j3-torque-2026-12-06/trace-j3B.json',
         title='Hands-off gravity mode, OLD gravity numbers (6 Dec)',
         story='Gravity mode (hand-guiding) makes the spring weak and lets its target follow the arm, so only the gravity '
               'push holds the arm up. If that push is wrong, the arm drifts. With the old numbers J3 lifted 1.8 '
               'degrees the moment gravity mode started at the first pose (J3 near 14 degrees).'),
    dict(id='guide_new', file=A / 'j3-torque-2026-12-06/trace-j3B2.json',
         title='Hands-off gravity mode, NEW gravity numbers (6 Dec)',
         story='The same test after refitting gravity on the torque we command instead of the torque the motor '
               'reports. J3 no longer lifts (0.04 degrees). J5 still sinks about 1 degree at every pose.'),
    dict(id='runaway', file=A / 'followups-2026-12-06/trace_guide_runaway.json',
         title='The J3 runaway (6 Dec, before the fixes)',
         story='Gravity mode with an experimental setting that cancelled the motor\'s magnetic "notches" (cogging). '
               'Those notches had been quietly holding J3 still. Without them the small extra J3 push lifted the '
               'forearm from 14 to 109 degrees untouched, until the safety limit stopped it.'),
]
MODES = {'motion': 'stiff_move', 'settling': 'stiff_hold', 'holding': 'stiff_hold', 'support_hold': 'stiff_hold',
         'alignment': 'starting', 'teaching': 'guide', 'teaching_transition': 'to_guide'}
HZ = 20.


def export(run):
    t = json.loads(run['file'].read_text())
    sign = np.asarray(t['hardware']['model_sign'][:6], float)
    S = [s for s in t['samples'] if s.get('wall_time') is not None and s.get('motor_commands')
         and s.get('raw_position') and s.get('torque_nm') and s.get('actual_position')
         and all(v is not None for v in s['torque_nm'][:6]) and all(v is not None for v in s['raw_position'][:6])]
    w = np.array([s['wall_time'] for s in S]); w -= w[0]
    mc = np.array([s['motor_commands'][:6] for s in S], float)
    raw = np.array([s['raw_position'][:6] for s in S], float)
    vel = np.array([[v if v is not None else 0. for v in (s.get('actual_velocity') or [0.] * 6)[:6]] for s in S], float)
    q = np.array([s['actual_position'][:6] for s in S], float)
    grav = np.array([(s.get('gravity_nm') or [0.] * 6)[:6] for s in S], float)
    rep = np.array([s['torque_nm'][:6] for s in S], float) * sign
    spring = mc[:, :, 2] * (mc[:, :, 0] - raw) * sign
    damper = mc[:, :, 3] * (mc[:, :, 1] - vel * sign) * sign
    ff = mc[:, :, 4] * sign
    phase = [s['phase'] for s in S]
    edges = np.arange(0., w[-1], 1. / HZ); idx = np.searchsorted(w, edges)
    frames = []
    for a, b in zip(idx[:-1], idx[1:]):
        if b <= a:
            continue
        r = lambda x, n=3: np.round(x[a:b].mean(0), n).tolist()
        frames.append(dict(t=round(float(w[a]), 2), mode=MODES.get(phase[a], 'other'), q=r(q, 4), gravity=r(grav),
                           ff=r(ff), spring=r(spring), damper=r(damper), cmd=r(ff + spring + damper), rep=r(rep),
                           kp=np.round(mc[a, :, 2], 1).tolist()))
    print(run['id'], len(frames), 'frames', f'{w[-1]:.0f} s')
    return dict(id=run['id'], title=run['title'], story=run['story'], hz=HZ, frames=frames)


if __name__ == '__main__':
    out = ROOT / 'web/explain/runs.json'
    out.parent.mkdir(parents=True, exist_ok=True)
    data = [export(r) for r in RUNS if r['file'].exists()]
    out.write_text(json.dumps(data, separators=(',', ':')))
    print('wrote', out, f'{out.stat().st_size / 1e6:.1f} MB')
