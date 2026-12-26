"""Fit physical gravity corrections to measured static holds. Offline only.

Reads the per-pose residual table of a gravity refit evidence file (default
docs/hardware/gravity-refit-2026-12-03.json: measured holding torque minus the
repository GravityModel minus drive ripple, J2/J3, two-sided static holds) and
fits linear combinations of physical terms instead of an interpolated bias:

  constant     J2/J3 offsets (drive torque offset, harness preload)
  tilt         base_up_tilt_rad [rx, ry]: a base that is not level
  link<N>      link_moment_corrections: a first mass moment (kg m) on that link,
               i.e. its centre of mass is not where the URDF puts it

Each model is scored by leave-one-pose-group-out cross-validation (all repeats
and wrist variants of one J1-J3 pose leave together), the protocol of the
2026-12-03 refit, so the numbers compare directly with its SELECTED profile.
The report and a proposed profile fragment are written to --out; the installed
gravity profile is never modified. Adopting a fit is an operator decision.

Approximation: the table records J1-J4 only. J5 is taken from the pose name
where it names one (the J5 +/-0.8 variants), else 0; J6 is 0. The fitted terms
act on J2/J3 through J1-J4 geometry, and the J5 variants show J5 barely moves
the J2/J3 residual.

Usage: ./scripts/python.sh scripts/fit_gravity_physics.py [--evidence PATH] [--out DIR]
"""
import argparse
import json
import re
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from rebot_planner.model import ROOT, RobotModel  # noqa: E402
from rebot_planner.gravity import GravityModel, validate_profile  # noqa: E402

TWO_SIDED_KINDS = ('mid', 'nearFold', 'aboveDock')  # the 35 holds the 2026-12-03 refit scored
EXTRA_KINDS = ('wrist_variant',)                      # aboveDock at other J4: "not representable" by the bias
TILT_STEP = 1e-3
MOMENT_STEP = 1e-2
RIDGE = 1e-6
MODELS = {
    'constant': ('constant',),
    'constant+tilt': ('constant', 'tilt'),
    'constant+link4': ('constant', 'link4'),
    'constant+link3+link4': ('constant', 'link3', 'link4'),
    'constant+tilt+link4': ('constant', 'tilt', 'link4'),
    'constant+tilt+link3+link4': ('constant', 'tilt', 'link3', 'link4'),
}


def pose_q(row):
    q = np.zeros(6)
    q[:4] = row['q_meas_j1_j4']
    match = re.search(r'J5([+-]\d+(?:\.\d+)?)', row['pose'])
    if match:
        q[4] = float(match.group(1))
    return q


def regressors(base_profile, q_rows):
    """Per term, the change of J2/J3 support torque per unit parameter (rows x 2 x params)."""
    model = RobotModel([], tool='wingman')

    def effort(profile):
        gravity = GravityModel(model, profile)
        return np.array([gravity.evaluate(q)[0][1:3] for q in q_rows])

    base = {k: v for k, v in base_profile.items()
            if k not in ('base_up_tilt_rad', 'link_moment_corrections', 'gravity_fit_source')}
    fit_source = {'gravity_fit_source': 'regressor evaluation'}
    columns = {'constant': np.stack([np.tile([1., 0.], (len(q_rows), 1)),
                                     np.tile([0., 1.], (len(q_rows), 1))], axis=2)}
    tilt = []
    for axis in range(2):
        step = np.zeros(2)
        step[axis] = TILT_STEP
        plus = effort({**base, **fit_source, 'base_up_tilt_rad': step.tolist()})
        minus = effort({**base, **fit_source, 'base_up_tilt_rad': (-step).tolist()})
        tilt.append((plus - minus) / (2 * TILT_STEP))
    columns['tilt'] = np.stack(tilt, axis=2)
    nominal = effort(base)
    for link in ('link3', 'link4'):
        moment = []
        for axis in range(3):
            unit = np.zeros(3)
            unit[axis] = MOMENT_STEP
            moved = effort({**base, **fit_source, 'link_moment_corrections': {link: unit.tolist()}})
            moment.append((moved - nominal) / MOMENT_STEP)
        columns[link] = np.stack(moment, axis=2)
    return columns


def design(columns, terms):
    return np.concatenate([columns[t] for t in terms], axis=2)  # rows x 2 x params


def solve(x, y):
    a, b = x.reshape(-1, x.shape[2]), y.reshape(-1)
    scale = np.maximum(np.linalg.norm(a, axis=0), 1e-12)
    theta = np.linalg.solve((a / scale).T @ (a / scale) + RIDGE * np.eye(a.shape[1]), (a / scale).T @ b)
    return theta / scale


def rms(errors):
    errors = np.asarray(errors)
    return np.sqrt(np.mean(errors ** 2, axis=0)).round(3).tolist() if len(errors) else None


def evaluate(columns, terms, y, groups, scored):
    x = design(columns, terms)
    theta = solve(x[scored], y[scored])
    insample = np.einsum('rjp,p->rj', x, theta) - y
    held_out = np.zeros_like(y)
    for group in sorted(set(groups[scored])):
        train = scored & (groups != group)
        held_out[groups == group] = np.einsum('rjp,p->rj', x[groups == group], solve(x[train], y[train])) - y[groups == group]
    return theta, insample, held_out


def fragment_for(theta):
    fragment = {'measured_bias_nm': [0., theta['J2 N m'], theta['J3 N m'], 0., 0., 0.]}
    if 'rx rad' in theta:
        fragment['base_up_tilt_rad'] = [theta['rx rad'], theta['ry rad']]
    moments = {link: [theta[f'{link} {a} kg m'] for a in 'xyz'] for link in ('link3', 'link4')
               if f'{link} x kg m' in theta}
    if moments:
        fragment['link_moment_corrections'] = moments
    return fragment


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--evidence', type=Path, default=ROOT / 'docs/hardware/gravity-refit-2026-12-03.json')
    parser.add_argument('--profile', type=Path, default=ROOT / 'config/gravity.wingman.json')
    parser.add_argument('--out', type=Path, default=ROOT / '.runtime/analysis/gravity-physics-fit')
    args = parser.parse_args()

    evidence = json.loads(args.evidence.read_text())
    profile = json.loads(args.profile.read_text())
    validate_profile(profile)
    rows = [r for r in evidence['per_pose_table'] if r['kind'] in TWO_SIDED_KINDS + EXTRA_KINDS]
    q_rows = [pose_q(r) for r in rows]
    y = np.array([r['residual_j2_j3'] for r in rows])
    kinds = np.array([r['kind'] for r in rows])
    groups = np.array(['%.1f,%.1f,%.1f' % tuple(np.round(q[:3], 1)) for q in q_rows])
    scored = np.isin(kinds, TWO_SIDED_KINDS)
    columns = regressors(profile, q_rows)

    report = {'evidence': str(args.evidence.relative_to(ROOT)) if args.evidence.is_relative_to(ROOT) else str(args.evidence),
              'holds_fitted': int(scored.sum()), 'pose_groups': len(set(groups[scored])),
              'approximation': 'J5 from pose names, else 0; J6 = 0 (not recorded in the table).',
              'baseline_selected_2026_12_03': evidence['cross_validation']['SELECTED'],
              'models': {}}
    names = {'constant': ['J2 N m', 'J3 N m'], 'tilt': ['rx rad', 'ry rad'],
             'link3': ['link3 x kg m', 'link3 y kg m', 'link3 z kg m'],
             'link4': ['link4 x kg m', 'link4 y kg m', 'link4 z kg m']}
    for label, terms in MODELS.items():
        theta, insample, held_out = evaluate(columns, terms, y, groups, scored)
        by_kind = {kind: rms(held_out[(kinds == kind)]) for kind in TWO_SIDED_KINDS + EXTRA_KINDS}
        by_kind['2026-12-02 survey'] = rms(held_out[scored & np.char.startswith(np.array([r['pose'] for r in rows]),
                                                                                  '1202')])
        parameters = dict(zip([n for t in terms for n in names[t]], np.round(theta, 5).tolist()))
        try:
            validate_profile({**profile, **fragment_for(parameters), 'gravity_fit_source': 'admissibility check'})
            admissible = True
        except ValueError:
            admissible = False
        report['models'][label] = {
            'parameters': parameters, 'admissible': admissible,
            'insample_rms_j2_j3': rms(insample[scored]),
            'lopo_rms_j2_j3': rms(held_out[scored]),
            'lopo_rms_by_kind': by_kind,
            'wrist_variants_predicted_error_j2_j3': np.round(held_out[kinds == 'wrist_variant'], 3).tolist(),
        }
    # Only fits the profile validator accepts (physical bounds on tilt and moments).
    admissible = [k for k, v in report['models'].items() if v['admissible']]
    best = min(admissible, key=lambda k: sum(report['models'][k]['lopo_rms_j2_j3']))
    fragment = fragment_for(report['models'][best]['parameters'])
    report['best_by_lopo'] = best
    report['selection'] = 'Lowest summed J2+J3 leave-one-pose-group-out rms among fits within the profile bounds.'
    report['proposed_profile_fragment'] = {
        **fragment,
        'note': 'Not applied. Adopting it means replacing measured_bias_nm/measured_bias_points in '
                'config/gravity.wingman.json with these values, adding gravity_fit_source, restarting, '
                'and verifying with new two-sided holds (operator decision; AGENTS.md).'}
    args.out.mkdir(parents=True, exist_ok=True)
    (args.out / 'report.json').write_text(json.dumps(report, indent=1))
    print(f"{report['holds_fitted']} holds in {report['pose_groups']} pose groups; "
          f"2026-12-03 SELECTED LOPO J2/J3 rms {evidence['cross_validation']['SELECTED']['lopo_all_j2_j3']}")
    for label, result in report['models'].items():
        print(f"{label:28s} LOPO {result['lopo_rms_j2_j3']}  in-sample {result['insample_rms_j2_j3']}  "
              f"wrist variants {result['lopo_rms_by_kind']['wrist_variant']}"
              f"{'' if result['admissible'] else '  (outside profile bounds)'}")
    print('best:', best, json.dumps(report['models'][best]['parameters']))
    print('report:', args.out / 'report.json')


if __name__ == '__main__':
    main()
