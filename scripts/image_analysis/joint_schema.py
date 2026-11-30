"""Versioned photo identities; raw legacy evidence is never rewritten in place."""
from copy import deepcopy
SCHEMA = 'j2-j4-rigid-v2'
JOINTS = ('J2', 'J3', 'J4')
FEATURES = ('J2', 'J3', 'R34', 'J4')
LEGACY_LABELS = {'J4': 'R34', 'J5': 'J4'}


def migrate_photo(source):
    p = deepcopy(source)
    if p.get('label_schema') == SCHEMA:
        return p
    if p.get('label_schema') is not None:
        raise ValueError('Unknown photo label schema')
    for f in p.get('features', {}).values():
        old = f.get('label')
        if old in LEGACY_LABELS:
            f['legacy_label'] = old
            f['label'] = LEGACY_LABELS[old]
        if f.get('label') == 'R34':
            f['role'] = 'reference'
            f['identity'] = 'rigid-link feature; not a URDF joint'
    removed = {k for k,f in p.get('features', {}).items() if f.get('generated') == 'joint-connections' or
               any(p['features'].get(i, {}).get('label') == 'R34' for i in f.get('joint_center_ids', []))}
    if removed:
        p.setdefault('legacy_features', {}).update({k:p['features'].pop(k) for k in removed})
    old_measurements = p.get('measurements', [])
    p['measurements'] = [m for m in old_measurements if m.get('generated') != 'joint-connections' and
                         not any(i in removed or p.get('features', {}).get(i, {}).get('legacy_label') in LEGACY_LABELS for i in m.get('ids', []))]
    p.setdefault('legacy_measurements', []).extend(m for m in old_measurements if m not in p['measurements'])
    p['label_schema'] = SCHEMA
    return p


def migrate_records(records):
    out = deepcopy(records)
    for r in out:
        if r.get('label_schema') == SCHEMA:
            continue
        if r.get('label_schema') is not None:
            raise ValueError('Unknown evidence schema')
        r['legacy_joint'] = r['joint']
        r['joint'] = LEGACY_LABELS.get(r['joint'], r['joint'])
        r['label_schema'] = SCHEMA
    return out
