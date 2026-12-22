"""Shared removable-tool data. No hardware, CAD or optional physics imports."""
from pathlib import Path
from copy import deepcopy
import hashlib
import json
import numpy as np

ASSETS = Path(__file__).resolve().parents[1] / 'public/robot/tools/wingman/attachments'
CATALOGUE = json.loads((ASSETS / 'manifest.json').read_text())
# Extra powered arrival time per planned dock transfer, beyond nominal playback.
# Shared with trace allocation so delayed latching never evicts motion evidence.
DOCK_SETTLE_TIMEOUT_S = 5.0


def load_properties(raw):
    if raw is None:
        return None
    if not isinstance(raw, dict) or set(raw) != {'mass_kg', 'com_m', 'inertia_kg_m2', 'source'}:
        raise ValueError('Load needs mass, COM, full inertia tensor and source')
    mass = raw['mass_kg']
    com = np.asarray(raw['com_m'], dtype=float)
    inertia = np.asarray(raw['inertia_kg_m2'], dtype=float)
    if (type(mass) not in (float, int) or not np.isfinite(mass) or not 0 < mass <= 5
            or com.shape != (3,) or not np.isfinite(com).all() or np.linalg.norm(com) > .5
            or inertia.shape != (3, 3) or not np.isfinite(inertia).all()
            or not np.allclose(inertia, inertia.T, rtol=0, atol=1e-12)):
        raise ValueError('Invalid SI load properties; inertia is about COM in coupling-frame axes')
    eigen = np.linalg.eigvalsh(inertia)
    if eigen[0] <= 0 or eigen[-1] > sum(eigen[:2]) + 1e-12 or eigen[-1] > 1:
        raise ValueError('Inertia must be positive and satisfy principal-moment triangle inequalities')
    if not isinstance(raw['source'], str) or not 1 <= len(raw['source'].strip()) <= 1000:
        raise ValueError('Record the load measurement/estimate source')
    return {'mass_kg': float(mass), 'com_m': com.tolist(), 'inertia_kg_m2': inertia.tolist(), 'source': raw['source']}


def tool_scene(raw, tool='wingman'):
    if raw is None:
        return None
    if tool != 'wingman' or not isinstance(raw, dict):
        raise ValueError('Removable tool scenes require Wingman')
    if set(raw) - {'configuration', 'attachment', 'dock', 'loads', 'tcp_m', 'effort_envelope'}:
        raise ValueError('Unsupported removable-tool scene fields')
    config = raw.get('configuration')
    if config not in CATALOGUE['configurations'] or raw.get('attachment') not in ('docked', 'attached'):
        raise ValueError('Choose adapter or pipette and docked or attached')
    dock = raw.get('dock')
    if not isinstance(dock, dict) or set(dock) != {'name', 'q'}:
        raise ValueError('A saved docking pose is required')
    q = np.asarray(dock['q'], dtype=float)
    if q.shape != (7,) or not np.isfinite(q).all() or q[6] != 0 or np.any(abs(q[:6]) > 8*np.pi):
        raise ValueError('Dock pose requires the original six angles and zero legacy J7 slot')
    if not isinstance(dock['name'], str) or not 1 <= len(dock['name']) <= 80:
        raise ValueError('Dock reference needs a name')
    loads = raw.get('loads', {})
    if not isinstance(loads, dict) or set(loads) - set(CATALOGUE['configurations']):
        raise ValueError('Invalid assembly load selection')
    tcp = raw.get('tcp_m', CATALOGUE['configurations'][config]['tcp_m'])
    tcp = np.asarray(tcp, dtype=float)
    if tcp.shape != (3,) or not np.isfinite(tcp).all() or np.linalg.norm(tcp) > .5:
        raise ValueError('Tool tip needs three meter coordinates in the coupling frame')
    result = {'configuration': config, 'attachment': raw['attachment'],
            'dock': {'name': dock['name'], 'q': q.tolist()},
            'loads': {key: load_properties(value) for key, value in loads.items()}, 'tcp_m': tcp.tolist()}
    envelope = raw.get('effort_envelope')
    if envelope is not None:
        if not isinstance(envelope, dict) or set(envelope) != {'limit_nm', 'source'}:
            raise ValueError('Effort envelope needs six joint limits and their source')
        limits = np.asarray(envelope['limit_nm'], dtype=float)
        if (limits.shape != (6,) or not np.isfinite(limits).all() or np.any(limits <= 0)
                or not isinstance(envelope['source'], str) or not 1 <= len(envelope['source'].strip()) <= 1000):
            raise ValueError('Invalid effort envelope or missing source')
        result['effort_envelope'] = {'limit_nm': limits.tolist(), 'source': envelope['source']}
    return result


def identity(scene):
    return hashlib.sha256(json.dumps({'scene': scene, 'assets': CATALOGUE['revision']},
                                    sort_keys=True, allow_nan=False).encode()).hexdigest()


def carried_load(scene):
    if not scene or scene['attachment'] == 'docked':
        return None
    return deepcopy(scene['loads'].get(scene['configuration']))


def require_carried_load(scene):
    load = carried_load(scene)
    if scene and scene['attachment'] == 'attached' and load is None:
        raise ValueError('Attached assembly mass, COM and inertia are unknown; enter sourced load properties before dynamics analysis')
    return load


def tool_context(tool, scene=None):
    if tool not in ('wingman', 'gripper'):
        raise ValueError('Unknown tool')
    scene = tool_scene(scene, tool)
    if scene:
        scene['loads'] = {scene['configuration']: scene['loads'].get(scene['configuration'])} if scene['attachment'] == 'attached' else {}
    return {'tool': tool, 'tool_scene': scene}


def validate_context(raw):
    if not isinstance(raw, dict) or set(raw) != {'tool', 'tool_scene'}:
        raise ValueError('Pose requires its saved tool and load model')
    return tool_context(raw['tool'], raw['tool_scene'])


def installed_tool(context):
    """Physical wrist identity, independent of the collision scene snapshot."""
    context = validate_context(context)
    scene = context['tool_scene']
    attached = scene is not None and scene['attachment'] == 'attached'
    return {'tool': context['tool'],
            'configuration': scene['configuration'] if attached else None,
            'load': carried_load(scene),
            'tcp_m': deepcopy(scene['tcp_m']) if attached else None}


def same_installed_tool(a, b):
    return installed_tool(a) == installed_tool(b)


def transfer_scene(before, after):
    """Validate a physical pickup/return, never a mid-air load relabeling."""
    before, after = validate_context(before), validate_context(after)
    if before['tool'] != 'wingman' or after['tool'] != 'wingman':
        raise ValueError('Changing the motor assembly still requires disconnection')
    a, b = before['tool_scene'], after['tool_scene']
    attached_a = a is not None and a['attachment'] == 'attached'
    attached_b = b is not None and b['attachment'] == 'attached'
    if attached_a == attached_b:
        raise ValueError('Return the carried tool at its dock before picking up another tool; load/TCP revisions are not tool transfers')
    carried = a if attached_a else b
    other = b if attached_a else a
    if other and (other['configuration'] != carried['configuration'] or other['dock']['q'] != carried['dock']['q']):
        raise ValueError('A tool transfer must retain the same assembly and fixed holder reference')
    require_carried_load(carried)
    # A pose without a holder snapshot still inherits this fixed collision scene.
    result = deepcopy(carried)
    result['attachment'] = 'attached' if attached_b else 'docked'
    return result


def at_tool_dock(q, scene):
    from .model import coupling_transform
    return np.allclose(coupling_transform(q), coupling_transform(scene['dock']['q']), rtol=0, atol=1e-7)


def plan_tool_scene(plan, seconds, *, support=False):
    """Attachment (W2) by default. The gravity reference can switch separately at W3."""
    scene = plan.get('tool_scene')
    for change in plan.get('tool_changes', []):
        event = change.get('load_transfer', change) if support else change
        if seconds < event['start']:
            break
        scene = change['tool_scene']
    return scene
