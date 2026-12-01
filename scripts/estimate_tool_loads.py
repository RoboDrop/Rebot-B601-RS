"""Offline CAD estimates; run with .runtime/cad-venv/bin/python. Never imported live."""
from pathlib import Path
import hashlib
import json
import numpy as np
from scipy.ndimage import binary_erosion
import trimesh

ROOT = Path(__file__).resolve().parents[1]
ASSETS = ROOT / 'public/robot/tools/wingman/attachments'


def solid(part, mass):
    mesh = trimesh.load_mesh(ASSETS / f'{part}.stl')
    # Supplier CAD may contain intersecting subcomponents. Signed-volume
    # integrals are only a uniform material surrogate, not internal construction.
    return mass, mesh.center_mass, mesh.moment_inertia * mass / mesh.volume


def printed(part):
    mesh = trimesh.load_mesh(ASSETS / f'{part}.stl')
    pitch = .0006
    vox = mesh.voxelized(pitch).fill()
    occupied = vox.matrix
    # Assumed six 0.4 mm walls, eight 0.15 mm caps; build axis = coupling Z.
    interior = binary_erosion(occupied, structure=np.ones((9, 9, 5), dtype=bool))
    points = vox.points
    weights = np.where(interior[tuple(vox.sparse_indices.T)], .2, 1.)
    masses = weights * pitch**3 * 1240.  # Assumed PLA density kg/m³.
    mass = masses.sum()
    com = np.average(points, axis=0, weights=masses)
    r = points - com
    second = (r.T * masses) @ r
    inertia = np.eye(3)*np.trace(second) - second + np.eye(3)*mass*pitch**2/6
    return mass, com, inertia


def combine(parts, source):
    mass = sum(p[0] for p in parts)
    com = sum(m*c for m, c, _ in parts)/mass
    inertia = sum(i + m*(np.dot(c-com, c-com)*np.eye(3)-np.outer(c-com, c-com)) for m,c,i in parts)
    return dict(mass_kg=float(mass), com_m=com.tolist(), inertia_kg_m2=inertia.tolist(), source=source)


def main():
    parts = {name: printed(name) for name in ('saddle', 'cradle')}
    parts['tool_side'] = solid('tool_side', .156)
    parts['pipette'] = solid('pipette', .200)
    # Small hardware allowance at the harness center; a 30 mm cube surrogate.
    center = (parts['saddle'][1] + parts['cradle'][1])/2
    parts['fasteners_liners'] = (.012, center, np.eye(3)*.012*.03**2/6)
    source = ('Estimate 2026-11-30: Wingman tool side 156 g (TripleA datasheet); '
              'CAD uniform-volume COM/inertia. INTEGRA VIAFLO single-channel assumed, '
              'complete pipette 200 g guessed (not a published specification). '
              'PLA 1240 kg/m³, 20% infill, assumed 6 x 0.4 mm walls and 8 x 0.15 mm caps; '
              '0.6 mm voxels, coupling-Z print axis. 12 g fasteners/liners allowance. '
              'No disposable tip or liquid. See docs/hardware/wingman-tool-load-estimates-2026-11-30.json.')
    result = {'schema': 1, 'loads': {
        'adapter': combine([parts['tool_side']], 'Estimate: TripleA Wingman tool side 156 g; uniform supplier CAD volume for COM/inertia. No printed harness. See docs/hardware/wingman-tool-load-estimates-2026-11-30.json.'),
        'pipette': combine(list(parts.values()), source)}}
    (ASSETS / 'load_estimates.json').write_text(json.dumps(result, indent=2)+'\n')
    evidence = {**result, 'sources': {
        'wingman': 'https://triplea-robotics.com/wp-content/uploads/TripleA-robotics_WINGMAN_Brochure_Datasheet_WM1-P-.pdf',
        'pipette_family': 'https://www.integra-biosciences.com/sites/default/files/documents/Product_Description_VIAFLO_2022.pdf',
        'pipette_manual': 'https://www.integra-biosciences.com/sites/default/files/900-00002-00_V05_OI_VIAFLO_Pipettes_EN.pdf'},
        'limitations': ['Exact pipette SKU is unidentified; 200 g is an engineering guess, not manufacturer weight.',
            'Interior electronics/battery distribution, print orientation, fasteners, liners and shell settings are unmeasured.',
            'PLA at 20% infill supplied by the user; density and shell settings assumed.',
            'Tool side CAD uses uniform density; stock internal parts are not modeled individually.',
            'Existing robot-side/wrist mass stays in the base profile and is not added here.',
            'Holder is stationary and never included in carried mass. No fitted disposable tip or liquid.'],
        'parts': {key: combine([value], 'CAD estimate') for key, value in parts.items()},
        'mesh_sha256': {key: hashlib.sha256((ASSETS/f'{key}.stl').read_bytes()).hexdigest()
                        for key in ('tool_side','saddle','cradle','pipette')}}
    (ROOT/'docs/hardware/wingman-tool-load-estimates-2026-11-30.json').write_text(json.dumps(evidence, indent=2)+'\n')
    print(json.dumps({k: v['mass_kg'] for k,v in result['loads'].items()}))


if __name__ == '__main__':
    main()
