"""Read-only allowlist for previously generated analysis views."""
import json
from pathlib import Path
from urllib.parse import quote
from joint_schema import JOINTS, SCHEMA

ANALYSIS = Path(__file__).resolve().parents[2] / '.runtime/analysis'


def saved_assets(root=ANALYSIS):
    root = root.resolve()
    allowed = {}

    def url(relative):
        path = (root / relative).resolve()
        if not path.is_relative_to(root) or not path.is_file():
            return None
        key = '/analysis/' + str(path.relative_to(root))
        allowed[key] = path
        return quote(key, safe='/')

    manifest = {'label_schema': SCHEMA, 'photos': {}, 'plots': {}}
    comparison_path = root / 'j2-j4/comparison/comparison-data.json'
    comparison = {p['name']: p for p in json.loads(comparison_path.read_text())['photos']} if comparison_path.exists() else {}
    source = root / 'bolt-patterns/review/source-metadata.json'
    if source.exists():
        for p in json.loads(source.read_text()):
            stem = Path(p['name']).stem
            manifest['photos'][p['id']] = dict(name=p['name'], closeup={
                j: url(f'j2-j4/shared-plane/closeups-5x/{stem}-{j}-closeup-5x.png')
                for j in JOINTS},
                whole=None, boundaries=url(f'j2-j4/comparison/{stem}-separate-boundaries.png'))
            data = comparison.get(p['name'], {})
            manifest['photos'][p['id']]['fits'] = data.get('details', {})
            manifest['photos'][p['id']]['projective'] = data.get('rectifications', {}).get('shared_projective', {}).get('H')
            url('bolt-patterns/review/' + Path(p['image']).name)
    for key, directory in [('all', 'aligned-plots'), ('one', 'outlier-sensitivity/remove-1-n6'), ('two', 'outlier-sensitivity/remove-2-n5')]:
        manifest['plots'][key] = {name: url(f'j2-j4/shared-plane/{directory}/{name}.png')
            for name in ('joint-xy-by-image', 'joint-position-clusters', 'joint-and-line-angles', 'link-slopes')}
    stages_path = root / 'j2-j4/shared-plane/outlier-sensitivity/analysis.json'
    manifest['exclusions'] = [s['excluded'] for s in json.loads(stages_path.read_text())['stages']] if stages_path.exists() else []
    manifest['comparison'] = url('j2-j4/comparison/index.html')
    return manifest, allowed
