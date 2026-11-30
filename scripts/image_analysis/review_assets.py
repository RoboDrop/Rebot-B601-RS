"""Read-only allowlist for previously generated analysis views."""
import json
from pathlib import Path
from urllib.parse import quote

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

    manifest = {'photos': {}, 'plots': {}}
    comparison_path = root / 'bolt-boundaries/comparison/comparison-data.json'
    comparison = {p['name']: p for p in json.loads(comparison_path.read_text())['photos']} if comparison_path.exists() else {}
    source = root / 'bolt-patterns/review/source-metadata.json'
    if source.exists():
        for p in json.loads(source.read_text()):
            stem = Path(p['name']).stem
            manifest['photos'][p['id']] = dict(name=p['name'], closeup={
                j: url(f'bolt-boundaries/shared-plane/closeups-5x/{stem}-{j}-closeup-5x.png')
                for j in ('J2', 'J3', 'J4', 'J5')},
                whole=url(f'bolt-boundaries/shared-plane/overlays/{stem}-before-after.png'),
                boundaries=url(f'bolt-boundaries/comparison/{stem}-separate-boundaries.png'))
            data = comparison.get(p['name'], {})
            manifest['photos'][p['id']]['fits'] = data.get('details', {})
            manifest['photos'][p['id']]['projective'] = data.get('rectifications', {}).get('shared_projective', {}).get('H')
            url('bolt-patterns/review/' + Path(p['image']).name)
    for key, directory in [('all', 'aligned-plots'), ('one', 'outlier-sensitivity/remove-1-n6'), ('two', 'outlier-sensitivity/remove-2-n5')]:
        manifest['plots'][key] = {name: url(f'bolt-boundaries/shared-plane/{directory}/{name}.png')
            for name in ('joint-xy-by-image', 'joint-position-clusters', 'joint-and-line-angles', 'link-slopes')}
    manifest['comparison'] = url('bolt-boundaries/comparison/index.html')
    return manifest, allowed
