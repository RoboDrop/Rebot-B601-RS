"""Lay the three unpowered fit-check prints onto a MK3S bed. Geometry only."""
from pathlib import Path
from zipfile import ZipFile
import trimesh as tm
from itertools import combinations
P=Path(__file__).resolve().parent
scene=tm.Scene()
boxes=[]
for f,xy in (('print/01_flange',(80,105)),('gauges/gauge_nose',(168,69)),('gauges/gauge_drive',(168,140))):
    m=tm.load_mesh(P/(f+'.stl'))
    m.apply_translation([xy[0]-m.bounds.mean(axis=0)[0],xy[1]-m.bounds.mean(axis=0)[1],-m.bounds[0,2]])
    m.units='mm'
    scene.add_geometry(m,node_name=f.split('/')[1],geom_name=f.split('/')[1])
file=P/'first_fit_MK3S.3mf'
scene.export(file)
with ZipFile(file) as z:assert z.testzip() is None
new=tm.load_scene(file)
assert len(new.geometry)==3
for m in new.geometry.values():
    print(m.bounds,m.is_volume)
    assert m.is_volume and min(m.bounds[0])>=-1e-5 and m.bounds[1,0]<250 and m.bounds[1,1]<210
    boxes.append(m.bounds)
for a,b in combinations(boxes,2):
    assert max(max(a[0]-b[1]),max(b[0]-a[1]))>=8
