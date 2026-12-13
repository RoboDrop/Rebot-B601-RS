"""Separate MM objects in arranged bed coordinates. Optionally export scratch STLs to slice."""
from pathlib import Path
import trimesh as tm
from zipfile import ZipFile
from itertools import combinations
import sys
ROOT=Path(__file__).resolve().parents[1]
DIR=ROOT/'MK3S'
DIR.mkdir(exist_ok=True)
plates={
 '01_receiver':[('03_receiver',43,105),('06_finger',131,105),('05_ram',211,105)],
 '02_structure':[('02_spine',125,59),('01_mount',89,150),('04_bridge',164,150)],
 '03_cover':[('07_cover',125,105)]}
def plate(dst,layout):
    scene=tm.Scene()
    for n,x,y in layout:
        m=tm.load_mesh(ROOT/'parts'/(n+'.stl'))
        m.apply_translation([x-m.bounds.mean(axis=0)[0],y-m.bounds.mean(axis=0)[1],-m.bounds[0,2]])
        m.units='mm'
        scene.add_geometry(m,node_name=n,geom_name=n)
    file=DIR/(dst+'.3mf')
    scene.export(file)
    with ZipFile(file) as z:assert z.testzip() is None
    new=tm.load_scene(file)
    assert len(new.geometry)==len(layout)
    boxes=[]
    for n in new.graph.nodes_geometry:
        t,k=new.graph[n]
        m=new.geometry[k].copy().apply_transform(t)
        assert m.is_volume and abs(m.bounds[0,2])<.001
        assert min(m.bounds[0,:2])>=8 and m.bounds[1,0]<=242 and m.bounds[1,1]<=202
        boxes.append(m.bounds)
    for a,b in combinations(boxes,2):
        assert max(max(a[0]-b[1]),max(b[0]-a[1]))>=8
    print(dst,len(boxes),'solids')
    if len(sys.argv)==2:new.to_geometry().apply_translation([-125,-105,0]).export(Path(sys.argv[1])/(dst+'.stl'))
if __name__=='__main__':
    for name,layout in plates.items():plate(name,layout)
    have=[f for l in plates.values() for f,x,y in l]
    assert len(have)==len(set(have)) and set(have)==set(p.stem for p in (ROOT/'parts').glob('*.stl'))
