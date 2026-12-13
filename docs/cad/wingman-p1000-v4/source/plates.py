from build import *
from zipfile import ZipFile
from itertools import combinations
DIR=ROOT/'MK3S'
DIR.mkdir(exist_ok=True)
def plate(dst,layout):
    scene=tm.Scene()
    for f,x,y in layout:
        m=tm.load_mesh(ROOT/(f+'.stl'))
        if any(k in f for k in ('D_nose','E_tail')):m.apply_transform(tm.transformations.rotation_matrix(np.pi/2,[0,0,1]))
        m.apply_translation([x-m.bounds.mean(axis=0)[0],y-m.bounds.mean(axis=0)[1],-m.bounds[0,2]])
        m.units='mm'
        scene.add_geometry(m,node_name=f.split('/')[1],geom_name=f.split('/')[1])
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

plates={
'00_CHECK_DONOR':[('checks/B_handle_datum',125,85),('checks/A_bores',125,141)],
'01_MOUNT':[('parts/01_flange',49,67),('parts/04_saddle_front',110,66),('parts/04_saddle_rear',146,66),('parts/05_cap_front',181,66),('parts/05_cap_rear',216,66),('parts/02_neck',128,142)],
'02_PARK_CHECK':[('checks/C_park_rim',125,56.5),('checks/D_nose_blade',65,156),('checks/E_tail_blade',184,156)],
'03_CHASSIS':[('parts/03_deck',125,61),('parts/06_hook_front',49,155),('parts/07_hook_rear',81,155),('parts/11_carrier',160,155)],
'04_DRIVES':[('parts/08_drive_cage',72,105),('parts/09_plunger',145,105),('parts/10_ejector',194,105)],
'05_COVER':[('parts/12_guard',125,105)]}
if __name__=='__main__':
    for name,layout in plates.items():plate(name,layout)
    need=set(p.stem for k in ('parts','checks') for p in (ROOT/k).glob('*.stl'))
    have=[f.split('/')[-1] for l in plates.values() for f,x,y in l]
    assert len(have)==len(set(have)) and set(have)==need
