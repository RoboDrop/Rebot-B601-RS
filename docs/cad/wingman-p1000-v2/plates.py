"""MK3S 1:1 fit coupons and non-overlapping, un-sliced 3MF plates. Units mm."""
from compact import *
from zipfile import ZipFile
from itertools import combinations

def coupons():
    dst=ROOT/'fit';dst.mkdir(exist_ok=True)
    u=P['estimate_body_start'];v=P['estimate_body_end']
    rr=P['estimate_handle_diameter']/2+.7
    t=P['estimate_seated_rim_x'];w=t+2
    # Axis z=0. Mouths face upward with the handle datum at the right.
    tray=B(-133,3,-14,14,-16,-13.8).fuse(B(0,3,-14,14,-15,3))
    for a,b,q in [(w,w+6.1,P['ring_id']/2),(w+6.1,w+14,6.1),(u-3,u,6.5),(u,u+8,rr),(v-8,v,rr),(v,v+3,7.5)]:
        tray=tray.fuse(B(a,b,-14,14,-15,0).cut(X(a-1,b+1,q)))
    tray=tray.cut(B(t-.45,t+.45,-15,15,-14.65,-11))
    # Vertical bores. Use the narrow end first on the plastic cone only.
    rings=B(0,51,0,16,0,6.1)
    for i in range(3):
        x=8.5+17*i
        rings=rings.cut(Z(-1,8,P['ring_id']/2+.2*(i-1),x,8))
        for j in range(i+1):
            rings=rings.cut(B(x-2+j*2,x-1+j*2,-1,1.4,-1,8))
    for name,s in [('cradle',tray),('bores',rings)]:
        s=s.clean()
        assert s.isValid() and len(s.Solids())==1
        s.exportStl(str(dst/(name+'.stl')),tolerance=.03,angularTolerance=.10,relative=False)
        assert tm.load_mesh(dst/(name+'.stl')).is_volume

def plate(dst,layout):
    scene=tm.Scene()
    for f,x,y in layout:
        m=tm.load_mesh(ROOT/(f+'.stl'))
        m.apply_translation([x-m.bounds.mean(axis=0)[0],y-m.bounds.mean(axis=0)[1],-m.bounds[0,2]])
        m.units='mm'
        scene.add_geometry(m,node_name=f.split('/')[1],geom_name=f.split('/')[1])
    file=ROOT/(dst+'.3mf')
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
if __name__=='__main__':
    coupons()
    plate('01_fit_MK3S',[('print/01_coupler',47,104),('fit/cradle',165,81),('fit/bores',161,127)])
    plate('02_shell_MK3S',[('print/02_upper',125,60),('print/03_lower',125,149)])
    plate('03_drive_MK3S',[('print/04_motor_seat',60,70),('print/05_pusher',121,70),
                           ('print/06_rocker',172,70),('print/07_eject_fork',125,141)])
