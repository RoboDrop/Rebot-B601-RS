"""MK3S 1:1 fit coupons and non-overlapping, un-sliced 3MF plates. Units mm."""
from compact import *
from zipfile import ZipFile
from itertools import combinations

def coupons():
    dst=ROOT/'fit';dst.mkdir(exist_ok=True)
    # Print-in-place datum for unloaded measurements, hook upward, ejector down.
    jig=B(px-157,px+3,-20,20,-34,-31.5).fuse(B(px,px+3,-9,9,-33,4))
    for x,r in seat:
        jig=jig.fuse(B(x-7,x+7,-20,20,-33,0).cut(X(x-8,x+8,r+P['radial_shim_space']),B(x-8,x+8,-8,8,-25,2)))
    for n in range(0,156,5):
        x=px-n
        jig=jig.cut(B(x-.36,x+.36,-21,-14 if n%10==0 else -17,-32.35,-1))
    # Low witness step behind the ejector, 1.5 mm from assumed contact face.
    jig=jig.fuse(B(ex+gap,ex+gap+5,-6,6,-33,-ez+4))
    # Nominal bearing pocket, rod slip hole and both insert bores.
    fit=roundbox(0,55,0,16,0,14,2,'|Z')
    for x,r in [(9,4.07),(23,2.08),(35,2.1),(47,2.85)]:
        fit=fit.cut(Z(-1,15,r,x,8))
    fit=fit.cut(B(-1,2,6,10,-1,15))
    # Full-scale unpowered outline. Turn it over to put the frame on the table side.
    gauge=B(-63,161,-47,47,0,2.5).cut(B(-59,157,-43,43,-1,4))
    gauge=gauge.fuse(B(-61,159,-5,5,0,2.5),B(-6,6,-45,45,0,2.5),
                     B(108,114,-45,45,0,2.5),roundbox(-29,29,-7.4,7.4,0,22,6,'|Z'))
    for x in (-18,18):
        gauge=gauge.cut(Z(-1,23,2.25,x),Z(-1,3,4.4,x))
    for name,solid in [('handle_datum',jig),('bores',fit),('park_outline',gauge)]:
        solid=solid.clean()
        assert solid.isValid() and len(solid.Solids())==1
        solid=solid.translate((0,0,-solid.BoundingBox().zmin))
        solid.exportStl(str(dst/(name+'.stl')),tolerance=.03,angularTolerance=.10,relative=False)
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
    plate('01_fit_MK3S',[('print/01_coupler',68,134),('fit/handle_datum',125,55),('fit/bores',167,134)])
    plate('01b_park_MK3S',[('fit/park_outline',125,105)])
    plate('02_upper_MK3S',[('print/02_upper',125,105)])
    plate('03_lower_MK3S',[('print/03_lower',125,105)])
    plate('04_drive_MK3S',[('print/04_plunger_frame',65,60),('print/05_plunger_slide',56,144),
                           ('print/06_eject_frame',166,60),('print/07_eject_slide',159,144)])
