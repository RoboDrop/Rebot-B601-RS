"""V3. X toward plunger, Z down. Internal dimensions relative to main axis.
Public STEP coordinates use the metal mounting face as origin. Units mm.
"""
import cadquery as cq
import trimesh as tm
from pathlib import Path
import math,json
ROOT=Path(__file__).resolve().parent
P=json.loads((ROOT/'compact.json').read_text())
yaw=P['yaw_deg']
parts={}; refs={}; poses={}; paint={}
axis=84
def B(a,b,c,d,e,f):return cq.Solid.makeBox(b-a,d-c,f-e,(a,c,e))
def X(a,b,r,y=0,z=0):return cq.Solid.makeCylinder(r,b-a,(a,y,z),(1,0,0))
def Y(a,b,r,x,z):return cq.Solid.makeCylinder(r,b-a,(x,a,z),(0,1,0))
def Z(a,b,r,x=0,y=0):return cq.Solid.makeCylinder(r,b-a,(x,y,a))
def R(shape,yaw):return shape.rotate((0,0,0),(0,0,1),yaw)
def roundbox(a,b,c,d,e,f,r,direction=None):
    t=cq.Workplane(obj=B(a,b,c,d,e,f))
    return t.edges(direction).fillet(r).val() if direction else t.edges().fillet(r).val()
def down(s):return s.translate((0,0,axis))
def add(n,s,col='shell',orient='z'):
    s=s.clean()
    assert s.isValid() and len(s.Solids())==1, (n,s.isValid(),len(s.Solids()))
    parts[n]=down(s); paint[n]=col; poses[n]=orient
def ref(n,s,col='metal'):refs[n]=(down(s),col)
def bolts():
    for a in [45,135,225,315]:
        a=math.radians(a-yaw)
        yield 25*math.cos(a),25*math.sin(a)
def flange():
    p=Z(0,10,34).fuse(Z(-2.1,0,15.6),cq.Solid.makeCone(15.2,15.6,.4,(0,0,-2.5)),
        roundbox(-29,29,-7.4,7.4,9,24,6,'|Z'))
    p=p.cut(*(Z(-3,22,3.35,x,y) for x,y in bolts()),R(Z(-.1,5.5,3.2,0,-25),-yaw))
    for x in (-18,18):p=p.cut(Z(15,25,2.85,x))
    add('01_coupler',p.translate((0,0,-axis)),'ink','-z')
px=125
py=18
ex=px-P['estimate_eject_button_setback']
ez=P['estimate_eject_button_drop']
hook=px-P['estimate_hook_back_from_button']
seat=[(px-s,d/2) for s,d in zip(P['estimate_seat_centers_from_button'],P['estimate_seat_diameters'])]
gap=1.5
my=-17.5
mz=16.5
def flip(s,upper):return s.mirror('XY') if upper else s
def fasteners(x):
    for xx in [x-27,x+12]:
        for y in (-35.5,.5):yield xx,y

def case():
    full=roundbox(-63,161,-47,47,-38,38,9)
    core=roundbox(-60.5,158.5,-44.5,44.5,-35.5,35.5,6.5)
    lip=roundbox(-62.2,160.2,-46.2,46.2,-2,2,8.2,'|Z')
    wall=full.cut(core,B(-70,166,-52,52,-1,1).cut(lip))
    lid=wall.intersect(B(-70,166,-52,52,-45,0))
    base=wall.intersect(B(-70,166,-52,52,0,45))
    def outline(w,d,h,r):
        return min(roundbox(-w/2,w/2,-d/2,d/2,h,h+1,r,'|Z').Faces(),key=lambda f:f.Center().z).outerWire()
    neck=cq.Solid.makeLoft([outline(58,14.8,-60,6),outline(62,19,-51,7),outline(78,34,-37,12)])
    lid=lid.fuse(neck)
    for x in (-18,18):
        lid=lid.cut(Z(-62,-34,2.25,x),Z(-41,-30,4.4,x))
    lid=lid.cut(Z(-45,-33,3.3,0,-23))
    # Saddles bear only on the fixed plastic grip. Clearance under the ejector.
    for x,r in seat:
        b=B(x-7,x+7,-1,45,-21,21).cut(X(x-8,x+8,r+P['radial_shim_space'],py),B(x-8,x+8,py-8,py+8,7,22))
        b=b.fuse(B(x-7,x+7,1,30,19,36),B(x-7,x+7,30,39,-36,36).cut(X(x-8,x+8,r+P['radial_shim_space'],py)))
        lid=lid.fuse(b.intersect(B(-70,166,-52,52,-45,0)))
        base=base.fuse(b.intersect(B(-70,166,-52,52,0,45)))
    lid=lid.fuse(B(hook,hook+9,10,26,-36,-14))
    # Driver modules bolt in from the outside of each half. Recessed heads.
    for x,y in fasteners(px):
        lid=lid.fuse(Z(-36,-33,4.2,x,y)).cut(Z(-42,-32,1.8,x,y),Z(-40,-36,3.45,x,y))
    for x,y in fasteners(ex):
        base=base.fuse(Z(33,36,4.2,x,y)).cut(Z(32,42,1.8,x,y),Z(36,40,3.45,x,y))
    for x,y in [(-49,-41),(22,-41),(155.5,-20),(-48,41),(20,41),(82,41),(138,41)]:
        lid=lid.fuse(Z(-20,0,4.4,x,y)).cut(Z(-8,1,2.1,x,y))
        base=base.fuse(Z(0,20,4.4,x,y)).cut(Z(-1,40,1.75,x,y),Z(17,40,3.45,x,y))
    # Openwork above each motor on the arm side.
    for select,mid in enumerate([px-58,ex-58]):
        for n in range(-2,3):
            slot=roundbox(-1.2,1.2,-50,-43,-7,7,1.1,'|Y').rotate((0,0,0),(0,1,0),-24).translate((mid+6*n,0,16 if select else -16))
            if select:base=base.cut(slot)
            else:lid=lid.cut(slot)
    # Passive ventilation opposite the motor ports, outside the clamp stations.
    for x in range(100,125,6):
        lid=lid.cut(roundbox(-1.1,1.1,43,50,-6,6,1.05,'|Y').rotate((0,0,0),(0,1,0),-25).translate((x,0,-14)))
    for t in index():
        lid=lid.cut(t)
    hole=X(-67,-55,12,py)
    add('02_upper',lid.cut(hole),'shell','z')
    add('03_lower',base.cut(hole),'ink','-z')
def index():
    for i in range(3):
        yield roundbox(-1.6,1.6,46,48,-6,6,1.5,'|Y').rotate((0,0,0),(0,1,0),-25).translate((-45+6*i,0,-14))

def cassette(pl):
    # Build in the lower half, reflect one cassette for the upper.
    x=px if pl else ex
    tag='P' if pl else 'E'
    key='04_plunger' if pl else '06_eject'
    goal=x+gap
    f=x-41
    def face(a,b):return B(a,b,-41.8,7.5,1.4,33)
    frame=face(f,f+5).fuse(face(x+21,x+26),B(f,x+26,-41.8,7.5,26,33))
    frame=frame.cut(X(f-1,x+28,17.45,py),X(f-1,f+6,11.4,my,mz))
    for a,b in fasteners(x):
        frame=frame.cut(Z(26.7,34,2.1,a,b))
    for sign in (-1,1):
        for j in (-1,1):
            y=my+sign*11.5
            h=mz+j*11.5
            frame=frame.cut(X(f-2,f+6,1.48,y,h),X(f+5,x+29,2.8,y,h))
    s=roundbox(goal,goal+16,-41.8,7.5,10,23,1.1,'|X')
    for j,y in enumerate((my-19,my+19)):
        frame=frame.cut(X(x-51,x+28,2.08,y,mz))
        s=s.cut(X(goal-1,goal+17,4.07,y,mz))
        ref(tag+'_rod'+str(j),flip(X(x-49,x+26,2,y,mz),pl))
        sleeve=X(goal+2,goal+14,4,y,mz).cut(X(goal+1,goal+15,2.01,y,mz))
        ref(tag+'_bearing'+str(j),flip(sleeve,pl),'slate')
    add(key+'_frame',flip(frame,pl),'slate','z' if pl else '-z')
    s=s.cut(X(goal-1,goal+12,2.6,my,mz),Z(9,17,1.25,goal+8,my),Z(20.9,24,1.6,goal+8,-10))
    s=s.cut(X(goal-1,goal+18,17.2,py))
    if pl:
        s=s.fuse(B(goal,goal+16,4,24,10,23),B(goal,goal+14,11,24,-5,13))
    else:
        s=s.fuse(B(goal,goal+16,4,24,ez-5,min(25.5,ez+5)))
    s=s.cut(X(goal-1,goal+17,4.07,my+19,mz))
    add('05_plunger_slide' if pl else '07_eject_slide',flip(s,pl),'turquoise' if pl else 'orange','x')
    motor=roundbox(f-34,f,my-14.1,my+14.1,mz-14.1,mz+14.1,2,'|X')
    motor=motor.fuse(X(f,f+2,11,my,mz)).cut(X(f-35,f+3,2.52,my,mz))
    ref(tag+'_motor',flip(motor,pl),'motor')
    ref(tag+'_screw',flip(X(goal-88,goal+12,2.5,my,mz),pl))
    ref(tag+'_home',flip(B(goal+6,goal+10,-12,-8,24,25.9),pl),'board')
def donor():
    (a,r),(b,q)=seat
    start=px-P['estimate_length']
    rear=hook-7
    handle=X(a-16,a+8,r,py).fuse(cq.Solid.makeCone(r,q,b-a-16,(a+8,py,0),(1,0,0)),X(b-8,rear,q,py))
    handle=handle.fuse(B(hook-14,hook,11,25,-26,-9),X(a-33,a-16,10,py))
    handle=handle.cut(X(rear-26,rear+1,4.8,py))
    ref('ONiLAB_grip_envelope',handle,'slate')
    ref('cone',X(start,a-33,4,py).fuse(X(start+19,a-33,5,py)),'shell')
    ref('P_button',X(px-5,px,8,py).fuse(X(rear,px-5,4.2,py)),'turquoise')
    ref('E_button',B(ex-12,ex,py-6,py+6,ez-5,ez+5),'orange')
    ref('E_collar',X(start+18,a-33,8,py).cut(X(start+17,a-32,5.5,py)),'turquoise')
    ref('logic_space',B(-56,12,-35,-6,-32,-12),'board')
    ref('power_space',B(-56,-19,-35,0,7,31),'board')
def design():
    parts.clear();refs.clear();flange();case();cassette(True);cassette(False);donor()
def for_print(n,s):
    p=poses[n]
    if p!='z':
        ax,ang={'-z':((1,0,0),180),'x':((0,1,0),-90),'-x':((0,1,0),90)}[p]
        s=s.rotate((0,0,0),ax,ang)
    b=s.BoundingBox()
    return s.translate((-b.xmin,-b.ymin,-b.zmin))
colors={'turquoise':(.03,.63,.61),'ink':(.14,.17,.21),'shell':(.91,.92,.90),'metal':(.6,.66,.71),'slate':(.29,.36,.4),'motor':(.20,.24,.29),'board':(.20,.43,.39),'orange':(.98,.39,.12)}
def export():
    design()
    out=ROOT/'print';out.mkdir(exist_ok=True)
    a=cq.Assembly(name='W1000')
    for n,s in parts.items():
        print(n,round(s.Volume()/1000,2),flush=True)
        s.exportStep(str(out/(n+'.step')))
        for_print(n,s).exportStl(str(out/(n+'.stl')),tolerance=.045,angularTolerance=.10,relative=False)
        path=out/(n+'.stl')
        mesh=tm.load_mesh(path)
        # OCCT tessellates spherical poles with redundant zero-area facets.
        mesh.update_faces(mesh.nondegenerate_faces())
        assert mesh.is_volume and mesh.body_count==1, n
        mesh.export(path)
        a.add(s,name=n,color=cq.Color(*colors[paint[n]]))
    for n,(s,c) in refs.items():a.add(s,name='REF_'+n,color=cq.Color(*colors[c]))
    a.export(str(ROOT/'compact.step'))
if __name__=='__main__':export()
