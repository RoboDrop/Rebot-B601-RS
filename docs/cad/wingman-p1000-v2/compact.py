"""V2. X toward motor, Z down. Internal dimensions relative to main axis.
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
axis=72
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
        roundbox(-29,29,-7.4,7.4,9,20,6,'|Z'))
    p=p.cut(*(Z(-3,22,3.35,x,y) for x,y in bolts()),R(Z(-.1,5.5,3.2,0,-25),-yaw))
    for x in (-18,18):p=p.cut(Z(11,21,2.85,x))
    add('01_coupler',p.translate((0,0,-axis)),'ink','-z')
def case():
    # Two shells, solid external rails for clamp screws and a captured bearing block.
    full=roundbox(-101,121,-29,29,-30,30,13)
    core=roundbox(-98,118,-26.5,26.5,-27.5,27.5,10.5)
    wall=full.cut(core)
    # Small reveal at the horizontal seam. No cosmetic gap into the cavity.
    lip=roundbox(-100.2,120.2,-28.2,28.2,-2,2,12,'|Z')
    wall=wall.cut(B(-110,125,-35,35,-1.05,1.05).cut(lip))
    lid=wall.intersect(B(-110,130,-40,40,-40,0))
    base=wall.intersect(B(-110,130,-40,40,0,40))
    # Crown tapers toward the flange.
    def profile(width,height,h,r):
        return roundbox(-width/2,width/2,-height/2,height/2,h,h+1,r,'|Z').Faces()
    def outline(w,d,h,r):
        return min(profile(w,d,h,r),key=lambda f:f.Center().z).outerWire()
    neck=cq.Solid.makeLoft([outline(58,14.8,-52,6),outline(62,19,-43,7),outline(78,34,-29,12)],ruled=False)
    lid=lid.fuse(neck)
    for x in (-18,18):
        lid=lid.cut(Z(-55,-24,2.25,x),Z(-33,-23,4.4,x))
    # M8 pigtail entry toward the arm. Heat-set bosses for M3 from the underside.
    lid=lid.cut(Z(-44,-24,3.3,0,-18.5))
    for x in (-81,-35,59,101):
        for y in (-22.8,22.8):
            lid=lid.fuse(Z(-21,0,4.4,x,y)).cut(Z(-7,.2,2.1,x,y),Z(-11,-6,1.7,x,y))
            base=base.fuse(Z(0,20,4.4,x,y)).cut(Z(-1,32,1.75,x,y),Z(17,32,3.35,x,y))
    # Opposed webs locate a removable motor carrier, away from the ejector.
    for sign in (-1,1):
        y1,y2=(21,28) if sign>0 else (-28,-21)
        for x,X1 in ((31.8,34.8),(40.2,43.2)):
            a=B(x,X1,y1,y2,-17,15).cut(X(30,45,2.5,sign*19))
            if x>40:a=a.cut(B(40,45,-23.2,23.2,-6.5,6.5))
            lid=lid.fuse(a.intersect(B(30,45,-29,29,-20,0)))
            base=base.fuse(a.intersect(B(30,45,-29,29,0,16)))
    lid=lid.fuse(B(33,42,-12,12,-28.5,-19.2))
    base=base.fuse(B(33,42,-12,12,17.2,28.5))
    # Pilot saddles capture both ends of the fixed, sleeved body. Leave the button free.
    a=P['estimate_body_start'];b=P['estimate_body_end']; r=P['estimate_handle_diameter']/2
    for u,v,q in [(a-3,a,6.5),(a,a+8,r+.7),(b-8,b,r+.7),(b,b+3,7.5)]:
        h=B(u,v,-26.9,26.9,-13.4,13.4).cut(X(u-1,v+1,q))
        lid=lid.fuse(h.intersect(B(u-1,v+1,-30,30,-15,0)))
        base=base.fuse(h.intersect(B(u-1,v+1,-30,30,0,15)))
    # Ventilation at motor. Short, diagonal louvers through both flanks above the motor.
    for i in range(5):
        slot=roundbox(-1.05,1.05,-34,34,-5,5,1,'|Y').rotate((0,0,0),(0,1,0),-24).translate((66+6*i,0,-10))
        lid=lid.cut(slot)
    # Work side retains only a recessed three-stripe index on each cheek.
    for i in range(3):
        t=roundbox(-1.45,1.45,-31,31,-4.7,4.7,1.35,'|Y').rotate((0,0,0),(0,1,0),-24).translate((-78+5*i,0,-10))
        lid=lid.cut(t.cut(B(-100,0,-28,28,-20,0)))
    # Open guide lands. Removable M2 washers retain the runner.
    for y1,y2 in [(-20,-17.3),(-8.7,-6.8)]:
        for x,x2 in [(-70,-58),(-45,-39),(-13,3)]:
            base=base.fuse(B(x,x2,y1,y2,18.65,28))
    for x in (-64,-6):
        base=base.cut(Z(18,26,.82,x,-18.65))
        ref('keeper_'+str(x),Z(18.1,18.65,3,x,-18.65).fuse(Z(16.5,18.2,2,x,-18.65)))
    base=base.fuse(B(-59,-54,-7,1,18,28),B(-17.8,-13,-6,1,18,28))
    base=base.cut(X(-60,-10,1.62,-3,22.5),X(30,46,2,-3,22.5))
    base=base.fuse(Z(25.3,28.5,5,19),B(22.05,27,-16,-10,19,28))
    base=base.cut(Z(24,32,1.28,19))
    # Clear fastener paths through any ribs crossing the bosses.
    for x in (-81,-35,59,101):
        for y in (-22.8,22.8):
            lid=lid.cut(Z(-7,.2,2.1,x,y),Z(-11,-6,1.7,x,y))
            base=base.cut(Z(-1,32,1.75,x,y),Z(17,32,3.35,x,y))
    # Front bushing clearance across both shell halves.
    nose=X(-110,-92,8.4)
    base=base.cut(nose)
    lid=lid.cut(nose)
    add('02_upper',lid,'shell','z')
    add('03_lower',base,'ink','-z')
def drive():
    bridge=roundbox(35,40,-25.9,25.9,-19,17,3,'|X').cut(X(34,41,11.35))
    for sign in (-1,1):
        y=sign*19
        bridge=bridge.fuse(B(39,49,y-3.8,y+3.8,-6,6)).cut(X(34,50,2.07,y))
        for j in (-1,1):bridge=bridge.cut(X(34,41,1.45,sign*11.5,j*11.5))
        ref('rail'+str(sign),X(-26,49,2,y))
    add('04_motor_seat',bridge,'slate','x')
    s=roundbox(2,14,-24,24,-7.5,7.5,1.5,'|X')
    for y in (-19,19):s=s.cut(X(1,15,2.16,y))
    s=s.fuse(B(8,14,8,17,6,20.5)).cut(X(6,15,2.6),Z(0,9,1.25,10),Y(-25,-21.9,1.6,8,0))
    add('05_pusher',s,'orange','x')
    ref('motor',roundbox(40,74,-14.1,14.1,-14.1,14.1,2,'|X').fuse(X(38,40,11)).cut(X(36,76,2.51)),'motor')
    ref('screw',X(6,106,2.5))
    ref('Pico_and_serial_space',B(-89,-21,-12,12,-26.7,-14.3),'board')
    ref('driver_and_buck_space',B(76,114,-17,17,-24,-8),'board')
    ref('home_sensor',B(6,10,-26.4,-24.6,-2,2),'board')
def release():
    # One-way rotary coupling. At rest the two round ends sit at (19,+/-13).
    r=B(16,22,-13,0,19,25).fuse(B(16,22,0,13,21,25),Z(19,25,3,19,-13),Z(15,25,3,19,13),Z(19,25,4.5,19))
    r=r.cut(Z(18,26,1.625,19))
    add('06_rocker',r,'orange')
    ref('pivot',Z(17,28,1.2,19).fuse(Z(16,18.6,2.9,19)),'metal')
    e=B(-85,16,-17,-9,19,26.8).fuse(B(-85,-79,-17,4,5,26),B(-25,-18,-10,1,19,26))
    ring=P['estimate_seated_rim_x']+2
    e=e.fuse(X(ring+6,-79,7.6),X(ring,ring+6,6.1))
    e=e.cut(B(-120,-76,-19,6,24.6,30),X(ring-1,-78,P['ring_id']/2),X(ring+6.1,-78,6.1),X(-26,-17,1.7,-3,22.5))
    add('07_eject_fork',e,'turquoise','-z')
    ref('spring_pin',X(-59,-13,1.5,-3,22.5))
    ref('return_spring_space',X(-54,-25,2.95,-3,22.5).cut(X(-55,-24,1.8,-3,22.5)),'orange')
def donor():
    a=P['estimate_body_start'];b=P['estimate_body_end']
    nose=P['estimate_cone_od_at_ring']/2
    body=X(a,b,P['estimate_handle_diameter']/2).fuse(X(-109,a,5.4),X(-130,-109,nose))
    ref('PMP1000_proxy',body.cut(X(b-20,b+1,3.2)),'slate')
    ref('plunger',X(-3,0,6).fuse(X(b,-3,3)),'orange')
def design():
    parts.clear();refs.clear();flange();case();drive();release();donor()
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
