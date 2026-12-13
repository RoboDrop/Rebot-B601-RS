"""ONiLAB Wingman V4, mm. X from nozzle to rear, Y toward beam, Z down.
Datum = centre of outer metal tool face. Parts are exported in the tool's axes.
No hardware/network calls. See README before changing the mock-up data.
"""
from pathlib import Path
import math,json,sys
import cadquery as cq
import trimesh as tm
import numpy as np
SRC=Path(__file__).resolve().parent
ROOT=SRC.parent
P=json.loads((SRC/'design.json').read_text())
parts={};refs={};poses={};paint={};tests={}
yaw=P['yaw_deg']
d3=P['heatset_M3_bore']/2;d4=P['heatset_M4_bore']/2
px=P['free_face_X'];py=19;az=87;my=-19
ex=px-P['eject_setback'];ez=az+P['eject_axis_drop']
g=P['gap'];hook=px-P['hook_setback']
stations=P['grip_centres_X'];gr= P['reference_grip_radius']
ys=(.5,37.5); rods=(-37,-1)
goals=(px+g,93)
zs=(71,103)
mounts=[(66,-45.5),(124,-45.5),(132,-19)]
covers=[(-69,36),(-69,-.5),(6,-45),(8,37.5),(110,37.5),(133,36),(137,14)]
caseboard=[(-74,-44.5),(-28,-44.5),(-74,-10.5),(-28,-10.5)]
colors={'ink':(.115,.164,.211),'shell':(.87,.90,.92),'slate':(.295,.384,.449),
        'aqua':(.035,.645,.65),'amber':(.992,.473,.178),'metal':(.69,.73,.77),
        'motor':(.17,.2,.245),'green':(.11,.40,.31),'blue':(.18,.48,.71),'grip':(.72,.79,.82)}
def B(a,b,c,d,e,f):return cq.Solid.makeBox(b-a,d-c,f-e,(a,c,e))
def X(a,b,r,y,z):return cq.Solid.makeCylinder(r,b-a,(a,y,z),(1,0,0))
def Y(a,b,r,x,z):return cq.Solid.makeCylinder(r,b-a,(x,a,z),(0,1,0))
def Z(a,b,r,x=0,y=0):return cq.Solid.makeCylinder(r,b-a,(x,y,a))
def R(o,a):return o.rotate((0,0,0),(0,0,1),a)
def box(a,b,c,d,e,f,r=2,edge='|Z'):
    return cq.Workplane(obj=B(a,b,c,d,e,f)).edges(edge).fillet(r).val()
def yz(a,b,pts):return cq.Workplane('YZ',origin=(a,0,0)).polyline(pts).close().extrude(b-a).val()
def add(n,s,col='ink',pose='z',gauge=False):
    s=s.clean()
    assert s.isValid() and len(s.Solids())==1,n
    (tests if gauge else parts)[n]=s
    paint[n]=col;poses[n]=pose
def ref(n,s,col='metal'):refs[n]=(s,col)
def bolts():
    for ang in [45,135,225,315]:
        a=math.radians(ang-yaw)
        yield 25*math.cos(a),25*math.sin(a)
def flange():
    f=Z(0,10,34).fuse(Z(-2.1,0,15.6),cq.Solid.makeCone(15.2,15.6,.4,(0,0,-2.5)),box(-29,29,-7.4,7.4,9,24,6))
    f=f.cut(*(Z(-3,22,3.35,x,y) for x,y in bolts()),R(Z(-.1,5.5,3.2,0,-25),-yaw))
    for x in [-18,18]:f=f.cut(Z(15,25,d4,x))
    add('01_flange',f,'ink','-z')
    # Narrow stalk leaves access to Wingman levers and screw heads.
    def rim(w,d,z,r):
        return min(box(-w/2,w/2,-d/2,d/2,z,z+1,r).Faces(),key=lambda t:t.Center().z).outerWire()
    neck=cq.Solid.makeLoft([rim(58,14.8,24,6),rim(60,17,33,6),rim(74,32,49,9)])
    for x in [-18,18]:
        neck=neck.cut(Z(23,50,2.3,x))
        ref('M4_tie_'+str(x),Z(18,53,2,x).fuse(Z(53,57,3.5,x)))
    neck=neck.cut(box(-10,10,-4,4,23,51,3))
    add('02_neck',neck,'ink','-z')
def slot(a,b,y,z0,z1,r):
    return B(a,b,y-r,y+r,z0,z1).fuse(Z(z0,z1,r,a,y),Z(z0,z1,r,b,y))
def chassis():
    t=box(-82,143,-52,44,49,55,9)
    for x in [-18,18]:t=t.cut(Z(48,56,2.3,x),Z(53,56,4.1,x))
    for x in stations:
        for y in ys:
            t=t.cut(Z(48,56,d3,x,y))
            ref('stud_%s_%s'%(x,y),Z(50,117,1.5,x,y))
    for x,y in mounts+caseboard:
        t=t.cut(Z(48,56,1.75,x,y),Z(48,51,3.35,x,y))
    for x,y in covers:t=t.cut(Z(48,56,1.78,x,y),Z(48,51,3.35,x,y))
    # Longitudinal adjustment for two hook abutments.
    for a,b in [(38,54),(69,83)]:
        t=t.cut(slot(a,b,py,48,56,1.75))
    # M8 pigtail entry and two cable-tie slots.
    t=t.cut(Z(48,56,3.6,-56,-21))
    for x in (-47,-38):t=t.cut(box(x-1.2,x+1.2,-24,-18,48,56,.9))
    # Ventilation and mass relief away from the M4 spine.
    for mid in (-60,12,91):
        for i in range(-2,3):
            x=mid+6*i
            t=t.cut(box(x-1.45,x+1.45,-39,-28,48,56,1.3))
    add('03_deck',t,'ink')
    for i,x in enumerate(stations):
        upper=box(x-7,x+7,-3.5,41.5,55,82,2.2)
        lower=box(x-7,x+7,-3.5,41.5,92,112,2.2)
        upper=upper.cut(yz(x-8,x+8,[(py-15,84),(py+15,84),(py,69)]))
        lower=lower.cut(yz(x-8,x+8,[(py-17,90),(py+17,90),(py,107)]))
        for y in ys:
            upper=upper.cut(Z(54,83,1.8,x,y))
            lower=lower.cut(Z(90,113,1.8,x,y))
        for s,name in [(upper,'04_saddle'),(lower,'05_cap')]:
            add(name+('_front' if not i else '_rear'),s,'slate','x')
    for n,x in [('06_hook_front',hook-27),('07_hook_rear',hook+4)]:
        assert (38<=x<=54 if 'front' in n else 69<=x<=83)
        q=box(x-4,x+4,py-9,py+9,55,70,1.8)
        q=q.cut(Z(54,62,d3,x,py))
        add(n,q,'aqua','-z')
def cage():
    # Shared yoke. Print from the solid outside face. Bring fasteners in
    # through the matching tunnels in the end wall before loading the sliders.
    q=B(57,135,-49,-42.6,55,119).fuse(B(57,62,-47,4,55,119),B(129,135,-47,4,55,119))
    q=q.fuse(B(58,72,-48,-41.9,55,63),B(118,134,-48,-41.9,55,63))
    for x,y in mounts:q=q.cut(Z(54,61,d3,x,y))
    for i,z in enumerate(zs):
        goal=goals[i]
        q=q.cut(X(56,63,11.35,my,z))
        for y in rods:q=q.cut(X(55,136,2.1,y,z))
        for y in (my-11.5,my+11.5):
            for h in [z-11.5,z+11.5]:
                q=q.cut(X(56,63,1.48,y,h),X(128,136,2.85,y,h))
        # Open slot for a stationary hall probe, adjustment along travel.
        q=q.cut(box(goal+1,goal+15,-50,-42,z+2.5,z+8.5,1.4,'|Y'))
        for j in range(3):
            x=72+6*j
            if abs(x-(goal+8))<11:continue
            q=q.cut(box(x-1.5,x+1.5,-50,-42,z-9,z+9,1.4,'|Y'))
    add('08_drive_cage',q,'slate','y')
def axis(i):
    p=i==0;tag='P' if p else 'E'
    a=goals[i];z=zs[i]
    slide=box(a,a+16,-42,5,z-7,z+7,1,'|X')
    if p:
        # Flat contact shoe carries the button through blowout.
        slide=slide.fuse(B(a,a+16,3,26,65,78),B(a,a+14,12,26,76,92))
    else:
        slide=slide.fuse(B(a,a+16,3,26,96,111))
        slide=slide.cut(X(a-1,a+6,d4,py,ez),X(a+5,a+17,2.25,py,ez))
        # Button head/shaft and lock nut. Adjust before setting actuator zero.
        face=ex+g
        ref('E_contact',X(face,face+2.2,3.8,py,ez).fuse(X(face+2.2,face+32.2,2,py,ez),X(a-3.2,a,4,py,ez)),'amber')
    for j,y in enumerate(rods):
        slide=slide.cut(X(a-1,a+17,4+P['radial_bearing_allowance'],y,z))
        ref(tag+'_guide'+str(j),X(55,135,2,y,z))
        ref(tag+'_bush'+str(j),X(a+2,a+14,4,y,z).cut(X(a+1,a+15,2.01,y,z)),'metal')
    slide=slide.fuse(box(a,a+16,-42,-32,z+4.2,z+9,1,'|X'))
    # A short metal grub screw into a prepared flat prevents screw spin.
    slide=slide.cut(X(a-1,a+10,2.6,my,z),Z(z-8,z+1,1.25,a+5,my),Y(-43,-39.85,1.55,a+8,z+5.5))
    add('09_plunger' if p else '10_ejector',slide,'aqua' if p else 'amber','x')
    ref(tag+'_magnet',Y(-42,-40,1.5,a+8,z+5.5))
    ref(tag+'_probe',B(a+6,a+10,-46,-43,z+3.5,z+7.5),'green')
    motor=box(23,57,my-14.1,my+14.1,z-14.1,z+14.1,2,'|X')
    motor=motor.fuse(X(57,59,11,my,z)).cut(X(22,60,2.53,my,z))
    for sign in (-1,1):
        for k in (-1,1):
            y=my+11.5*sign;h=z+11.5*k
            motor=motor.cut(X(53,58,1.25,y,h))
            ref(tag+'_fix'+str((k,sign)),X(54,62,1.24,y,h).fuse(X(62,64.5,2.25,y,h)),'metal')
    ref(tag+'_motor',motor,'motor')
    ref(tag+'_screw',X(a+10-100,a+10,2.5,my,z))
def electronics():
    # Open-back box carries two parallel perfboards, attached through lid by M2.5 bolts and standoffs.
    board=box(-78.3,-22,-48,-6,55,118,3)
    board=board.cut(B(-81,-24.5,-45.7,-8.5,58,116))
    # cable entry through the roof, protected exits toward the motors
    board=board.cut(Z(54,60,4,-56,-21),B(-50,-35,-25,-17,54,60))
    for x,y in caseboard:
        board=board.fuse(Z(55,64,3.6,x,y)).cut(Z(54,61.5,d3,x,y))
    for z in [73,99]:
        board=board.cut(X(-26,-21,4.6,-28,z))
    # Board support holes and cable ties through long sides.
    for x in [-74,-29]:
        for z in [68,111]:
            board=board.cut(Y(-50,-5,1.5,x,z))
    for x in [-64,-57,-50,-43]:
        board=board.cut(box(x-1.45,x+1.45,-50,-5,76,103,1.4,'|Y'))
    add('11_carrier',board,'slate','y')
    for i,y in enumerate([-43,-13]):
        t=B(-77,-26,y,y+1.6,65,114)
        for x in [-74,-29]:
            for z in [68,111]:t=t.cut(Y(y-1,y+3,1.45,x,z))
        ref('perfboard_'+str(i),t,'green')
def guard():
    # Unloaded shell, top open. Long screw standoffs tie into the deck.
    outer=cq.Workplane(obj=box(-82,143,-52,44,55,122,9)).faces(">Z").edges().fillet(3.8).val()
    inner=cq.Workplane(obj=box(-79.8,140.8,-49.8,41.8,54,119.8,6.8)).faces(">Z").edges().fillet(1.6).val()
    h=outer.cut(inner)
    # Bottom ribs bridge to walls and carry no drive load.
    for i,(x,y) in enumerate(covers):
        h=h.fuse(Z(55,120.5,4.1,x,y))
        if y>30:h=h.fuse(B(x-2,x+2,y,42,55,120))
        if y< -40:h=h.fuse(B(x-2,x+2,-50,y,55,120))
        if x>135:h=h.fuse(B(x,141,y-2,y+2,55,120))
        h=h.cut(Z(54,61.3,d3,x,y))
    for z in (71,103):
        for i in range(6):
            x=26+5*i
            h=h.cut(box(x-1.2,x+1.2,-53,-49,z-8,z+8,1.1,'|Y'))
    for x in (-64,-58,-52,-46,-40,-34):
        h=h.cut(box(x-1.2,x+1.2,-53,-49,75,100,1.1,'|Y'))
    # Witness window at the display and four decorative index bars.
    h=h.cut(box(45,101,41,46,77,96,4,'|Y'))
    for x in [-61,-55,-49]:
        h=h.cut(box(x-1.4,x+1.4,43,46,77,95,1.3,'|Y').rotate((x,0,86),(x,1,86),-26))
    # Guard over projecting moving ends. Sleeve must slide inside this opening.
    h=h.cut(X(-84,-78,16.5,py,az))
    add('12_guard',h,'shell','-z')
def donor():
    # Independently replaceable estimate. No cuts to commercial pipette.
    front=px-P['nominal_length']
    start=-42
    grip=X(start,hook,gr,py,az).fuse(B(hook-21,hook,12,26,60,80))
    grip=grip.cut(X(hook-29,hook+1,5,py,az))
    grip=grip.cut(B(hook-34,hook+3,12,26,99,113))
    ref('fixed_handle',grip,'grip')
    ref('nozzle',X(front,start,3,py,az).fuse(X(front+14,start,4,py,az)),'motor')
    sleeve=X(front+20,start-2,5.8,py,az).fuse(X(-65,start-2,9.5,py,az))
    ref('E_sleeve',sleeve.cut(X(front+19,start,4.4,py,az)),'blue')
    ref('P_button',X(px-6,px,8.5,py,az).fuse(X(hook,px-6,4.6,py,az)),'blue')
    ref('E_button',box(ex-13,ex,13,25,ez-5,ez+5,1,'|X'),'blue')
def gauges():
    # Fit coupons, counterclockwise bore order from the notch.
    b=box(0,80,0,17,0,8,3)
    for x,r in [(10,2.1),(24,4+P['radial_bearing_allowance']),(39,d3),(53,d4),(68,2.6)]:
        b=b.cut(Z(-1,13,r,x,8.5))
    b=b.cut(B(-1,2,6.5,10.5,-1,14))
    add('A_bores',b,'aqua','z',True)
    # Inverted bench fixture at the same nominal grip centreline. Gap window for hook.
    b=B(-45,111,-4,42,52.8,55)
    for lo,hi in [(-27,28),(36,103)]:
        b=b.cut(box(lo,hi,2,36,52,56,2))
    for x in stations:
        upright=B(x-1.6,x+1.6,-1,39,54,82)
        upright=upright.cut(yz(x-2,x+2,[(py-15,84),(py+15,84),(py,69)]))
        b=b.fuse(upright)
    b=b.fuse(B(px,px+4,10,28,54,96))
    for i in range(5,152,5):
        x=px-i
        if all(abs(x-t)>2 for t in stations): b=b.cut(B(x-.35,x+.35,-5,-1.7 if i%10 else .5,54.15,56))
    for x in [hook-22,hook,ex]:
        b=b.cut(B(x-.42,x+.42,36,43,54,56))
    add('B_handle_datum',b,'aqua','z',True)
    # Full-size rim at deck height and two removable depth blades.
    rim=B(-82,143,-52,44,49,52).cut(B(-79,140,-49,41,48,53))
    rim=rim.fuse(B(-81,142,-5,5,49,52),B(-6,6,-51,43,49,52),B(110,118,-51,43,49,52))
    for x in (-18,18):rim=rim.cut(Z(48,53,2.3,x))
    for x in (-76,135):
        rim=rim.fuse(B(x-4,x+4,-51,43,49,52))
        for y in (-37,29):
            rim=rim.cut(B(x-1.78,x+1.78,y-4.25,y+4.25,48,53))
        blade=B(x-1.5,x+1.5,-52,44,52,122).cut(B(x-2,x+2,-48,40,56,118))
        for y in (-37,29):
            blade=blade.fuse(B(x-1.5,x+1.5,y-4,y+4,49,53))
        if x<0:
            blade=blade.fuse(B(x-1.5,x+1.5,10,28,55,119)).cut(X(x-2,x+2,4.2,py,az))
        add('D_nose_blade' if x<0 else 'E_tail_blade',blade,'slate','x',True)
    add('C_park_rim',rim,'aqua','z',True)
def design():
    for d in (parts,refs,poses,paint,tests):d.clear()
    flange();chassis();cage();axis(0);axis(1);electronics();guard();donor();gauges()
def for_print(n,s):
    p=poses[n]
    if p!='z':
        ax,ang={'-z':((1,0,0),180),'x':((0,1,0),-90),'-x':((0,1,0),90),'y':((1,0,0),90)}[p]
        s=s.rotate((0,0,0),ax,ang)
    b=s.BoundingBox()
    return s.translate((-b.xmin,-b.ymin,-b.zmin))
def export():
    design()
    a=cq.Assembly(name='ONiLAB_Wingman_V4')
    for n,s in {**parts,**tests}.items():
        path=ROOT/('parts' if n in parts else 'checks')
        path.mkdir(exist_ok=True)
        if n in parts:
            s.exportStep(str(path/(n+'.step')))
            a.add(s,name=n,color=cq.Color(*colors[paint[n]]))
        path=path/(n+'.stl')
        for_print(n,s).exportStl(str(path),tolerance=.03,angularTolerance=.10,relative=False)
        m=tm.load_mesh(path)
        m.update_faces(m.nondegenerate_faces())
        m.remove_unreferenced_vertices()
        print(n,m.extents.round(2),m.is_volume,m.body_count,flush=True)
        assert m.is_volume and m.body_count==1,n
        m.export(path)
    for n,(s,c) in refs.items():a.add(s,name='REF_'+n,color=cq.Color(*colors[c]))
    a.export(str(ROOT/'Wingman_ONiLAB_V4.step'))
if __name__=='__main__':export()
