"""V6 R5. Offline CAD only. Station s = X + 90. Deck surface Z = L.
Mount and mesh conversion derived from adjacent V5.3, retaining upstream hashes.
"""
from pathlib import Path
import json,math,sys
import cadquery as cq
import numpy as np
import trimesh as tm
from plates import ROOT,raw
from OCP.StlAPI import StlAPI_Reader
from OCP.TopoDS import TopoDS_Shape
from OCP.BRepBuilderAPI import BRepBuilderAPI_Sewing
SRC=ROOT/'source'
P=json.loads((SRC/'design.json').read_text())
U=P['study'];G=P['drive']
yaw,A,D=[P[k] for k in ('yaw_deg','nose_datum_X','deck_Z')]
L=D+8
py,H=U['p_y'],L+U['p_z']
ey,ez=U['button_y'],L+U['button_z']
F,E,EH=G['p_face'],G['e_face'],L+G['e_height']
ang=G['p_angle'];gap=U['e_gap'];pgap=U['p_gap'];clr=G['guide_side_clearance']
t=60.909+U['free_mm']+pgap
b=t-pgap+gap+U['button_beyond_tube']
pmax=pgap+U['p_travel'];emax=gap+U['e_travel']
lid_fix=[(28,-33),(28,33),(195,-33),(195,33)]
feet=[(141,y) for y in [-28,28]]+[(161,y) for y in [-21,21]]
originals={}
parts={};refs={};paint={};poses={};motion={};explode={}
colors={'ink':(.105,.154,.21),'deep':(.16,.242,.303),'cloud':(.855,.90,.923),'aqua':(.02,.69,.675),
        'amber':(.976,.435,.115),'metal':(.64,.71,.76),'steel':(.37,.46,.52),'motor':(.20,.235,.288),
        'pcb':(.025,.425,.342),'donor':(.475,.60,.76),'ghost':(.60,.78,.91),'red':(.825,.24,.14)}
def B(a,b,c,d,e,f):return cq.Solid.makeBox(b-a,d-c,f-e,(a,c,e))
def X(a,b,r,y,z):return cq.Solid.makeCylinder(r,b-a,(a,y,z),(1,0,0))
def Z(a,b,r,x=0,y=0):return cq.Solid.makeCylinder(r,b-a,(x,y,a))
def R(o,a):return o.rotate((0,0,0),(0,0,1),a)
def box(a,b,c,d,e,f,r=2,edge='|Z'):
    return cq.Workplane(obj=B(a,b,c,d,e,f)).edges(edge).fillet(r).val()
def add(n,s,col='ink',pose=None,shift=(0,0,0),axis='',absolute=False):
    if not absolute:s=s.translate((A,0,0))
    if pose:
        s=s.clean()
        assert s.isValid() and len(s.Solids())==1,n
        parts[n]=s;poses[n]=pose
    else:
        assert s.isValid() and len(s.Solids())==1,n
        refs[n]=(s,col)
    paint[n]=col;motion[n]=axis;explode[n]=shift
def bolts():
    for ang in [45,135,225,315]:
        a=math.radians(ang-yaw)
        yield 25*math.cos(a),25*math.sin(a)
def nutseat(q,n,x,y,seat,side=0,m4=False):
    # side +1/-1 opens on Y. Zero is an open bottom hex recess for the body ears.
    af,h,rad=(7,3.2,2) if m4 else (5.5,2.4,1.5)
    def hexagon(z,w,dep):
        return cq.Workplane('XY',origin=(x,y,z)).polygon(6,2*w/math.sqrt(3)).extrude(dep).val().rotate((x,y,z),(x,y,z+1),90)
    nut=hexagon(seat,af,h).cut(Z(seat-1,seat+h+1,rad+.05,x,y))
    add(n,nut,'metal',absolute=m4,shift=(0,side*18,0 if side else -18))
    if side:
        a,b=sorted((y,y+side*12))
        w=af/2+.2
        q=q.cut(B(x-w,x+w,min(a,y-(w+.8)),max(b,y+(w+.8)),seat-.1,seat+h+.25))
    else:
        q=q.cut(hexagon(D-1,af+.4,seat+h-D+1))
    return q
def topbolt(n,x,y,z,length,move):
    add(n,Z(z,z+length,1.5,x,y).fuse(Z(z-1.7,z,2.9,x,y).cut(Z(z-2,z-.9,1.18,x,y))),'metal',shift=move)
def mounting():
    # ISO face + relieved stalk. M6 driver paths exposed before attaching spine.
    neck=box(-29,29,-7.3,7.3,9,D,6)
    neck=neck.cut(B(-10,10,-10,10,17,D-8))
    q=Z(0,10,33).fuse(Z(-2.1,0,15.6),cq.Solid.makeCone(15.2,15.6,.4,(0,0,-2.5)),neck)
    q=q.cut(R(Z(-.1,5.5,3.25,0,-25),-yaw))
    for i,(x,y) in enumerate(bolts()):
        q=q.cut(Z(-1,11,3.35,x,y))
        head=Z(11.6,17.6,5.11,x,y).cut(Z(14.6,18,2.6,x,y))
        add('M6x16_'+str(i+1),Z(-4.4,11.6,3,x,y).fuse(head),'steel',shift=(0,0,-17),absolute=True)
        add('washer_'+str(i+1),Z(10,11.6,6,x,y).cut(Z(9,12,3.2,x,y)),'metal',shift=(0,0,-22),absolute=True)
    for x in (-18,18):
        q=q.cut(Z(D-10.5,D+1,2.3,x))
        q=nutseat(q,'mount_M4nut_'+str(x),x,0,D-7.4,1,True)
        add('M4x12_'+str(x),Z(D-8.5,D+3.5,2,x).fuse(Z(D+3.5,D+7.5,3.5,x).cut(Z(D+5.5,D+9,2,x))),'metal',shift=(0,0,2),absolute=True)
    add('01_mount',q,'ink','z',(0,0,-36),absolute=True)
def Y(a,b,r,x,z):return cq.Solid.makeCylinder(r,b-a,(x,a,z),(0,1,0))
def imported(n,file,offset,shift,angle=0,axis=''):
    # Use identical source triangles in the viewer and collision screen.
    # The STEP is a sewn faceted solid. No mesh-to-helix conversion or smoothing.
    m=raw(file)
    
    m.apply_transform(tm.transformations.rotation_matrix(math.radians(angle),[0,0,1]))
    m.vertices=m.vertices[:,[2,0,1]]*[1,-1,-1]+np.array(offset)+[A,0,0]
    assert m.is_volume
    originals[n]=m
    if '--step' in sys.argv:
        obj=TopoDS_Shape()
        assert StlAPI_Reader().Read(obj,str(ROOT/'parts'/(file+'.stl')))
        sewing=BRepBuilderAPI_Sewing(1e-7)
        sewing.Add(obj);sewing.Perform()
        sh=cq.Shape.cast(sewing.SewedShape())
        assert len(sh.Shells())==1 and len(sh.Faces())==len(m.faces)
        s=cq.Solid.makeSolid(sh.Shells()[0])
        
        s=s.rotate((0,0,0),(-1,1,-1),120).translate(offset).translate((A,0,0))
        assert s.isValid() and abs(s.Volume()-m.volume)<.01
        bb=s.BoundingBox()
        assert np.allclose(m.bounds,[[bb.xmin,bb.ymin,bb.zmin],[bb.xmax,bb.ymax,bb.zmax]],atol=.0001)
    else:
        # Broad-phase bounds only. Never exported or used in place of triangles.
        a,b=m.bounds
        s=B(a[0],b[0],a[1],b[1],a[2],b[2])
    parts[n]=s
    paint[n]='aqua' if not axis else 'amber'
    motion[n]=axis;explode[n]=shift

def deck():
    q=box(-3,216,-39,39,D,L,7)
    for x in [72,108]:
        q=q.cut(Z(D-1,L+1,2.3,x),Z(D+3.5,L+1,4.2,x))
    # Incoming harness window and two tie slots.
    q=q.cut(box(84,96,-29,-16,D-1,L+1,3))
    for x in [98,108]:q=q.cut(B(x,x+2,-25,-20,D-1,L+1))
    for x,y in lid_fix:
        q=q.cut(Z(D-1,L+1,1.75,x,y))
        topbolt('lid_M3x14_%s_%s'%(x,y),x,y,D,14,(0,0,-28))
    for sign in [-1,1]:
        x=6.908;y=sign*25.982
        q=q.cut(Z(D-1,L+1,1.72,x,y))
        q=nutseat(q,'ear_M3nut_'+str(sign),x,y,D+3.15)
        stem=Z(L-5.05,L+5.47,1.45,x,y)
        head=cq.Solid.makeCone(1.45,2.93,1.48,(x,y,L+5.47))
        add('ear_M3x12_'+str(sign),stem.fuse(head),'metal',shift=(0,0,48))
        x=40.91
        a,b=sorted([sign*18.35,sign*23.35])
        q=q.fuse(box(34,48,a,b,L-.5,L+8,1.5,'|Y')).cut(Y(a-1,b+1,1.36,x,L+4))
        a,b=sorted([sign*15.35,sign*23.35])
        add('pin_'+str(sign),Y(a,b,1.25,x,L+4),'metal',shift=(0,sign*42,0))
    for i,(x,y) in enumerate(feet):
        q=q.cut(Z(D-1,L+1,1.8,x,y))
        topbolt('frame_M3x14_'+str(i),x,y,D,14,(0,0,-25))
    for y in [-17,17]:
        for x0,x1 in [(73,80),(181,210)]:
            q=q.cut(box(x0,x1,y-7,y+7,D-1,L+1,3 if x0==73 else 5))
    # Supported tongue runs between rails. The two recessed neck bolts install first.
    for i in [-1,1]:
        y=py+i*(4+clr+1.65)
        q=q.fuse(B(63.5,104,y-1.65,y+1.65,L-.5,L+8))
    q=q.cut(Z(D+3.5,L+10,4.2,72))
    x=t+3
    q=q.fuse(B(x-4,x+4,py+14,py+17,L-.5,H+2),B(x-4,x+4,py+9.2,py+15,H-2,H+2))
    add('02_deck',q,'deep','z',(0,0,-20))
    imported('Jubilee_body','body',(0,3.925,L+17),(-58,0,30))

def magnet(n,x,y,z,axis,shift):
    add(n+'_Nd_3x2',Y(y-2.1,y-.1,1.5,x,z),'red',shift=shift,axis=axis)
    add(n+'_Hall',B(x-2.1,x+2.1,y+1.4,y+3.1,z-1.65,z+1.65),'motor',shift=(0,28,22))
def ram():
    # Two opposing flats keep the force centered on the annulus. The lower
    # tongue and clamp are set back to leave the contact plane clear.
    y=py
    q=X(t,t+4,5.35,y,H).intersect(B(t-1,t+5,y-6,y+6,H-3.3,H+3.3))
    q=q.fuse(B(t+2,t+17,y-6,y+6,L+9.5,H+3.5),B(t+6,t+17,y-4,y+4,L+1,L+11))
    q=q.cut(X(t+5,t+18,1.8,y,H),B(t+6,t+18,y-.5,y+.5,L,H))
    x=t+11.5;z=L+13.5
    # Integral bearing pad uses a catalog M3x20 cross screw, keeping the thread
    # end away from the fixed Hall arm. The unbroken tongue follows the rails.
    q=q.fuse(B(x-3.6,x+3.6,y-8,y-5.5,z-3.6,z+3.6))
    q=q.cut(Y(y-9,y+7,1.7,x,z),Y(y+3.8,y+7,1.64,t+3,H))
    sh=(0,-26,19)
    add('05_P_clamp',q,'amber','x',sh,'P')
    add('P_clamp_M3x20',Y(y-8,y+12,1.5,x,z).fuse(Y(y-11,y-8,2.84,x,z)),'metal',shift=(0,-40,19),axis='P')
    add('P_locknut',Y(y+6,y+10,3.2,x,z).cut(Y(y+5,y+11,1.55,x,z)),'steel',shift=(0,26,18),axis='P')
    add('P_Tr35',X(t+5,t+125,1.75,y,H),'metal',shift=(42,-4,8),axis='P')
    magnet('P',t+3,y+6,H,'P',(0,23,20))

def flange(f,y,z,theta,pitch,ear,rad,thick,hole):
    # Tangent hull in the mounting plane, then rotate to index connector.
    d=pitch/2;sn=(rad-ear)/d;cs=math.sqrt(1-sn*sn)
    q=X(f,f+thick,rad,0,0)
    for k in [-1,1]:
        pts=[(k*sn*rad,cs*rad),(k*(d+sn*ear),cs*ear),(k*(d+sn*ear),-cs*ear),(k*sn*rad,-cs*rad)]
        w=cq.Workplane('YZ',origin=(f,0,0)).polyline(pts).close().extrude(thick).val()
        q=q.fuse(X(f,f+thick,ear,k*d,0),w).cut(X(f-1,f+thick+1,hole,k*d,0))
    return q.rotate((0,0,0),(1,0,0),theta).translate((0,y,z))
def motor_bolts(q,axis,f,y,z,pitch,theta,th):
    # Hex circumscribed envelopes, button cap head on motor side. M3 on both
    # axes: an M4 head cannot sit between the 35 mm can and its 42 mm ear pitch.
    r,hole,head,head_h,ln,nr,nh=1.5,1.75,2.9,1.7,12,3.2,2.4
    shift=(26,0,4) if axis=='P' else (45,0,14)
    for k in [-1,1]:
        a=y+k*pitch/2*math.cos(math.radians(theta));c=z+k*pitch/2*math.sin(math.radians(theta))
        q=q.cut(X(f-7,f+1,hole,a,c))
        j=axis+'_M3x12_'+str(k)
        add(j,X(f+th-ln,f+th,r,a,c).fuse(X(f+th,f+th+head_h,head,a,c)),'steel',shift=shift)
        add(j+'nut',X(f-6-nh,f-6,nr,a,c).cut(X(f-11,f-5,r+.05,a,c)),'metal',shift=(-12,0,10))
    return q
def plunger():
    f=F; y=py; z=H
    def tilt(q):return q.rotate((0,0,0),(1,0,0),ang).translate((0,y,z))
    # 35BYZ-80 drawing. Can 35 x 21 behind a 1.2 plate, 16.5 bosses and 9 noses
    # at both ends. The wire block has no dimensions. Its size is scaled off the drawing.
    q=flange(f,y,z,ang,42,4,17.5,1.2,2.05)
    q=q.fuse(X(f+1,f+22.2,17.5,y,z),X(f-4.5,f+1,8.25,y,z),X(f-11,f-4,4.5,y,z),
        X(f+22,f+26.7,8.25,y,z),X(f+26,f+33.2,4.5,y,z),
        tilt(B(f+4.5,f+16,-6.65,6.65,16,22.3)))
    q=q.cut(X(f-12,f+35,1.88,y,z))
    add('P_NC35_120',q,'motor',shift=(25,-15,0))
    add('P_leads_exit',tilt(B(f+6,f+14.5,-5,5,22.3,32.3)),'pcb',shift=(23,-38,18))
    # Shallow relief behind the plastic tabs around the boss. The plate bears outside it.
    q=B(f-6,f,-30,30,L,L+40).cut(X(f-7,f+1,8.5,y,z),X(f-.6,f+1,11.8,y,z))
    for xx,yy in feet[:2]:
        q=q.fuse(B(f+8,xx+6,yy-5,yy+5,L,L+9),B(f-1,xx-5,yy-1.7,yy+1.7,L,L+18))
        q=q.cut(Z(L-1,L+7.3,1.75,xx,yy))
        q=nutseat(q,'foot_M3nut_%s_%s'%(xx,yy),xx,yy,L+3,1 if yy>0 else -1)
    q=motor_bolts(q,'P',f,y,z,42,ang,1.2)
    # Closed slide prints along X. Front-load E before threading on the actuator.
    # Two 4 mm lands, relieved bore.
    q=q.fuse(B(116.5,141.5,ey-7,ey+7,EH-7,EH+7),B(116.5,121,ey-7,ey+7,L+36,EH-5))
    for a,c,r in [(115,143,4.5+clr),(120.5,137.5,5.25)]:
        q=q.cut(B(a,c,ey-r,ey+r,EH-r,EH+r))
    x=b+4
    q=q.fuse(B(x-2.5,116,ey+7.7,ey+11,EH-2,EH+2),B(115,119,ey+6,ey+11,L+37,EH+2))
    add('03_P_frame',q,'aqua','x',(7,-10,44))
def ejector():
    f=E;y=ey;z=EH
    ea=G['e_angle']
    def tilt(q):return q.rotate((0,0,0),(1,0,0),ea).translate((0,y,z))
    # Haydon 25000 captive, 13 mm stroke, -905 connector body. Maximum lengths.
    q=flange(f,y,z,ea,35,3.495,12.7,1,1.85)
    q=q.fuse(X(f,f+16,12.7,y,z),X(f-6.01,f,8.5,y,z),X(f+16,f+23.2,8.5,y,z),
             cq.Solid.makeCone(4.6,8.5,6.23,(f-12.24,y,z),(1,0,0)),
             cq.Solid.makeCone(8.5,4.6,5.45,(f+23.2,y,z),(1,0,0)),
             tilt(B(f+5.1,f+16,-4.5,4.5,-19,-12)))
    add('E_25443_12_905',q.cut(X(f-13,f+1,3.15,y,z)),'motor',shift=(45,0,4))
    add('E_ZHR4_exit',tilt(B(f+6,f+15,-4,4,-27,-19)),'pcb',shift=(45,-12,-14))
    q=B(f-6,f,-26,26,L,z+13.5).cut(X(f-7,f+1,8.75,y,z),X(f-7,f+1,6,py,H),B(f-7,f+1,py-5,py+5,L-1,H))
    for xx,yy in feet[2:]:
        q=q.fuse(B(xx-6,f-5,yy-5,yy+5,L,L+9),B(xx+5,f-5,yy-4,yy+4,L+8,L+31))
        q=q.cut(Z(L-1,L+7.3,1.75,xx,yy))
        q=nutseat(q,'foot_M3nut_%s_%s'%(xx,yy),xx,yy,L+3,1 if yy>0 else -1)
    q=motor_bolts(q,'E',f,y,z,35,ea,1)
    add('06_E_frame',q,'aqua','-x',(30,0,40))
    u=f-G['e_park']
    sh=(5,0,35)
    # e_park is the thread tip. The shaft shoulder is 5 mm behind it and bears on
    # the stem. Haydon shoulder reach is 20.63 to 33.38 inside all tolerances.
    # Side-load 5.5 AF x 2.4 thick nut. Shoulder and shaft remain outside the stem.
    q=X(b,b+6,3.8,y,ez).fuse(B(b+1,b+6.5,y-4.5,y+4.5,ez-3.8,z+4.5),
         B(b+1,u+5,y-4.5,y+4.5,z-4.5,z+4.5))
    q=q.cut(X(u-.8,u+6,1.7,y,z),B(u+.95,u+3.55,y-5,y+3.4,z-2.9,z+2.9),
            Y(y+2.3,y+6,1.64,b+4,z))
    add('07_E_slider',q,'amber','y',sh,'E')
    nut=cq.Workplane('YZ',origin=(u+1.05,y,z)).polygon(6,11/math.sqrt(3)).extrude(2.4).val()
    add('E_M3nut',nut.cut(X(u,u+4,1.55,y,z)),'steel',shift=(15,-25,30),axis='E')
    add('E_output',X(u,u+5,1.5,y,z).fuse(X(u+5,f-2,3,y,z)),'metal',shift=(24,0,8),axis='E')
    magnet('E',b+4,y+4.5,z,'E',(7,20,42))
def donor():
    # Dry keep-outs. The tube overlaps the open bore, not a model of internal stops.
    a=-U['nose_space'];c=-U['sleeve_space']
    add('SPACE_cone',X(a,-1,4.5,py,H).fuse(X(-29,-1,6.5,py,H),X(-1,0,10,py,H)),'steel',shift=(-108,0,0))
    sleeve=X(c,-34,6,py,H).fuse(cq.Solid.makeCone(6,11,11,(-34,py,H),(1,0,0)),
                    X(-23,-3,11,py,H)).cut(X(c-1,-33,5,py,H),cq.Solid.makeCone(5,7.7,4,(-33,py,H),(1,0,0)),X(-29,-2,7.7,py,H))
    add('SPACE_sleeve',sleeve,'donor',shift=(-89,0,20),axis='button')
    u=b-gap;r=U['rib_start']
    # Only the tip section was measured. A full-depth straight continuation
    # interferes with the central land at s38..51. Show a conditional web.
    rod=B(-2,28,ey-3.6,ey+3.6,L+33.3,L+36.3).fuse(
        B(27,r,ey-3.6,ey+3.6,L+34.15,L+36.55))
    # Open channel and tall paddle based on the side view in installed.png.
    # The inner recess is visual only. A filled bounding prism is tested in survey_check.
    half=U['button_width']/2
    paddle=B(u-5,u,ey-half,ey+half,L+U['edge_low'],L+U['edge_high'])
    rails=B(r,u-4,ey-6,ey+6,L+29,L+40.5).cut(B(r-1,u-5,ey-4.3,ey+4.3,L+31,L+42))
    # Rod is an exclusion volume including the visible small spring. Carry the
    # narrower portion through the opening and overlap the side walls of the rib.
    rod=rod.fuse(B(r-2,r+2,ey-5,ey+5,L+33,L+38))
    add('SPACE_button',rod.fuse(rails,paddle),'donor',shift=(0,0,53),axis='button')
    add('SPACE_tube',X(52,t-pgap,U['tube_od']/2,py,H),'cloud',shift=(-29,16,15),axis='tube')
def shell():
    # Shallow rib walls with vents. Full end wall covers the translating screw.
    h=L+75
    q=box(-3,216,-39,39,L,h,7).cut(box(-1,214,-37,37,L-1,h-2,5))
    q=q.cut(box(-5,2,-20,20,L-2,L+46,4,'|X'))
    for x,y in lid_fix:
        end=38 if y>0 else -38
        q=q.fuse(Z(L,h-1,5.35,x,y),B(x-2,x+2,min(end,y),max(end,y),L,h-1))
        q=q.cut(Z(L-1,L+7.3,1.75,x,y))
        q=nutseat(q,'cover_M3nut_%s_%s'%(x,y),x,y,L+3,-1 if y>0 else 1)
    for sign in [-1,1]:
        a,c=sorted([sign*23.85,sign*38])
        q=q.fuse(B(39,43,a,c,L,h-1))
        for x in [57,66,75,84,93,134,143,152,161,170,179]:
            a,c=sorted([sign*35,sign*40])
            q=q.cut(box(x-2,x+2,a,c,L+14,L+42,1.8,'|Y').rotate((x,0,L+28),(x,1,L+28),-18))
    s=L+68
    board=B(49,149,-30,30,s,s+1.6)
    for x in (53,145):
        for y in (-26,26):
            q=q.fuse(Z(s+1.6,h-1,3.8,x,y)).cut(Z(s+1,s+5.60,1.05,x,y))
            board=board.cut(Z(s-1,s+2,1.5,x,y))
            add('PCB_fix_%s_%s'%(x,y),Z(s,s+5,1.04,x,y).fuse(Z(s-2.1,s,2.5,x,y)),'metal',shift=(0,0,53))
    add('04_cover',q,'cloud','-z',(0,0,111))
    add('perfboard',board,'pcb',shift=(0,0,61))
    for n,a,c,d,f,k,col in [
       ('Pico2',59.53,110.53,3.47,24.47,8,'pcb'),('MAX3485',111.7,122.06,15.5,25.5,9,'motor'),
       ('buck',131,145,6,20,7,'aqua'),('P_A4988',92.31,113.31,-24.51,-8.51,11,'red'),
       ('E_A4988',59.29,80.29,-24.51,-8.51,11,'red')]:
        add(n,B(a,c,d,f,s-k,s),col,shift=(0,0,61))
    add('C_input',Z(s-12,s,3.5,142.18,-15.24),'steel',shift=(0,0,61))
    for x in [86.3,119.32]:
        add('C_'+str(round(x)),Z(s-14,s,4.1,x,-20.32),'steel',shift=(0,0,61))
def design():
    for d in (parts,refs,poses,paint,explode,motion,originals):d.clear()
    mounting();deck();ram();plunger();ejector();donor();shell()
def for_print(n,s):
    p=poses[n]
    if p!='z':
        ax,ang={'-z':((1,0,0),180),'x':((0,1,0),-90),'-x':((0,1,0),90),'y':((1,0,0),90),'-y':((1,0,0),-90)}[p]
        s=s.rotate((0,0,0),ax,ang)
    b=s.BoundingBox()
    return s.translate((-b.xmin,-b.ymin,-b.zmin))
def export():
    design()
    a=cq.Assembly(name='V6_review')
    folder=ROOT/'parts'
    for n,s in parts.items():
        if '--step' in sys.argv:a.add(s,name=n,color=cq.Color(*colors[paint[n]]))
        if n in originals:continue
        s.exportStep(str(folder/(n+'.step')))
        path=folder/(n+'.stl')
        for_print(n,s).exportStl(str(path),tolerance=.025,angularTolerance=.095,relative=False,parallel=False)
        m=tm.load_mesh(path)
        m.update_faces(m.nondegenerate_faces())
        m.remove_unreferenced_vertices()
        print(n,m.extents.round(2),m.is_volume,m.body_count,round(s.Volume()/1000,2),flush=True)
        assert m.is_volume and m.body_count==1,n
        m.export(path)
    if '--step' in sys.argv:
        for n,(s,c) in refs.items():a.add(s,name='REF_'+n,color=cq.Color(*colors[c]))
        a.export(str(ROOT/'V6_review.step'))
    (ROOT/'evidence/layout.json').write_text(json.dumps({n:dict(color=colors[paint[n]],explode=explode[n],axis=motion[n], printPart=n in poses) for n in paint},indent=1))
if __name__=='__main__':export()
