"""V5.3. Millimetres from the Wingman adapter face, +Z down, X=A+s.
Zero station is Jubilee STL Z=0. Neither thread nor donor parts are reconstructed.
The parameter file controls only the mounting hardware and provisional envelopes.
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
U=P['provisional']
yaw,A,D=[P[k] for k in ('yaw_deg','nose_datum_X','deck_Z')]
m3,m4=P['insert_M3']/2,P['insert_M4']/2
L=D+8
# u,v,w (Jubilee) -> s=w, y=3.925-u, z=L+17-v
py,H=.225,L+20.60
ey,ez=.325,L+35.5505
E=U['eject_motor_station']
slide=U['eject_adjustment_each_way']
Mgap=U['motor_face_to_connector_back']
lid_fix=[(28,-33),(28,33),(181,-33),(181,33)]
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
def insert(n,x,y,z,len_,r=m3,up=False,move=(0,0,0)):
    a,b=(z-len_,z) if up else (z,z+len_)
    add(n,Z(a,b,r-.025,x,y).cut(Z(a-1,b+1,2.05 if r==m4 else 1.55,x,y)),'amber',shift=move)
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
        head=Z(11,17,5,x,y).cut(Z(14,18,2.6,x,y))
        add('M6x16_'+str(i+1),Z(-5,11,3,x,y).fuse(head),'steel',shift=(0,0,-17),absolute=True)
        add('washer_'+str(i+1),Z(10,11,6,x,y).cut(Z(9,12,3.2,x,y)),'metal',shift=(0,0,-22),absolute=True)
    for x in (-18,18):
        q=q.cut(Z(D-11,D+1,m4,x))
        insert('M4_insert_'+str(x),x-A,0,D,8,m4,True,(0,0,-32))
        add('M4x16_'+str(x),Z(D-8,D+8,2,x).fuse(Z(D+8,D+12,3.5,x).cut(Z(D+10,D+13,2,x))),'metal',shift=(0,0,2),absolute=True)
    add('01_mount',q,'ink','z',(0,0,-36),absolute=True)
def Y(a,b,r,x,z):return cq.Solid.makeCylinder(r,b-a,(x,a,z),(0,1,0))
def imported(n,file,offset,shift,angle=0,axis=''):
    # Use identical source triangles in the viewer and collision screen.
    # The STEP is a sewn faceted solid. No mesh-to-helix conversion or smoothing.
    m=raw(file)
    if axis:m.apply_translation([-43,45,0])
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
        if axis:s=R(s.translate((-43,45,0)),angle)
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
    q=box(-3,197,-39,39,D,L,7)
    for x in [-18-A,18-A]:q=q.cut(Z(D-1,L+1,2.25,x))
    q=q.cut(box(109,119,-29,-13,D-1,L+1,3))
    for x,y in lid_fix:
        q=q.cut(Z(D-1,L+1,1.75,x,y))
        topbolt('lid_M3x14_%s_%s'%(x,y),x,y,D,14,(0,0,-28))
        insert('lid_insert_%s_%s'%(x,y),x,y,L,5.7,move=(0,0,70))
    for sign in [-1,1]:
        x=6.908;y=sign*25.982
        q=q.cut(Z(L-6.8,L+1,m3,x,y))
        insert('ear_insert_'+str(sign),x,y,L,5.7,up=True,move=(0,0,-10))
        stem=Z(L-5.05,L+5.47,1.45,x,y)
        head=cq.Solid.makeCone(1.45,2.93,1.48,(x,y,L+5.47))
        add('ear_M3x12_'+str(sign),stem.fuse(head),'metal',shift=(0,0,48))
        x=40.91
        a,b=sorted([sign*18.35,sign*23.35])
        q=q.fuse(box(34,48,a,b,L-.5,L+8,1.5,'|Y')).cut(Y(a-1,b+1,1.36,x,L+4))
        a,b=sorted([sign*15.35,sign*23.35])
        add('pin_'+str(sign),Y(a,b,1.25,x,L+4),'metal',shift=(0,sign*42,0))
        y=sign*18;x=E-13
        q=q.cut(box(x-slide-1.75,x+slide+1.75,y-1.75,y+1.75,D-1,L+1,1.74))
        topbolt('slider_M3x14_'+str(sign),x,y,D-.6,14,(0,0,-26))
        add('slider_washer_'+str(sign),Z(D-.6,D,4,x,y).cut(Z(D-1,D+1,1.6,x,y)),'metal',shift=(0,0,-20))
        insert('slider_insert_'+str(sign),x,y,L,5.7,move=(38,0,32))
    # Open areas away from attachment points.
    for y in [-20,20]:
        q=q.cut(box(55,96,y-8,y+8,D-1,L+1,6))
    add('02_deck',q,'deep','z',(0,0,-10))
    imported('Jubilee_body','body',(0,3.925,L+17),(-56,0,27))

def ejector():
    # Print with the motor face on the bed. Flag passes between two guide rails.
    q=box(E-7,E,-24,24,L,L+46,3,'|X')
    q=q.fuse(box(E-22,E,-24,24,L,L+9,2,'|X'))
    q=q.cut(X(E-8,E+1,8.4,ey,ez))
    for sign in [-1,1]:
        y=sign*18
        q=q.cut(Z(L-1,L+7,m3,E-13,y))
        y=ey+sign*17.49
        q=q.cut(X(E-5.5,E+1,1,y,ez))
    for dz in [-6,1.85]:
        q=q.fuse(B(E-34,E-6,-14,-9,ez+dz,ez+dz+4.15))
    add('03_ejector_slide',q,'aqua','-x',(38,0,32))
def drives():
    for n,f,y,z,angle,sh in [('P',60.91,-.255,L+20.83,-45,(18,0,0)),('E',E,ey,ez,0,(57,0,32))]:
        # Reference motor volumes, no precision claims for the flange / output projection.
        dy,dz=(3.925-4.412,L+20.68) if n=='P' else (y,z)
        motor=X(f,f+15,12.6,y,z).fuse(X(f+15,f+22,5,y,z),X(f-9.5,f,7,y,z),
                box(f,f+1.25,dy-20.6,dy+20.6,dz-3.25,dz+3.25,3.1,'|X'))
        for sign in [-1,1]:
            yy=dy+sign*17.489
            motor=motor.cut(X(f-1,f+2,1.35,yy,dz))
            screw=X(f-4.75,f+1.25,.94,yy,dz).fuse(X(f+1.25,f+2.8,1.95,yy,dz))
            add(n+'_M2x6_'+str(sign),screw,'metal',shift=(sh[0]+18,0,sh[2]))
        motor=motor.cut(X(f-10,f+17,2,y,z))
        add(n+'_25LN48L01_334',motor,'motor',shift=sh)
        # Output shank envelope ends before the connector's female thread.
        # The thread engagement and internals of the motor are deliberately omitted.
        add(n+'_shank',X(f-Mgap-5,f+15,1.75,y,z),'metal',shift=sh,axis=n)
        imported(n+'_Jubilee_connector','connector',(f-Mgap-40,y,z),(-24,0,25) if n=='P' else (25,0,32),angle,n)
def donor():
    # Free-space allowances around retained factory moving parts. No reconstructed latch geometry.
    a,b=-U['nose_space'],-U['sleeve_space']
    add('SPACE_cone',X(a,-1,4.5,py,H).fuse(X(-29,-1,6.5,py,H),X(-1,0,10,py,H)),'steel',shift=(-108,0,0))
    sleeve=X(b,-34,6,py,H).fuse(cq.Solid.makeCone(6,11,11,(-34,py,H),(1,0,0)),
                    X(-23,-3,11,py,H)).cut(X(b-1,-33,5,py,H),cq.Solid.makeCone(5,7.7,4,(-33,py,H),(1,0,0)),X(-29,-2,7.7,py,H))
    add('SPACE_sleeve',sleeve,'donor',shift=(-89,0,20),axis='button')
    b=U['button_rest_station'];a=b-U['button_width']
    rod=B(-1,a,ey-3,ey+3,ez-1.2,ez+1.2)
    add('SPACE_button',rod.fuse(X(a,b,U['button_radius'],ey,ez)),'donor',shift=(0,0,53),axis='button')
def shell():
    q=box(-3,197,-39,39,L,130,7).cut(box(-1,195,-37,37,L-1,128,5))
    q=q.cut(box(-5,2,-20,20,L-2,105,4,'|X'))
    for x,y in lid_fix:
        end=38 if y>0 else -38
        q=q.fuse(Z(L,129,4.45,x,y),B(x-2,x+2,min(end,y),max(end,y),L,129))
        q=q.cut(Z(L-1,L+7,m3,x,y))
    for sign in [-1,1]:
        # Tall integral ribs trap the ends of the removable locating pins.
        a,b=sorted([sign*23.85,sign*38])
        q=q.fuse(B(39,43,a,b,L,129))
        for x in [61,69,77,85,149,157,165]:
            a,b=sorted([sign*35,sign*40])
            q=q.cut(box(x-1.8,x+1.8,a,b,70,95,1.6,'|Y').rotate((x,0,82),(x,1,82),-18))
    board=B(49,149,-30,30,123,124.6)
    for x in (53,145):
        for y in (-26,26):
            q=q.fuse(Z(124.6,129,3.65,x,y)).cut(Z(124,129,1.05,x,y))
            board=board.cut(Z(122,125,1.5,x,y))
            add('PCB_fix_%s_%s'%(x,y),Z(123,128,1.04,x,y).fuse(Z(121.5,123,2.45,x,y)),'metal',shift=(0,0,44))
    add('04_cover',q,'cloud','-z',(0,0,76))
    add('perfboard',board,'pcb',shift=(0,0,44))
    for n,a,b,c,d,e,col in [
       ('Pico2',59,110,5,26,116,'pcb'),('MAX3485',116,126,8,18,114,'motor'),
       ('buck',130,144,5,19,116,'aqua'),('P_A4988',60,81,-25,-9,113,'red'),
       ('E_A4988',93,114,-25,-9,113,'red')]:
        add(n,B(a,b,c,d,e,123),col,shift=(0,0,44))
    for x in [86,119]:
        add('C_'+str(x),Z(109,123,4.1,x,-17),'steel',shift=(0,0,44))
def design():
    for d in (parts,refs,poses,paint,explode,motion,originals):d.clear()
    mounting();deck();ejector();drives();donor();shell()
def for_print(n,s):
    p=poses[n]
    if p!='z':
        ax,ang={'-z':((1,0,0),180),'x':((0,1,0),-90),'-x':((0,1,0),90),'y':((1,0,0),90),'-y':((1,0,0),-90)}[p]
        s=s.rotate((0,0,0),ax,ang)
    b=s.BoundingBox()
    return s.translate((-b.xmin,-b.ymin,-b.zmin))
def export():
    design()
    a=cq.Assembly(name='Jubilee_V53')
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
        a.export(str(ROOT/'Jubilee_V53.step'))
    (ROOT/'evidence/layout.json').write_text(json.dumps({n:dict(color=colors[paint[n]],explode=explode[n],axis=motion[n]) for n in paint},indent=1))
if __name__=='__main__':export()
