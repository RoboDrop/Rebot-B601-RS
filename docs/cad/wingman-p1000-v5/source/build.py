"""Wingman V5.2. Millimetres, +Z down. Local s=0 is the receiver block front.
The new seating plane is at s=seat. +s runs toward the drives. Helpers with lower-case x arguments use station s.
Assembly contains external hardware envelopes, never invented donor internals.
"""
from pathlib import Path
import json,math
import cadquery as cq
import numpy as np
import trimesh as tm
SRC=Path(__file__).resolve().parent
ROOT=SRC.parent
P=json.loads((SRC/'design.json').read_text())
U=P['unverified']
yaw,A,D,H,py=[P[k] for k in ('yaw_deg','nose_datum_X','deck_Z','axis_Z','P_axis_Y')]
ey=py-P['axis_pitch']
cz=H+P['channel_z_offset']
cy=py-P['channel_offset']
M=P['reported_mm']
seat=P['P_contact_station']-M['C_seat_to_pusher']
latch=seat+U['window_center_from_seat']
blade_front=latch-M['H_window_axial']/2-M['J_end_to_window']
blade=cy+M['G_tip_thickness']/2
thread=P['thread']
pitch=M['E_span']/M['E_pitches']
stack_OD=max(M['D1_ring_OD'],M['D2_spring_OD'])
# Keep the original helix and flank angle, truncate the inner lands for assembly.
profile_radius=M['A_thread_OD']/2-thread['untrimmed_profile_engagement']
minor=max(profile_radius,stack_OD/2+thread['ring_radial_clearance'])
major=M['A_thread_OD']/2+thread['radial_root_clearance']
thread_length=M['B_thread_length']+thread['end_clearance']
assert seat<0 and stack_OD/2<minor<M['A_thread_OD']/2<major<P['return_bore_radius']
assert 0<U['web']<M['G_tip_thickness'] and U['side_rim']*2+M['I_window_across']<M['F_rod_width']
m3,m4=P['insert_M3']/2,P['insert_M4']/2
rows=[('P',py,26.5,P['P_contact_station']),('E',ey,-7.5,62)]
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
        add('M4x16_'+str(x),Z(D-10,D+6,2,x).fuse(Z(D+6,D+10,3.5,x).cut(Z(D+8,D+11,2,x))),'metal',shift=(0,0,2),absolute=True)
    add('01_mount',q,'ink','z',(0,0,-36),absolute=True)
socket_fix=[(8,-7.5),(24,14),(8,25)]
motor_fix=[(102.5,py),(102.5,ey)]
lid_fix=[(6,-30),(36,34.1),(160,-30),(160,30)]
def spine():
    q=box(-4,175,-39,39,D,D+6,8)
    for x in [-18,18]:q=q.cut(Z(D-1,D+7,2.3,x-A))
    for i,(x,y) in enumerate(socket_fix+motor_fix+lid_fix):
        q=q.cut(Z(D-1,D+7,1.75,x,y),Z(D-1,D+2,3.22,x,y))
        mv=[(-34,0,0),(18,0,0),(0,0,62)][int(i>=3)+int(i>=5)]
        insert('boss_'+str(i+1),x,y,D+6,5,move=mv)
        topbolt('M3x8_'+str(i+1),x,y,D+2,8,(0,0,-22))
    for n,y,rod,u in rows:
        # Keyed sensor recesses, active face down. Leads exit to sides.
        x=u+13
        q=q.fuse(box(x-5,x+5,y-5,y+5,D+5,H-9,2))
        q=q.cut(B(x-2.35,x+2.35,y-2.75,y+2.75,H-11.1,H-8),
                B(x-1.55,x+1.55,y-6,y-2,H-11.1,H-8))
        add(n+'_home',B(x-2.05,x+2.05,y-2.3,y+2.3,H-10.9,H-9.25),'motor',shift=(0,0,0))
    for x in (141,150):
        q=q.cut(box(x-1.4,x+1.4,-25,-18,D-1,D+7,1))
    q=q.cut(Z(D-1,D+7,4,160,-16))
    for x in (17,26,35,44,53,62,119,128):
        if x<65:q=q.cut(box(x-2,x+2,-30,-17,D-1,D+7,1.8))
        if x>110:q=q.cut(box(x-2,x+2,-23,23,D-1,D+7,1.8))
    for x0,x1,y0,y1 in [(32,58,5,21),(112,135,26,33),(141,166,4,21),(10,42,-13,-4),(46,61,-12,-3)]:
        q=q.cut(box(x0,x1,y0,y1,D-1,D+7,3))
    add('02_spine',q,'deep','z')
def threaded_void():
    # Preserve Jubilee's pitch fractions. Radial form is a fit hypothesis
    # derived from the reported male crest OD. It is not a measured flank.
    p,r,big,h=pitch,profile_radius,major,thread_length
    # Small intersection with core avoids a zero-thickness seam.
    eps=.08
    m=.3125*p/(big-r)
    a=.375*p+eps*m
    path=cq.Wire.makeHelix(p,h+4,r)
    profile=cq.Workplane('XZ').polyline([(r-eps,-a),(big,-p/16),(big,p/16),(r-eps,a)]).close()
    helix=profile.sweep(path,isFrenet=True).val().translate((0,0,-2))
    helix=helix.rotate((0,0,0),(0,1,0),90).translate((0,py,H))
    return X(-2,h+.2,minor,py,H),helix
def cartridge():
    q=box(0,30,-13,33,D+6,H+16,4,'|X')
    # Integral nose, no extra fasteners. The rear face prints on the bed.
    q=q.fuse(X(seat,1,11.9,py,H),box(seat,1,cy-4.6,py-6,H-6.5,H+6.5,1.8,'|X'))
    # Lead-out and transition to the old Ø18.006 return bore.
    end=seat+thread_length
    q=q.cut(X(end,31,major+.05,py,H))
    q=q.cut(cq.Solid.makeCone(major+.05,P['return_bore_radius'],1.8,(end,py,H),(1,0,0)))
    q=q.cut(X(end+1.8,31,P['return_bore_radius'],py,H))
    for cutter in reversed(threaded_void()):q=q.cut(cutter.translate((seat,0,0)))
    cham=thread['entry_chamfer']
    q=q.cut(cq.Solid.makeCone(major+.15,minor-.05,cham,(seat,py,H),(1,0,0)))
    w,h=P['channel_depth']/2,P['channel_height']/2
    q=q.cut(B(seat-1,31,cy-w,cy+w,cz-h,cz+h))
    for _,_,r,_ in rows:q=q.cut(X(-1,31,P['rod_bore']/2,r,H))
    for x,y in socket_fix:q=q.cut(Z(D+5,D+13,m3,x,y))
    # Keep full guide length and load path, relieve the free lower corners
    q=q.cut(box(-1,31,-10,-3,H+7,H+13,2,'|X'))
    add('03_receiver',q,'cloud','-x',(-34,0,0))
def drives():
    q=box(99,106,-34,31,D+6,H+17,3,'|X')
    for n,y,r,u in rows:
        q=q.cut(X(98,107,11.35,y,H),Z(D+5,D+13,m3,102.5,y))
        # Motor pilot relief is full depth, so provide a forward bridge over it for rail.
        metal=box(106,140,y-14.1,y+14.1,H-14.1,H+14.1,1.5,'|X').fuse(X(104,106,11,y,H))
        metal=metal.cut(X(103,141,2.65,y,H))
        for i,(dy,dz) in enumerate([(-1,-1),(-1,1),(1,1),(1,-1)]):
            a,b=y+dy*11.5,H+dz*11.5
            q=q.cut(X(98,107,1.45,a,b));metal=metal.cut(X(105,110,1.25,a,b))
            add(n+'_M2p5x10_'+str(i),X(99,109,1.25,a,b).fuse(X(96.5,99,2.3,a,b).cut(X(96,97.8,1.1,a,b))),'metal',shift=(5,0,0))
        add(n+'_motor',metal,'motor',shift=(44,0,0))
        add(n+'_rail',X(23,103,2,r,H),'metal',shift=(0,0,12))
    for _,_,r,_ in rows:
        q=q.fuse(X(96,103.5,4.4,r,H)).cut(X(95,104,P['rod_bore']/2,r,H))
    add('04_bridge',q,'cloud','-x',(18,0,0))
def shuttle(n,y,r,u):
    isP=n=='P';col='aqua' if isP else 'amber'
    shift=(0,26,27) if isP else (0,-30,27)
    a,b=(y-6.75,32.5) if isP else (y-6.75,blade)
    q=box(u,u+19,a,b,H-8,H+8,2,'|X')
    if not isP:
        w=M['G_tip_thickness'];h=M['F_rod_width']/2
        t=B(blade_front,u+3,blade-w,blade,cz-h,cz+h)
        # Origin of aperture is driven by the measured edge margin.
        edge=blade_front+M['J_end_to_window']; e=M['I_window_across']/2
        t=t.cut(B(edge,edge+M['H_window_axial'],blade-w-1,blade+1,cz-e,cz+e))
        # Outward relief for the hook barb. Full-thickness side rails.
        rim=U['side_rim']
        t=t.cut(B(blade_front-1,latch+5,blade-w-1,blade-U['web'],cz-h+rim,cz+h-rim))
        q=q.fuse(t)
    q=q.cut(X(u+5,u+20,2.6,y,H),X(u-1,u+20,P['bearing_bore']/2,r,H),
            Z(H+1,H+9,1.25,u+10,y),Z(H-9,H-5.85,1.6,u+13,y))
    add('05_ram' if isP else '06_finger',q,col,'x' if isP else '-y',shift,n)
    add(n+'_screw',X(u+5,u+105,2.5,y,H).cut(B(u+7,u+13,y-3,y+3,H+2,H+3)),'steel',shift=shift,axis=n)
    add(n+'_lock',Z(H+2,H+8,1.245,u+10,y),'metal',shift=shift,axis=n)
    add(n+'_LM4UU',X(u+3.5,u+15.5,4,r,H).cut(X(u,u+18,2.01,r,H)),'steel',shift=shift,axis=n)
    add(n+'_magnet',Z(H-8,H-6,1.5,u+13,y),'red',shift=shift,axis=n)
def shell():
    # PCB sits component side up towards the mechanism (-Z)
    q=box(-4,175,-39,39,D+6,121,8).cut(box(-2.1,173.1,-37.1,37.1,D+5,119,6.1))
    q=q.cut(box(-6,2,-7,34,D+5,H+15,4,'|X'))
    for i,(x,y) in enumerate(lid_fix):
        end=38 if y>0 else -38
        # isolated boss and tangential web to shell
        q=q.fuse(Z(D+6,120,4.45,x,y),B(x-2,x+2,min(end,y),max(end,y),D+6,120))
        q=q.cut(Z(D+5,D+13,m3,x,y))
    for x in [12,20,28,116,124,132,140,148]:
        q=q.cut(box(x-1.85,x+1.85,-40,-35,68,90,1.7,'|Y'))
        if x>100:q=q.cut(box(x-1.85,x+1.85,35,40,68,90,1.7,'|Y'))
    for x in [49,57,65]:
        q=q.cut(box(x-1.7,x+1.7,35,40,71,89,1.5,'|Y').rotate((x,0,80),(x,1,80),-20))
    board=B(49,149,-30,30,114,115.6)
    for x in (53,145):
        for y in (-26,26):
            q=q.fuse(Z(115.6,120,3.65,x,y)).cut(Z(115,120,1.05,x,y))
            board=board.cut(Z(113,116,1.5,x,y))
            add('PCB_fix_%s_%s'%(x,y),Z(114,119,1.04,x,y).fuse(Z(112.5,114,2.45,x,y)),'metal',shift=(0,0,44))
    add('07_cover',q,'cloud','-z',(0,0,76))
    add('perfboard',board,'pcb',shift=(0,0,44))
    for n,a,b,c,d,e,col in [
       ('Pico2',59,110,5,26,107,'pcb'),('MAX3485',116,126,8,18,105,'motor'),
       ('buck',130,144,5,19,107,'aqua'),('P_A4988',60,81,-25,-9,104,'red'),
       ('E_A4988',93,114,-25,-9,104,'red')]:
        add(n,B(a,b,c,d,e,114),col,shift=(0,0,44))
    for x in [86,119]:
        add('C_'+str(x),Z(100,114,4.1,x,-17),'steel',shift=(0,0,44))
def interfaces():
    # Blue sleeve and cone are clearance allocations. The moving clearance envelope uses C, D1 and D2.
    a=-U['nozzle_space_budget'];b=-U['sleeve_length_budget']
    add('SPACE_cone',X(a,-1,4.5,py,H).fuse(X(-29,-1,6.5,py,H),X(-1,0,10,py,H)).translate((seat,0,0)),'steel',shift=(-82,0,0))
    sleeve=X(b,-34,6,py,H).fuse(cq.Solid.makeCone(6,11,11,(-34,py,H),(1,0,0)),
                    X(-23,-3,11,py,H)).cut(X(b-1,-33,5,py,H),cq.Solid.makeCone(5,7.7,4,(-33,py,H),(1,0,0)),X(-29,-2,7.7,py,H))
    # A locating tongue illustrates aperture registration only. No inferred barb shape.
    k=U['window_center_from_seat']
    sleeve=sleeve.fuse(B(k-1.4,k+1.4,cy-1.1,py-9,cz-.53,cz+.53))
    add('SPACE_sleeve',sleeve.translate((seat,0,0)),'donor',shift=(-82,0,0),axis='E')
    # Use the widest reported OD across the swept space. White tube diameter is unknown.
    add('SPACE_P_clearance',X(seat+M['B_thread_length']+P['slide_travel_screen_P'],
         seat+M['C_seat_to_pusher'],stack_OD/2,py,H),'ghost',shift=(-30,0,0),axis='P')
def design():
    for d in (parts,refs,poses,paint,explode,motion):d.clear()
    mounting();spine();cartridge();drives()
    for row in rows:shuttle(*row)
    shell();interfaces()
def for_print(n,s):
    p=poses[n]
    if p!='z':
        ax,ang={'-z':((1,0,0),180),'x':((0,1,0),-90),'-x':((0,1,0),90),'y':((1,0,0),90),'-y':((1,0,0),-90)}[p]
        s=s.rotate((0,0,0),ax,ang)
    b=s.BoundingBox()
    return s.translate((-b.xmin,-b.ymin,-b.zmin))
def export():
    design()
    a=cq.Assembly(name='Wingman_V5')
    folder=ROOT/'parts';folder.mkdir(exist_ok=True)
    for n,s in parts.items():
        s.exportStep(str(folder/(n+'.step')))
        a.add(s,name=n,color=cq.Color(*colors[paint[n]]))
        path=folder/(n+'.stl')
        for_print(n,s).exportStl(str(path),tolerance=.025,angularTolerance=.095,relative=False,parallel=False)
        m=tm.load_mesh(path)
        m.update_faces(m.nondegenerate_faces())
        m.remove_unreferenced_vertices()
        print(n,m.extents.round(2),m.is_volume,m.body_count,round(s.Volume()/1000,2),flush=True)
        assert m.is_volume and m.body_count==1,n
        m.export(path)
    for n,(s,c) in refs.items():a.add(s,name='REF_'+n,color=cq.Color(*colors[c]))
    a.export(str(ROOT/'Wingman_V5.step'))
    (ROOT/'evidence/layout.json').write_text(json.dumps({n:dict(color=colors[paint[n]],explode=explode[n],axis=motion[n]) for n in paint},indent=1))
if __name__=='__main__':export()
