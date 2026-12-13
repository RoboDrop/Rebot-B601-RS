"""Offline fit prototype in mm. No robot imports, connection or motion.
Origin at metal tool mounting face. Z points to table. +X toward motors.
Wingman hole pattern rotated into the rail frame. Export STL in print poses.
"""
import math, json
from pathlib import Path
import cadquery as cq

ROOT=Path(__file__).resolve().parent
P=json.loads((ROOT/'parameters.json').read_text())
F,L,D,W=(P[k] for k in ('fixed','layout','donor_estimates_replace_after_dry_fit','wood_scenarios'))
x0=L['plunger_rest_x']
z=L['plunger_z']
ez=z+L['motor_spacing']
yaw=L['yaw_deg']
rt=L['rail_top']
rb=rt+20
face=x0+28
back=face+5
park=x0+L['park_gap']
setback=D['ejector_setback_from_button']
rise=L['motor_spacing']-D['ejector_drop_below_axis']
hook=x0-D['hook_rear_from_button']
parts={}
refs={}
poses={}
def vec(p): return cq.Vector(*p)
def box(x,X,y,Y,h,H):
    assert x<X and y<Y and h<H
    return cq.Solid.makeBox(X-x,Y-y,H-h,vec((x,y,h)))
def cyl(r,a,b,p,axis):
    v=[*p]; v.insert(axis,a)
    return cq.Solid.makeCylinder(r,b-a,vec(v),vec([int(i==axis) for i in range(3)]))
def cz(r,a,b,x=0,y=0):return cyl(r,a,b,(x,y),2)
def cx(r,a,b,y,h):return cyl(r,a,b,(y,h),0)
def cy(r,a,b,x,h):return cyl(r,a,b,(x,h),1)
def rot(s,ang):return s.rotate((0,0,0),(0,0,1),ang)
def hexnut(x,y,h,H,af):
    return cq.Workplane('XY',origin=(x,y,h)).polygon(6,af*2/math.sqrt(3)).extrude(H-h).val()
def rounded(x,X,y,Y,h,H,r,axis='Z'):
    return cq.Workplane(obj=box(x,X,y,Y,h,H)).edges('|'+axis).fillet(r).val()
def add(name,solid,pose='z'):
    s=solid.clean()
    assert len(s.Solids())==1 and s.isValid(), name
    parts[name]=s; poses[name]=pose
def ref(name,solid,cat='metal'):
    refs[name]=(solid,cat)
def boltholes():
    for angle in (45,135,225,315):
        a=math.radians(angle-yaw)
        yield 25*math.cos(a),25*math.sin(a)
def flange():
    plate=cz(34,0,10).fuse(cz(15.6,-2.1,0),cq.Solid.makeCone(15.2,15.6,.4,vec((0,0,-2.5))),
        rounded(-30,30,-7.5,7.5,9,rt,3))
    for x,y in boltholes():plate=plate.cut(cz(3.35,-4,26,x,y))
    for x in (-19,19):
        plate=plate.cut(cz(2.75,-4,rt+1,x),cz(4.9,-4,rt-8,x))
    plate=plate.cut(rot(cz(3.2,-1,5.5,0,-25),-yaw))
    add('01_flange',plate,'-z')
def saddle(i,station,diam):
    # Two independently replaceable clamps on fixed handle. Relief faces the ejector.
    x=x0-station
    r=diam*.5+D['radial_liner_allowance']
    assert 10<=r<=18
    hi=rounded(x-9,x+9,-11,11,rb,z-1.5,2).fuse(rounded(x-9,x+9,-28,28,z-21,z-1.5,3))
    lo=rounded(x-9,x+9,-28,28,z+1.5,z+26,3)
    bore=cx(r,x-12,x+12,0,z)
    hi=hi.cut(bore,cz(2.75,rb-1,z,x),cz(5.1,rb+5,z,x))
    # Recess fastener heads into the jaw. Leave the bottom of the U continuous.
    lo=lo.cut(bore,box(x-10,x+10,-7.5,7.5,z+1,z+21))
    for y in (-22,22):
        hi=hi.cut(cz(2.25,z-26,z,x,y),hexnut(x,y,z-22,z-17,7.35))
        lo=lo.cut(cz(2.25,z,z+28,x,y),cz(4.55,z+17,z+28,x,y))
    add(f'0{2*i+2}_saddle_{i+1}',hi,'x')
    add(f'0{2*i+3}_strap_{i+1}',lo,'x')
def stop():
    # Set against a stationary finger rest. Mount and adjust with donor out.
    s=rounded(hook,hook+18,-9.5,9.5,rb,z-13,2)
    s=s.cut(cz(2.75,rb-1,z,hook+9),cz(5.1,rb+5,z,hook+9))
    add('06_hook_stop',s)
def bridge():
    # Face plate with rear guide-rod sockets and a rail shoe.
    t=rounded(face,back,-24,24,rb,ez+16,3,'X')
    t=t.fuse(box(face,back+43,-10,10,rb,rb+7))
    for x in (back+10,back+33):t=t.cut(cz(2.75,rb-1,rb+9,x))
    # Rear side webs stiffen both motor seats against the plunger/eject reaction.
    for y in (-22.9,15.1):
        t=t.fuse(box(back-1,back+12,y,y+7.8,rb+2,ez+11))
    t=t.fuse(box(face,back+12,-22.9,22.9,rb+2,rb+7))
    # The top reinforcement must leave the 2020 mounting bolts accessible.
    t=t.cut(cz(2.75,rb-1,rb+9,back+10))
    for h in (z,ez):
        t=t.cut(cx(11.35,face-2,back+2,0,h))
        for sign in (-1,1):
            y=sign*F['motor_hole_pitch']/2
            for j in (-1,1):
                t=t.cut(cx(1.45,face-1,back+1,y,h+j*F['motor_hole_pitch']/2))
            y=sign*19
            t=t.cut(cx(2.075,face-1,back+13,y,h))
    # Side fin takes packaged Hall sensors on its INNER skin.
    t=t.fuse(box(face-28,back,-31,-28.5,z-9,ez+9),box(face,back,-30,-22,z-9,ez+9))
    for h in (z,ez):
        for v in (-4.5,4.5):
            t=t.cut(box(face-25,face-10,-32,-27,h+v-1,h+v+1))
    # Triangular webs outboard of the motor, clear of guide rods and wire exit.
    for y in (-9.5,6.5):
        wire=cq.Wire.makePolygon([vec((back-.5,y,rb+6.5)),vec((back+12,y,rb+6.5)),
            vec((back-.5,y,z-16))],close=True)
        t=t.fuse(cq.Solid.extrudeLinear(wire,[],vec((0,3,0))))
    add('07_motor_bridge',t,'z')
def slider(name,h,eject):
    # 4 mm floor seats end of screw. Side magnet while screw lock enters from below.
    a=park
    s=rounded(a,a+14,-25,25,h-8,h+8,1.5,'X')
    for y in (-19,19):
        s=s.cut(cx(2.16,a-1,a+15,y,h))
    s=s.cut(cx(2.6,a+4,a+16,0,h),cz(1.25,h,h+10,a+9),cy(1.6,-26,-22.9,a+7,h))
    if eject:
        x=a-setback
        assert setback>14 and 4<=rise<=14
        s=s.fuse(box(x,x+7,-6,6,h-rise-4,h+6),box(x+5,a+1,-6,6,h-5,h+6))
    add(name,s,'x' if not eject else '-z')
def electronics():
    # A vertical tray on the open (negative Y) side, flat for perfboard standoffs.
    b=rounded(-97,11,-34,-30,rt,rt+62,4,'Y')
    for x in [-85,-5]:
        b=b.fuse(box(x-8,x+8,-32,-10,rt+2,rt+18))
        b=b.cut(cy(2.75,-38,-9,x,rt+10),cy(5.1,-38,-16,x,rt+10))
    for x in [-88,2]:
        for h in [rt+23,rt+56]:
            b=b.cut(cy(1.75,-38,-28,x,h))
    for x in [-75,-48,-21]:
        b=b.cut(rounded(x-10,x+10,-37,-29,rt+24,rt+55,3,'Y'))
    add('10_board_tray',b,'y')
def gauge():
    # Two light, slide-on hands-off envelope checks. No liquid or powered arm.
    for i,(x,lo,hi,width) in enumerate([(-84,rb,z+26,56),(106,rb,ez+16,62)]):
        s=box(x-3,x+3,-width/2,width/2,lo+10,hi)
        s=s.cut(box(x-4,x+4,-width/2+3.5,width/2-3.5,lo+14,hi-4))
        s=s.fuse(box(x-9,x+9,-9,9,lo,lo+12))
        s=s.cut(cz(2.75,lo-2,lo+16,x),cz(5.1,lo+5,hi+1,x))
        add('gauge_'+('nose' if i==0 else 'drive'),s,'x')
def references():
    # Simplified space reservations only. No manufacturer model is reproduced.
    rail=box(L['rail_x_min'],L['rail_x_max'],-10,10,rt,rb)
    for k in range(4):
        groove=box(L['rail_x_min']-1,L['rail_x_max']+1,-3,3,rt-1,rt+4)
        rail=rail.cut(groove.rotate((0,0,rt+10),(1,0,rt+10),90*k))
    ref('rail',rail)
    for i,h in enumerate((z,ez)):
        side=F['motor_max_width']/2
        ref(f'motor_{i}',rounded(back,back+F['motor_length'],-side,side,h-side,h+side,2,'X').fuse(cx(11,back-2,back,0,h)).cut(cx(2.51,back-3,back+F['motor_length']+1,0,h)),'motor')
        ref(f'screw_{i}',cx(2.5,park+4,park+4+F['screw_length'],0,h))
        for j in (-1,1):
            ref(f'rod_{i}_{j}',cx(2,back+12-75,back+12,19*j,h))
    end=x0-F['catalogue_length']
    # Handle is intentionally only a proxy through the clamp stations.
    p1,p2=[x0-a for a in D['clamp_stations_from_button']]
    d1,d2=[diam/2 for diam in D['fixed_body_diameters']]
    assert p1+18<p2-18
    body=cx(d1,p1-16,p1+10,0,z).fuse(cq.Solid.makeCone(d1,d2,p2-p1-20,vec((p1+10,0,z)),vec((1,0,0))),cx(d2,p2-10,hook-8,0,z))
    body=body.fuse(box(hook-14,hook,-7,7,z-D['hook_reach_above_axis'],z-9))
    ref('grip',body,'donor')
    ref('lower',cx(10,p1-34,p1-16,0,z).fuse(cx(6.2,end+22,p1-34,0,z),cx(4,end,end+22,0,z)),'donor')
    ref('button',cx(8,x0-5,x0,0,z).fuse(cx(4.2,hook-8,x0-5,0,z)),'mark')
    # Approximate button stem to the fixed handle. The actual ejector must slide freely.
    button=box(x0-setback-13,x0-setback,-6,6,z+D['ejector_drop_below_axis']-5,z+D['ejector_drop_below_axis']+5)
    if x0-setback-13<hook-8:
        stem=cx(d2,x0-setback-13,min(x0-setback-5,hook-8),0,z)
        button=button.fuse(box(x0-setback-13,min(x0-setback-5,hook-8),-4,4,z+5,z+D['ejector_drop_below_axis'])).cut(stem)
    ref('eject_button',button,'mark')
    ref('board_space',box(-95,9,-57,-37,rt+18,rt+61),'board')
    ref('tip_only_in_use',cq.Solid.makeCone(.65,5,D['tip_projection_beyond_nozzle'],vec((end-D['tip_projection_beyond_nozzle'],0,z)),vec((1,0,0))),'tip')
def design():
    parts.clear();refs.clear();poses.clear()
    flange()
    for i,(station,d) in enumerate(zip(D['clamp_stations_from_button'],D['fixed_body_diameters'])):saddle(i,station,d)
    stop();bridge();slider('08_plunger_slide',z,False);slider('09_eject_slide',ez,True);electronics();gauge();references()
def for_print(name,s):
    a=poses[name]
    if a!='z':
        ax,ang={'-z':((1,0,0),180),'x':((0,1,0),-90),'-x':((0,1,0),90),'y':((1,0,0),90),'-y':((1,0,0),-90)}[a]
        s=s.rotate((0,0,0),ax,ang)
    b=s.BoundingBox()
    return s.translate((-b.xmin,-b.ymin,-b.zmin))
colors={'metal':(.59,.65,.70),'motor':(.18,.22,.26),'donor':(.20,.34,.49),'board':(.26,.48,.40),'mark':(.93,.65,.19),'tip':(.70,.83,.88),'print':(.10,.55,.59),'slide':(.94,.48,.17)}
def category(name):return 'slide' if 'slide' in name else 'print'
def export():
    design()
    assembly=cq.Assembly(name='P1000_fit_prototype')
    for name,s in parts.items():
        path=ROOT/('gauges' if name.startswith('gauge') else 'print')
        path.mkdir(exist_ok=True)
        for_print(name,s).exportStl(str(path/(name+'.stl')),tolerance=.035,angularTolerance=.09,relative=False)
        s.exportStep(str(path/(name+'.step')))
        if not name.startswith('gauge'):
            assembly.add(s,name=name,color=cq.Color(*colors[category(name)]))
    for name,(s,cat) in refs.items():
        if cat!='tip':assembly.add(s,name='REFERENCE_'+name,color=cq.Color(*colors[cat]))
    assembly.export(str(ROOT/'parked_assembly.step'))
    print(len(parts),'printable solids including gauges')
if __name__=='__main__':export()
