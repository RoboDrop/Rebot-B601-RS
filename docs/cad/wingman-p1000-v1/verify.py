"""Nominal geometry and reserved motion checks, no live execution."""
from build import *
from itertools import combinations
import numpy as np
import trimesh as tm

def touching(a,b):
    A=a.BoundingBox(); B=b.BoundingBox()
    return all(getattr(A,k+'max')>getattr(B,k+'min')+1.e-6 and getattr(B,k+'max')>getattr(A,k+'min')+1.e-6 for k in 'xyz')
def common(a,b):
    if not touching(a,b):return 0.
    return sum(abs(s.Volume()) for s in a.intersect(b).Solids())
def verify():
    design()
    report={'scope':'Prototype geometry only. Reference solids are envelopes. Fasteners except as noted, cables, loaded flex, actual donor, latch, robot and electronics fit not proven.'}
    solids={n:s for n,s in parts.items() if not n.startswith('gauge')}
    objects={**solids,**{n:s for n,(s,c) in refs.items() if c!='tip'}}
    stats={}
    for name,s in parts.items():
        path=ROOT/('gauges' if name.startswith('gauge') else 'print')
        m=tm.load_mesh(path/(name+'.stl'))
        step=cq.importers.importStep(str(path/(name+'.step'))).val()
        assert m.is_volume and m.body_count==1 and all(m.extents<[250,210,210]),name
        assert step.isValid() and len(step.Solids())==1 and abs(s.Volume()-step.Volume())<.1,name
        stats[name]={'print_xyz_mm':m.extents.round(2).tolist(),'solid_cm3':round(s.Volume()/1e3,2)}
    report['validated_prints']=stats
    report['total_printed_solid_cm3_excluding_gauges']=round(sum(s.Volume() for s in solids.values())/1e3,2)
    fails=[]
    for n,m in combinations(objects,2):
        vol=common(objects[n],objects[m])
        if vol>1.e-4:fails.append([n,m,round(vol,4)])
    report['parked_overlaps_mm3']=fails
    # Conservative swept prisms include the full crosshead, not just the endpoints.
    # Rod, screw and magnet interfaces are intentional, checked separately.
    reserved={}
    for i,(name,h,travel) in enumerate([('08_plunger_slide',z,L['piston_max_sweep']),('09_eject_slide',ez,L['eject_max_sweep'])]):
        sweep=box(park-travel,park+14,-25,25,h-8,h+8)
        if i:
            sweep=sweep.fuse(box(park-setback-travel,park-setback+7,-6,6,h-rise-4,h+6),
                box(park-setback+5-travel,park+1,-6,6,h-5,h+6))
        omit={name,f'rod_{i}_-1',f'rod_{i}_1',f'screw_{i}','eject_button' if i else 'button'}
        collisions={n:round(common(sweep,s),5) for n,s in objects.items() if n not in omit and touching(sweep,s)}
        reserved[name]={'travel_including_gap_mm':travel,'interference_mm3':collisions,
          'min_screw_beyond_motor_mm':park+4+F['screw_length']-travel-(back+F['motor_length']),
          'min_guide_past_slide_mm':park-travel-(back+12-75)}
        assert reserved[name]['min_screw_beyond_motor_mm']>4 and reserved[name]['min_guide_past_slide_mm']>0
        for j in (-1,1):
            assert common(parts[name],cx(2,park-5,park+20,19*j,h))<1e-5
    report['swept_bounds']=reserved
    # Supplier CAD remains local. Omit supplier check if running standalone.
    source=ROOT.parent/'triplea-wingman/source/8412/8412/8412.STEP'
    if source.exists():
        wm=cq.importers.importStep(str(source)).val().translate((7.043051796859,6.923215189213,4.471143722534))
        wm=rot(wm.rotate((0,0,0),(1,0,0),-90),-yaw)
        report['tool_side_8412_vs_flange_mm3']=round(common(wm,parts['01_flange']),6)
    else:report['tool_side_8412_vs_flange_mm3']=None
    for a,b in boltholes():
        assert abs(b)>13.6
        assert common(parts['01_flange'],cz(6.1,10,21,a,b))<1e-5
    report['M6_key_to_rail_min_mm']=round(min(abs(b) for a,b in boltholes())-10-3,3)
    # Conservative beam, infinitely long, upper edge level with underside of plate.
    # Use real part cross sections transformed relative to the provisional slot.
    outer={}
    for name,solid in objects.items():
        s=rot(solid,yaw-W['holder_yaw_deg'])
        b=s.BoundingBox()
        if b.zmin>=W['beam_depth']:continue
        bb=s.intersect(box(-400,400,-300,300,-2.6,W['beam_depth']))
        if bb.Solids():outer[name]=round(bb.BoundingBox().ymax,2)
    ext=max(outer.values())
    report['wood']={'depth_mm':W['beam_depth'],'max_outreach_mm':outer,
        'nominal_gap_mm_by_edge_offset':{str(y):round(y-ext,2) for y in W['edge_offsets_in_holder_frame']}}
    low=max(o.BoundingBox().zmax for o in objects.values())+6
    report['deepest_below_coupling_mm']=round(low,2)
    report['nominal_table_gap_mm_by_coupling_height']={str(a):round(a-low,2) for a in W['coupling_to_table']}
    report['zero_overlap_pass']=not fails and not any(sum(t['interference_mm3'].values())>1e-4 for t in reserved.values()) and (report['tool_side_8412_vs_flange_mm3'] or 0)<1e-4
    print(json.dumps(report,indent=2))
    assert report['zero_overlap_pass'],'review nominal clashes'
    (ROOT/'validation.json').write_text(json.dumps(report,indent=2)+'\n')
if __name__=='__main__':verify()
