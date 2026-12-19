"""Assembly translations and E thread-up room. No tool motion or robot models."""
from validate import *
design()
geom={**parts,**{n:o for n,(o,c) in refs.items()}}
m={n:solid(s,n) for n,s in geom.items() if n not in originals}
tests={}
def entry(label,group,fixed,axis,delta):
    assert set(group).isdisjoint(fixed)
    lo=[0.,0.,0.];size=[.0001]*3
    lo[axis]=min(0.,delta);size[axis]=abs(delta)
    prism=mf.Manifold.cube(size).translate(lo)
    issues={};pairs=0
    for n in group:
        swept=m[n].minkowski_sum(prism)
        assert swept.status()==mf.Error.NoError
        for target in fixed:
            pairs+=1
            v=common(swept,m[target])
            if v>.001:issues[n+' / '+target]=round(v,6)
    tests[label]={'axis':'XYZ'[axis],'start_mm':delta,'pairs':pairs,'issues_mm3':issues}
    print(label,pairs,issues,flush=True)
p=[n for n in m if n.startswith(('03_','05_','P_','foot_M3nut_141','E_Hall')) and n not in ('P_Hall','P_A4988')]
slide=['07_E_slider','E_M25_nut','E_Nd_3x2']
rear=[n for n in m if n.startswith(('06_','E_M3x','foot_M3nut_161','E_25','E_output'))]
base=[n for n in m if n.startswith(('01_','02_','M4x12_','mount_M4','ear_M3nut','P_Hall','washer_','M6x16'))]
entry('Front feed through closed guide',slide,p,0,-43.)
entry('Lower both frames onto deck',p+slide+rear,base,2,48.)
entry('Lower wired cover',[n for n in m if n.startswith(('04_','PCB_','C_','cover_M3nut')) or n in ['perfboard','Pico2','buck','E_A4988','P_A4988','MAX3485']],p+slide+rear+base,2,85.)
for n in m:
    if n.startswith('mount_M4nut'):entry(n,[n],['01_mount'],1,14.)
    if n.startswith('ear_M3nut'):entry(n,[n],['02_deck'],2,-10.)
    if n.startswith(('cover_M3nut','foot_M3nut')):
        target='04_cover' if n.startswith('cover_') else '03_P_frame' if '141' in n else '06_E_frame'
        direction=(1 if float(n.split('_')[-1])>0 else -1)*(-1 if target=='04_cover' else 1)
        entry(n,[n],[target],1,12.*direction)
# Spin envelope of E motor behind a loose frame, leads free. Keep the flange
# clear of the rear face during assembly. No deck/cover or flange bolts yet.
spin=X(A+E,A+E+32,21.6,ey,EH)
sp=solid(spin,'spin')
intrusion={n:common(sp,m[n]) for n in p+slide if common(sp,m[n])>.001}
tests['Rotate E body behind rear frame']=dict(pairs=len(p+slide),issues_mm3=intrusion)
# Distances on the added closed bearing, separated from the motor's contact plane.
w=parts['03_P_frame'].intersect(B(A+134.5,A+142,ey-8,ey+8,EH-8,EH+8))
w=solid(w,'tail')
gaps={n:round(w.min_gap(m[n],8),4) for n in ('P_28LN24L01_233','P_511100660_exit','Pico2','buck')}
print('rear guide',gaps,'rotation',intrusion)
data=dict(results=tests,rear_guide_gap_capped_at_8_mm=gaps,exclusions='Isolated part entries. No wires, tools, donor or thread engagement. Spin envelope excludes captive shaft and leading pilot.')
(ROOT/'evidence/assembly.json').write_text(json.dumps(data,indent=2)+'\n')
assert all(not v['issues_mm3'] for v in tests.values())
