"""Engineering estimates. No input from the arm, no configuration output."""
from build import *
design()
slices=json.loads((ROOT/'evidence/slices.json').read_text())
rows=[]
def add_mass(name,g,point):rows.append([name,round(g,3),[round(float(x),2) for x in point]])
add_mass('existing receiver',slices['01_existing']['PLA_g'],originals['Jubilee_body'].center_mass)
for plate,group in [('02_structure',['01_mount','02_deck','06_E_frame','05_P_clamp']),
                    ('03_frames',['03_P_frame','07_E_slider']),('04_cover',['04_cover'])]:
    total=sum(parts[n].Volume() for n in group)
    for n in group:add_mass(n,slices[plate]['PLA_g']*parts[n].Volume()/total,parts[n].Center().toTuple())
add_mass('P including screw',73.8,(A+F+15,py,H))
add_mass('E',34,(A+E+7,ey,EH))
add_mass('metal tool side',156,(0,0,-11.56))
for n,g,point in [('tool module',24,(0,-40,-6)),('pigtail and populated board',65,(A+99,0,120)),
    ('M6 hardware',38,(0,0,7)),('other hardware',42,(A+110,0,74)),('donor',38,(A-18,py,H))]:add_mass(n,g,point)
mass=sum(r[1] for r in rows)
com=np.average([r[2] for r in rows],weights=[r[1] for r in rows],axis=0)
# Phase vector amplitude, not the sum of two DC maxima. Nominal 12 V bus.
cold=.46**2*10.6+.50**2*7.2
hot=cold*1.07*(1+.00393*60)
misc=1+.2*5/.8+12**2/1000+.003*30
results=dict(scope='Rough static empty tool. Includes support filament, assumed stock and cable allowances. No measured load.',
    mass_lines_g_face_mm=rows,total_g=round(mass,2),face_COM_mm=com.round(2).tolist(),
    max_gravity_face_Nm=round(float(mass*9.80665*np.linalg.norm(com)*1e-6),3),
    new_filament_g=sum(v['PLA_g'] for k,v in slices.items() if not k.startswith('01')),
    loss_scenario=dict(cold_w=cold,hot_w=hot,other_w=misc,tool_input_w=hot+misc,
        current_at_11v_A=(hot+misc)/11,dual_DC_hot_plus_other_w=2*hot+misc))
print(results)
(ROOT/'evidence/budget.json').write_text(json.dumps(results,indent=2)+'\n')
