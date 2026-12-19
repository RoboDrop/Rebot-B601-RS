"""Closed meshes for offline browser. GLB uses metres with +Y up."""
from validate import mesh
from build import *
def save():
    design()
    t=tm.Scene()
    for n,s in {**parts,**{n:s for n,(s,c) in refs.items()}}.items():
        m=mesh(s,n)
        m.apply_scale(.001)
        m.apply_transform(tm.transformations.rotation_matrix(math.pi/2,[1,0,0]))
        m.visual=tm.visual.TextureVisuals(material=tm.visual.material.PBRMaterial(
            baseColorFactor=[round(a*255) for a in colors[paint[n]]]+[255],
            metallicFactor=.28 if paint[n] in ['steel','metal'] else .03,roughnessFactor=.56))
        t.add_geometry(m,geom_name=n,node_name=n)
    file=ROOT/'Jubilee_V53.glb';t.export(file)
    r=tm.load_scene(file)
    assert len(r.geometry)==len(parts)+len(refs)
    print(r.extents,len(r.geometry))
    # Mass budget, not controller input
    groups=[]
    def item(n,g,pos):groups.append([n,round(g,1),[round(float(i),2) for i in pos]])
    estimates=json.loads((ROOT/'evidence/slices.json').read_text())
    masses=[v['PLA_g'] for v in estimates.values()]
    for n,mass in zip(['Jubilee_body','P_Jubilee_connector','E_Jubilee_connector'],[masses[0],masses[1]/2,masses[1]/2]):
        item(n,mass,originals[n].center_mass)
    total=sum(parts[n].Volume() for n in poses if not n.startswith('04'))
    for n in poses:
        item(n,masses[3] if n.startswith('04') else masses[2]*parts[n].Volume()/total,parts[n].Center().toTuple())
    item('P motor',34,[A+68,-.255,L+20.83])
    item('E motor',34,[A+E+7.5,ey,ez])
    item('Wingman tool part',156,[0,0,-11.56])
    item('M8 module placement allowance',24,[0,-40,-6])
    item('Pigtail, perfboard, modules and wiring',55,[A+100,0,117])
    item('M6 screws with washers',38,[0,0,7])
    item('Other fasteners and inserts',24,[0,0,57])
    item('Donor carried parts allowance',38,[A-18,py,H])
    w=sum(g for _,g,_ in groups)
    com=np.average([v for _,g,v in groups],axis=0,weights=[g for _,g,v in groups])
    result={'scope':'Estimate for empty assembly, no disposable tip. Verify scale, balance, cable forces and load independently. Tool face coordinates, mm, grams.', 'items':groups,'total_g':w,'com_mm':com.round(2).tolist(),'gravity_moment_upper_Nm_at_face':round(9.81*w*np.linalg.norm(com)*1.e-6,3)}
    print(result)
    (ROOT/'evidence/mass.json').write_text(json.dumps(result,indent=2)+'\n')
if __name__=='__main__':save()
