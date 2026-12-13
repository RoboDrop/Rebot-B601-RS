"""Closed meshes for the offline viewer. Coords change from mm, +Z down to GLB metres, +Y up."""
from build import *
def save():
    design()
    t=tm.Scene()
    for n,s in {**parts,**{n:s for n,(s,c) in refs.items()}}.items():
        v,f=s.tessellate(.03,.12)
        m=tm.Trimesh([p.toTuple() for p in v],f)
        m.update_faces(m.nondegenerate_faces())
        assert m.is_volume,n
        m.apply_scale(.001)
        m.apply_transform(tm.transformations.rotation_matrix(math.pi/2,[1,0,0]))
        m.visual=tm.visual.TextureVisuals(material=tm.visual.material.PBRMaterial(
            baseColorFactor=[round(a*255) for a in colors[paint[n]]]+[255],
            metallicFactor=.28 if paint[n] in ['steel','metal'] else .03,roughnessFactor=.56))
        t.add_geometry(m,geom_name=n,node_name=n)
    file=ROOT/'Wingman_V5.glb';t.export(file)
    r=tm.load_scene(file)
    assert len(r.geometry)==len(parts)+len(refs)
    print(r.extents,len(r.geometry))
    # Mass budget, not controller input
    groups=[]
    def item(n,g,pos):groups.append([n,g,[round(float(i),2) for i in pos]])
    def weight(names,mass):
        a=[parts[n] for n in names]
        return np.average([s.Center().toTuple() for s in a],axis=0,weights=[s.Volume() for s in a])
    for ns,g in [(('03_receiver','06_finger','05_ram'),54),(('01_mount','02_spine','04_bridge'),119),(('07_cover',),117)]:
        item(' '.join(ns),g,weight(ns,g))
    item('11N motors incl. screws',244,[A+122,-1.5,H])
    item('Wingman tool part',156,[0,0,-11.56])
    item('M8 module placement allowance',24,[0,-40,-6])
    item('Pigtail, perfboard, modules and wiring',55,[A+100,0,102])
    item('Rods and bushings',22,[A+64,9,H])
    item('M6 screws with washers',38,[0,0,7])
    item('Remaining hardware',24,[0,0,57])
    item('Donor carried parts allowance',38,[A+seat-18,py,H])
    w=sum(g for _,g,_ in groups)
    com=np.average([v for _,g,v in groups],axis=0,weights=[g for _,g,v in groups])
    result={'scope':'Estimate for empty assembly, no disposable tip. Verify scale, balance, cable forces and load independently. Tool face coordinates, mm, grams.', 'items':groups,'total_g':w,'com_mm':com.round(2).tolist(),'gravity_moment_upper_Nm_at_face':round(9.81*w*np.linalg.norm(com)*1.e-6,3)}
    print(result)
    (ROOT/'evidence/mass.json').write_text(json.dumps(result,indent=2)+'\n')
if __name__=='__main__':save()
