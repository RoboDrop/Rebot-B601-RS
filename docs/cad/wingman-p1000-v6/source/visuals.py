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
    file=ROOT/'V6_review.glb';t.export(file)
    r=tm.load_scene(file)
    assert len(r.geometry)==len(parts)+len(refs)
    print(r.extents,len(r.geometry))

if __name__=="__main__":save()
