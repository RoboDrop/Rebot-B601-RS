"""View-only GLB from the same colored solids as STEP. Units in the file are metres."""
from build import *
import tempfile
def save():
    design()
    t=tm.Scene()
    with tempfile.TemporaryDirectory() as d:
        path=Path(d)/'p.stl'
        for n,(s,c) in list((key,(v,paint[key])) for key,v in parts.items())+list(refs.items()):
            s.exportStl(str(path),tolerance=.035,angularTolerance=.14,relative=False,parallel=False)
            m=tm.load_mesh(path)
            m.update_faces(m.nondegenerate_faces())
            assert m.is_volume
            m.unmerge_vertices()
            m.apply_scale(.001)
            m.apply_transform(tm.transformations.rotation_matrix(math.pi/2,[1,0,0]))
            m.visual=tm.visual.TextureVisuals(material=tm.visual.material.PBRMaterial(
                baseColorFactor=[round(a*255) for a in colors[c]]+[255],
                metallicFactor=.45 if c=='metal' else .03,roughnessFactor=.53))
            t.add_geometry(m,geom_name=n,node_name=n)
    file=ROOT/'Wingman_ONiLAB_V4.glb';t.export(file)
    r=tm.load_scene(file)
    assert len(r.geometry)==len(parts)+len(refs)
    print(r.extents,len(r.geometry))
if __name__=='__main__':save()
