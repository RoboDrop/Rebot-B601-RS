"""Translate original triangles to MK3S coordinates. Source never welded or re-tessellated."""
from pathlib import Path
import hashlib, itertools, json, numpy as np, trimesh as tm
from zipfile import ZipFile
ROOT=Path(__file__).resolve().parents[1]
hashes=json.loads((ROOT/'evidence/Jubilee.json').read_text())['SHA256']
def raw(name):
    file=ROOT/'parts'/(name+'.stl')
    if file.name in hashes:
        assert hashlib.sha256(file.read_bytes()).hexdigest()==hashes[file.name],name
    rawmesh=tm.load_mesh(file,process=False)
    # Share exactly matching XYZ records for 3MF topology. No tolerance welding.
    vertices,index=np.unique(rawmesh.triangles.reshape(-1,3),axis=0,return_inverse=True)
    m=tm.Trimesh(vertices,index.reshape(-1,3),process=False)
    assert m.is_volume and np.array_equal(m.triangles,rawmesh.triangles)
    return m
def plate(dst,spec):
    sc=tm.Scene()
    for i,(name,x,y) in enumerate(spec):
        m=raw(name)
        m.units='mm'
        off=np.array([x-m.bounds.mean(0)[0],y-m.bounds.mean(0)[1],-m.bounds[0,2]])
        sc.add_geometry(m,geom_name=name+str(i),node_name=name+str(i),transform=tm.transformations.translation_matrix(off))
    file=ROOT/'MK3S'/(dst+'.3mf')
    sc.export(file)
    with ZipFile(file) as z:assert z.testzip() is None
    check=tm.load_scene(file,process=False)
    boxes=[];report=[]
    for node in check.graph.nodes_geometry:
        t,g=check.graph[node]
        m=check.geometry[g].copy()
        name,x,y=min(spec,key=lambda spec:np.linalg.norm(np.array(spec[1:])-(m.bounds.mean(0)+t[:3,3])[:2]))
        src=raw(name)
        assert np.allclose(t[:3,:3],np.eye(3)) and np.allclose((m.bounds.mean(0)+t[:3,3])[:2],[x,y],atol=.001)
        assert len(m.faces)==len(src.faces)
        err=float(abs(src.triangles-m.triangles).max())
        assert err<.00001,(name,err)
        m.apply_transform(t)
        m.process()
        assert m.is_volume and m.body_count==1 and abs(m.bounds[0,2])<.001,name
        assert (m.bounds[0,:2]>8).all() and m.bounds[1,0]<242 and m.bounds[1,1]<202
        boxes.append(m.bounds)
        report.append(dict(part=name,triangles=len(m.faces),max_coordinate_delta_before_placement_mm=err,position_mm=t[:3,3].tolist(),closed=True))
    assert len(boxes)==len(spec)
    for a,b in itertools.combinations(boxes,2):
        assert max(max(a[0]-b[1]),max(b[0]-a[1]))>=6
    print(dst,report)
    return report
if __name__=='__main__':
    plans={
      '01_existing':[('body',125,105)],
      '02_structure':[('02_deck',125,55),('01_mount',54,152),('06_E_frame',139,152),('05_P_clamp',204,146)],
      '03_frames':[('03_P_frame',65,85),('07_E_slider',141,85)],
      '04_cover':[('04_cover',125,105)],
      # R4 owners need only these three. The second line replaces the R4 split plate.
      'split/R5_reprint_only':[('03_P_frame',65,85),('07_E_slider',141,85),('06_E_frame',65,155)],
      'split/02B_clamp_and_ejector_frame':[('06_E_frame',139,152),('05_P_clamp',204,146)]}
    out={k:plate(k,v) for k,v in plans.items()}
    (ROOT/'evidence/plates.json').write_text(json.dumps(out,indent=2))
