"""Fit screen only. Retained interfaces do not imply tolerance or load approval."""
from build import *
import numpy as np, trimesh as tm
import itertools, manifold3d as mf
def mesh(s,name):
    v,f=s.tessellate(.035,.12)
    m=tm.Trimesh([p.toTuple() for p in v],f)
    m.update_faces(m.nondegenerate_faces())
    assert m.is_volume,name
    a=mf.Manifold(mf.Mesh(np.asarray(m.vertices,np.float32),np.asarray(m.faces,np.uint32)))
    assert a.status()==mf.Error.NoError and not a.is_empty(),name
    return a
def common(a,b):
    A=a.bounding_box();B=b.bounding_box()
    if any(A[i]>=B[i+3]-1e-5 or B[i]>=A[i+3]-1e-5 for i in range(3)):return 0
    return (a^b).volume()
def clear_diameter(mesh,centre):
    """Largest straight concentric cylinder through the entire triangulated socket."""
    # Project all triangles onto the plane normal to the insertion axis.
    tri=mesh.triangles[:,:,:2]-centre
    end=np.roll(tri,-1,axis=1)
    cross=tri[:,:,0]*end[:,:,1]-tri[:,:,1]*end[:,:,0]
    assert not np.any((cross.min(axis=1)>0)|(cross.max(axis=1)<0)), "Entry blocked"
    # Origin outside every triangle, so nearest point is on a projected edge.
    d=end-tri
    t=np.clip(-(tri*d).sum(axis=2)/np.maximum((d*d).sum(axis=2),1e-24),0,1)
    return 2*float(np.linalg.norm(tri+t[:,:,None]*d,axis=2).min())

def check():
    design()
    objs={**parts,**{n:s for n,(s,c) in refs.items()}}
    m={n:mesh(s,n) for n,s in objs.items()}
    failures={};combos=0
    grid={'':[0.],'P':np.arange(0,P['slide_travel_screen_P']+.01,.5),'E':np.arange(0,P['slide_travel_screen_E']+.01,.5)}
    for k,h in itertools.combinations(m,2):
        seen=set()
        for u in grid[motion[k]]:
            for v in grid[motion[h]]:
                if motion[k]==motion[h] and u!=v:continue
                if u-v in seen:continue
                seen.add(u-v);combos+=1
                vol=common(m[k].translate((-u,0,0)),m[h].translate((-v,0,0)))
                if vol>.002 and vol>failures.get(k+' vs '+h,[0])[0]:
                    failures[k+' vs '+h]=[round(vol,4),float(u),float(v)]
    print(failures,flush=True)
    sizes={}
    def nozzle_plane(n):
        # Tessellation can inflate the OCC bounding box. Use the exact end face.
        return min(f.Center().x for f in parts[n].Faces() if f.geomType()=='PLANE')
    measurements={'pitch_input_mm':pitch,'thread_depth_mm':thread_length,
       'ram_to_seat_mm':round(nozzle_plane('05_ram')-nozzle_plane('03_receiver'),5),
       'ring_and_spring_clearance_envelope_OD_mm':round(2*next(e.radius() for e in refs['SPACE_P_clearance'][0].Edges() if e.geomType()=='CIRCLE'),4),
       'guide_clearance_total_width_thickness_mm':[round(P['channel_height']-M['F_rod_width'],4),round(P['channel_depth']-M['G_tip_thickness'],4)],
       'thread_sections_depth_minor_major_diameter_mm':[]}
    assert abs(measurements['ram_to_seat_mm']-M['C_seat_to_pusher'])<1e-4
    assert min(measurements['guide_clearance_total_width_thickness_mm'])>0
    assert measurements['ring_and_spring_clearance_envelope_OD_mm']==stack_OD
    assert stack_OD<2*minor<M['A_thread_OD']<2*major
    assert thread_length>M['B_thread_length']

    for n,s in parts.items():
        mp=tm.load_mesh(ROOT/'parts'/(n+'.stl'))
        st=cq.importers.importStep(str(ROOT/'parts'/(n+'.step'))).val()
        assert st.isValid() and len(st.Solids())==1 and abs(st.computeMass(st,1e-7)-s.computeMass(s,1e-7))<.05,n
        assert mp.is_volume and mp.body_count==1 and all(mp.extents<[250,210,210]),n
        sizes[n]=mp.extents.round(2).tolist()
        if n=='03_receiver':
            # Receiver prints rear face down, nose at max Z.
            centre=np.array([H-(D+6),py+13])
            for depth in [1.05,3.2,5.9]:
                z=mp.bounds[1,2]-depth
                p=min(mp.section([0,0,1],[0,0,z]).discrete,key=lambda p:abs(np.ptp(p[:,0])-2*minor))
                r=np.linalg.norm(p[:,:2]-centre,axis=1)
                assert abs(r.min()-minor)<.01 and abs(r.max()-major)<.01
                measurements['thread_sections_depth_minor_major_diameter_mm'].append([depth,round(2*r.min(),4),round(2*r.max(),4)])
            # Test the widest section during insertion separately from the operating positions.
            # This is a nominal concentric path. Eccentricity, flash and shrinkage reduce it.
            path=clear_diameter(mp,centre)
            # Recover translated print mesh from the 3MF independently.
            plate=tm.load_scene(ROOT/'MK3S/01_receiver.3mf')
            candidates=[]
            for node in plate.graph.nodes_geometry:
                mat,key=plate.graph[node]
                obj=plate.geometry[key].copy().apply_transform(mat)
                if np.allclose(obj.extents,mp.extents,atol=.001):candidates.append(obj)
            assert len(candidates)==1
            placed=candidates[0]
            axis=centre+placed.bounds[0,:2]-mp.bounds[0,:2]
            bedpath=clear_diameter(placed,axis)
            assert abs(path-bedpath)<.0001 and abs(path-2*minor)<.01 and path>stack_OD
            measurements['entry_check']={
                'ring_and_spring_OD_mm':[M['D1_ring_OD'],M['D2_spring_OD']],
                'CAD_crest_diameter_mm':round(2*minor,5),
                'STL_full_path_mm':round(path,5),'plate_full_path_mm':round(bedpath,5),
                'plate_axis_XY_mm':axis.round(5).tolist(),
                'diametral_margin_mm':round(path-stack_OD,5),
                'radial_margin_mm':round((path-stack_OD)/2,5),
                'nominal_radial_thread_overlap_mm':round(M['A_thread_OD']/2-minor,5),
                'status':'Concentric CAD clearance only. Check printed passage, thread seating and return by hand.'}
            # Interpolate rising flanks at mid-depth to avoid root sampling bias.
            crossings=[]
            target=centre[0]+(major+minor)/2
            for poly in mp.section([0,1,0],[0,centre[1],0]).discrete:
                for (x,_,z),(x1,_,z1) in zip(poly,poly[1:]):
                    if not min(x,x1)<=target<max(x,x1) or (x1-x)*(z1-z)>=0:continue
                    depth=mp.bounds[1,2]-(z+(target-x)*(z1-z)/(x1-x))
                    if thread['entry_chamfer']<depth<M['B_thread_length']:crossings.append(depth)
            assert len(crossings)>=3,crossings
            intervals=np.diff(sorted(crossings))
            print('helical root intervals',intervals,flush=True)
            assert max(abs(intervals-pitch))<.01
            measurements['stl_pitch_median_mm']=round(float(np.median(intervals)),4)
        elif n=='06_finger':
            outlines=mp.section([0,0,1],[0,0,U['web']/2]).discrete
            cut=min(outlines,key=lambda p:np.ptp(p[:,0]))
            dim=[float(np.ptp(cut[:,0])),float(np.ptp(cut[:,1])),float(cut[:,0].min())]
            assert np.allclose(dim,[M['H_window_axial'],M['I_window_across'],M['J_end_to_window']],atol=.001)
            measurements['stl_window_H_I_J_mm']=np.round(dim,4).tolist()
            shaft=np.concatenate(mp.section([1,0,0],[3,0,0]).discrete)
            dim=np.ptp(shaft[:,1:],axis=0)
            assert np.allclose(dim,[M['F_rod_width'],M['G_tip_thickness']],atol=.001)
            measurements['stl_blade_F_G_mm']=np.round(dim,4).tolist()
    a=cq.importers.importStep(str(ROOT/'Wingman_V5.step')).val()
    assert a.isValid() and len(a.Solids())==len(objs)
    # Independently recover the shoulder and ram faces from their individual STEP files.
    planes=[]
    for key in ['03_receiver','05_ram']:
        shape=cq.importers.importStep(str(ROOT/'parts'/(key+'.step'))).val()
        planes.append(min(f.Center().x for f in shape.Faces() if f.geomType()=='PLANE' and f.normalAt().x<-.99999))
    measurements['reimported_STEP_seat_to_ram_mm']=round(planes[1]-planes[0],5)
    assert abs(measurements['reimported_STEP_seat_to_ram_mm']-M['C_seat_to_pusher'])<1.e-5
    wmfile=ROOT.parent/'triplea-wingman/source/8412/8412/8412.STEP'
    wmcheck=None
    if wmfile.exists():
        wm=cq.importers.importStep(str(wmfile)).val().translate((7.043051796859,6.923215189213,4.471143722534))
        wm=R(wm.rotate((0,0,0),(1,0,0),-90),-yaw)
        wmcheck=round(sum(abs(s.Volume()) for s in wm.intersect(parts['01_mount']).Solids()),6)
    result={'scope':'Model only, sampled independent strokes. Uses operator measurements A–J. Excludes actual mating thread, unknown hook and spring geometry, harness, compliance and contact physics. SPACE solids are envelopes.',
        'interface_checks':measurements,'assembly_step_solid_count':len(a.Solids()),'named_objects':len(objs),'volume_screen_threshold_mm3':.002,
        'independent_carriage_combinations':int(len(grid['P'])*len(grid['E'])),'distinct_pair_offsets_checked':combos,
        'worst_overlap_mm3_and_stroke_mm':failures,'closed_meshes_and_reimported_steps_mm':sizes,
        'tool_side_step_intersection_mm3':wmcheck,'summed_print_solid_cm3':round(sum(s.Volume() for s in parts.values())/1e3,2)}
    print(result,flush=True)
    (ROOT/'evidence/fit.json').write_text(json.dumps(result,indent=2)+'\n')
    assert not failures and (wmcheck is None or wmcheck<1e-5)
if __name__=='__main__':check()
