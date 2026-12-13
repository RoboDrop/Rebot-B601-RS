"""Read-only static separation check from arm URDF and saved pose data. All distances mm."""
from build import *
import xml.etree.ElementTree as ET
import numpy as np
import trimesh as tm
from scipy.spatial.transform import Rotation

repo=ROOT.parents[2]
pub=repo/'public/robot'
arm=ET.parse(pub/'urdf/ReBot_Arm_RS.urdf').getroot()
wm=ET.parse(pub/'tools/wingman/assembly.urdf').getroot()
profile=json.loads((pub/'joint_profile.json').read_text())
home=profile['home_reference']['q']
dock=json.loads((repo/'docs/hardware/wingman-dock-reference-2026-12-03-taught.json').read_text())['q']
def origin(node,rpy=None):
    m=np.eye(4)
    if node is not None:
        m[:3,3]=np.fromstring(node.get('xyz','0 0 0'),sep=' ')*1000
        m[:3,:3]=Rotation.from_euler('xyz',rpy if rpy is not None else np.fromstring(node.get('rpy','0 0 0'),sep=' ')).as_matrix()
    return m
def frames(q):
    poses={'base_link':np.eye(4)}
    for i in range(1,8):
        name=f'joint{i}' if i<7 else 'wingman_tcp_fixed'
        node=(arm if i<7 else wm).find(f"joint[@name='{name}']")
        m=origin(node.find('origin'),profile['cad_joint_origins'].get(name,{}).get('rpy'))
        if i<7:
            m[:3,:3]=m[:3,:3]@Rotation.from_rotvec(np.fromstring(node.find('axis').get('xyz'),sep=' ')*q[i-1]).as_matrix()
        poses[node.find('child').get('link')]=poses[node.find('parent').get('link')]@m
    return poses
def apply(m,p):return p@m[:3,:3].T+m[:3,3]
def check():
    design()
    T=frames(dock)['wingman_tcp']
    H=frames(home)
    A=T.copy()
    A[:3,3]+=6*T[:3,2]
    A[:3,:3]=T[:3,:3]@Rotation.from_euler('z',yaw,degrees=True).as_matrix()
    # A global separating plane is sufficient. No collision geometry allowances.
    normal=np.cross([0,0,1],A[:3,0])
    if normal@T[:3,3]>0:normal=-normal
    normal=normal/np.linalg.norm(normal)
    a={}; arm_regions={}; tool_regions={}
    def intervals(points):
        projections=points@np.column_stack([normal,A[:3,0],np.eye(3)])
        return projections.min(0),projections.max(0)

    for i in range(7):
        name=f'link{i}' if i else 'base_link'
        node=(arm if i<6 else wm).find(f"link[@name='{name}']")
        for vis in node.findall('visual'):
            path=pub/'urdf'/vis.find('geometry/mesh').get('filename')
            v=tm.load_mesh(path,process=False).vertices*1000
            pts=apply(H[name]@origin(vis.find('origin')),v)
            arm_regions[name+"/"+path.name]=intervals(pts)
            a[name]=min(a.get(name,1e6),float(min(pts@normal)))
    # Box each part in local coordinates. This also encloses tessellation error.
    b={};low={}
    objects={n:s for n,s in parts.items() if not n.startswith('gauge')}
    objects.update({n:s for n,(s,c) in refs.items() if c!='tip'})
    for name,s in objects.items():
        t=s.BoundingBox()
        pts=apply(A,np.array([[u,v,w] for u in [t.xmin,t.xmax] for v in [t.ymin,t.ymax] for w in [t.zmin,t.zmax]]))
        tool_regions[name]=intervals(pts)
        b[name]=float(max(pts@normal));low[name]=float(min(pts[:,2]))
    tool=tm.load_mesh(pub/'tools/wingman/attachments/tool_side.stl',process=False)
    b['metal_tool_side']=max(apply(T,1000*tool.vertices)@normal)
    tool_regions['metal']=intervals(apply(T,1000*tool.vertices))
    gaps={(link,piece):max((al-bh).max(),(bl-ah).max()) for link,(al,ah) in arm_regions.items()
          for piece,(bl,bh) in tool_regions.items()}
    closest=min(gaps,key=gaps.get)
    fold=H['link2'][:3,0]
    angle=lambda d:np.rad2deg(np.arctan2(d[1],d[0]))
    result={'scope':'Static only. Folded Home visual surfaces vs parked untipped assembly envelopes. Excludes wiring, electrical modules, wood, motion, calibration error and flex. Base datum is not a table survey.',
       'dock_coupling_mm':T[:3,3].round(3).tolist(),
       'folded_upper_arm_azimuth_deg':round(float(angle(fold)),3),
       'parked_axis_azimuth_deg':round(float(angle(A[:3,0])),3),
       'parked_axis_elevation_deg':round(float(np.rad2deg(np.arcsin(A[2,0]))),3),
       'min_pairwise_separating_plane_gap_mm':round(float(gaps[closest]),2), 'closest_pair':closest,
       'projected_separation_mm':round(float(min(a.values())-max(b.values())),2),
       'limiting_link':min(a,key=a.get),'limiting_tool_envelope':max(b,key=b.get),
       'low_point_above_base_datum_mm':round(min(low.values()),2)}
    # Compare two in-plane orientations. The existing adapter remains indexed.
    holder=tm.load_mesh(pub/'tools/wingman/attachments/holder.stl',process=False)
    out={'folded_vs_parked':result,'holder_highest_z_coupling_mm':round(float(1000*holder.bounds[1,2]),3),
      'z_gap_for_added_parts_including_M6_tips_mm':round(float(1-1000*holder.bounds[1,2]),3),
      'scope':'For a slide in coupling XY only. Does not include the mating metal pair, M8 bodies or bends. Wood plane is a user-measurement scenario.'}
    for flip in (0,180):
        proj={};point={}
        for name,s in objects.items():
            t=s.BoundingBox()
            pts=np.array([[u,v,w] for u in [t.xmin,t.xmax] for v in [t.ymin,t.ymax] for w in [t.zmin,t.zmax]])
            base=apply(A,Rotation.from_euler('z',flip,degrees=True).apply(pts))
            proj[name]=float(max(base@normal))
            local=Rotation.from_euler('z',yaw+flip-4.525762,degrees=True).apply(pts)
            point[name]=local
        # Conservative axis-aligned box gap on each of beam depth and setback. Flange is round.
        scenarios={}
        for depth in [40,45,50,55,75,100]:
            distances=[]
            for k,pts in point.items():
                if k=='01_mount':
                    distances.append((33.,-2.5));continue
                distances.append((float(max(pts[:,1])),float(min(pts[:,2]))))
            scenarios[depth]={y:round(min(math.hypot(max(0,y-ymax),max(0,zmin-depth)) for ymax,zmin in distances),2) for y in (35,45,55,65,80)}
        out[str(flip)]={'folded_plane_gap_mm':round(float(min(a.values())-max(proj.values())),2),
            'local_beam_axis_max_y_mm':round(max(float(max(p[:,1])) for p in point.values()),2),
            'beam_gap_lower_bound_by_depth_then_setback_mm':scenarios}
    assert result['projected_separation_mm']>0
    out['0_is_selected_yaw_deg']=yaw
    print(out)
    (ROOT/'evidence/parking.json').write_text(json.dumps(out,indent=2)+'\n')
if __name__=='__main__':check()
