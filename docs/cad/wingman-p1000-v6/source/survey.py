"""Single-view estimates, mm. Manual pixel picks on installed.png, 2016 x 962.
Fit the actual stock mesh landmarks only. Lens, depth, and perspective remain uncertain.
"""
import numpy as np,json
from pathlib import Path
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
marks=np.array([[6.908,25.982,0,1007,366],[6.908,-25.982,0,1008,226],
 [51.879,0,0,1377,276],[40.91,18,4,1307,362],[54.41,18,4,1426,358],
 [60.909,18,0,1485,323],[60.909,18,8,1479,388],[60.909,-18,0,1422,230],
 [0,7.83,40.3,972,607],[60.8,7.83,40.3,1437,593]],float)
def project(p,coords):
    r=Rotation.from_rotvec(p[:3]).as_matrix()
    points=coords@r.T+p[3:6]
    return points[:,:2]/points[:,2,None]*p[6]+[1008,481]
def err(p):return (project(p,marks[:,:3])-marks[:,3:]).flatten()
p=least_squares(err,[-1.23,0,0,-6,-23,200,1700],bounds=([-2,-.6,-.6,-60,-60,70,700],[0,.6,.6,60,60,600,5000])).x
def back(x,zpix,y):
    def diff(q):return project(p,np.array([[q[0],y,q[1]]]))[0]-[x,zpix]
    return least_squares(diff,[95,35]).x.round(2).tolist()
samples={}
for n,x,v in [('tube end',1621,426),('rib front',1601,482),('button high',1718,470),('face near',1792,527),('face low',1750,616),('lever foot',1624,558),('shaft',126,466)]:
    samples[n]={y:back(x,v,y) for y in [-8,-4,0,4,8]}
d=dict(fit=p.tolist(),landmark_errors_px=err(p).reshape(-1,2).round(2).tolist(),
        rms_px=np.mean(err(p)**2)**.5,conditional_s_z_by_assumed_y=samples)
print(d)
(Path(__file__).resolve().parents[1]/'evidence/photo.json').write_text(json.dumps(d,indent=2)+'\n')
