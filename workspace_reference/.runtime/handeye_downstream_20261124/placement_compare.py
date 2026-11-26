"""Isolate whether the frozen observations fit elsewhere in the arm workspace."""
import json
from scipy.spatial.transform import Rotation
from ik_compare import audit, diag, out, models, evaluate, K, np
xml=next(models.glob('*.urdf')).read_text()
q=diag['joint_space_fk_search']['audit']['current_joint_positions']
poses=np.array([v['base_from_tool'] for v in diag['observation_candidates']])
target=np.array(audit['replay_geometry']['obb_center_base_m'])
normal=np.array(audit['replay_geometry']['support_normal_base'])
towards_base = -target + normal*(normal@target)
towards_base /= np.linalg.norm(towards_base)
rows=[]
for radius in [0,.06,.10,.14]:
    for angle in [0.,90.,-90.,180.]:
        rot=Rotation.from_rotvec(normal*np.deg2rad(angle)).as_dcm()
        T=np.eye(4); T[:3,:3]=rot; T[:3,3]=target-rot@target + radius*towards_base
        shifted=T@poses
        ws=shifted[:,:3,3]- .18848000128523523*shifted[:,:3,2]
        possible=np.flatnonzero(np.linalg.norm(ws-np.array([0,0,.17237]),axis=1)<=.450457349+.002+2*.188481*np.sin(.01))
        results=evaluate(xml,K.Frame(),shifted[possible],q,trials=12)
        solved=[int(i) for i,x in zip(possible,results) if x['within_limits']]
        rows.append(dict(inward_shift_m=radius,rotation_deg=angle,checked=70,analytically_not_excluded=len(possible),bounded_ik=len(solved),indices=solved,translation_base_m=(radius*towards_base).tolist()))
        print(radius,angle,len(possible),len(solved),flush=True)
(out/'placement_compare.json').write_text(json.dumps(rows,indent=2)+'\n')
