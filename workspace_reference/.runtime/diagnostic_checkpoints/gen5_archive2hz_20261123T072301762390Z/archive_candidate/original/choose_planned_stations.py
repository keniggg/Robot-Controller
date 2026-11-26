"""Choose diagnostic camera-angle milestones from a planning-only trajectory."""
import json
import math
import sys
from pathlib import Path
import numpy as np
from alicia_flexible_grasp.robot.observation_path_guard import SerialUrdfFk
from tf.transformations import quaternion_matrix

station,plan_path,output=map(Path,sys.argv[1:])
plan=json.loads(plan_path.read_text())
assert plan['plan_return_code']==1
vertices=np.asarray(plan['trajectory_q_rad'])
fk=SerialUrdfFk((station/'robot_description.urdf').read_text(),['Joint%d'%i for i in range(1,7)])
assert fk.model_sha256==plan['urdf_sha256']
handeye=json.loads((station/'handeye.json').read_text())
X=quaternion_matrix(handeye['rotation_xyzw']);X[:3,3]=handeye['translation_xyz']
ref=fk(vertices[0])@X
rows=[]
for vi,(p,q) in enumerate(zip(vertices,vertices[1:])):
    for fraction in np.linspace(0,1,max(5,math.ceil(np.max(abs(p-q))/math.radians(.25))+1)):
        r=p+fraction*(q-p)
        C=fk(r)@X
        delta=(np.trace(ref[:3,:3].T@C[:3,:3])-1)/2
        a=math.degrees(math.acos(np.clip(delta,-1,1)))
        rows.append(dict(vertex=vi,fraction=float(fraction),q_deg=np.degrees(r).tolist(),
                         camera_rotation_deg=a,camera_translation_mm=float(np.linalg.norm(C[:3,3]-ref[:3,3])*1000)))
picks={}
for angle in (10,20,35):
    picks[str(angle)]=min(rows,key=lambda r:abs(r['camera_rotation_deg']-angle))
with output.open('x') as f:
    json.dump(dict(scope='Planning visualization for choosing observation stops. Actual path and protective screens are based on live evidence.',
                   camera_rotation_targets_deg=picks,points_checked=len(rows)),f,indent=2,allow_nan=False)
print(json.dumps(picks,ensure_ascii=False))
