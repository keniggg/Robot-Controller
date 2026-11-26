"""Counterfactual distance at the two last recorded steps; no inputs flow back into the stopped worker."""
from pathlib import Path
import os,sys,json,site,csv,hashlib
D=Path(__file__).resolve().parents[1];F=D/'raw/physics/formal_001'
P=D.parent/'SIM-VT-M3-REAPPEAR-01_20261122T055733Z_d27877'
cfg=json.loads((P/'configs/observation_vision.json').read_bytes())
os.environ['MUJOCO_GL']='disable';sys.path.insert(0,cfg['mujoco_path']);site.addsitedir(cfg['python_user_site'])
import mujoco as mj
import numpy as np
xml=P/'models/frozen_scene/model.xml';m=mj.MjModel.from_xml_path(str(xml));d=mj.MjData(m)
assert mj.__version__=='3.2.3' and hashlib.sha256(xml.read_bytes()).hexdigest()==cfg['model_sha256']
with (F/'physics_trace.jsonl').open('rb') as f:
    f.seek(-60000,2);p=[json.loads(x) for x in f.read().splitlines()[1:]][-2:]
err=p[-1]
assert err['guard_failure']=='PREGRASP_UNEXPECTED_PHYSICAL_CONTACT' and len(err['unexpected_pairs'])==1
pair=err['unexpected_pairs'][0];g1=pair['geom1'];g2=pair['geom2']
assert m.geom(g1).name=='target_obb' and m.body(m.geom_bodyid[g2]).name=='Link8'
rows=[]
for r in p:
    applied=np.asarray(r['ctrl']); actual=np.asarray(r['qpos'])
    for tag,arm,finger in [('reference','ref','ref'),('actual','obs','obs'),('observed_arm_reference_fingers','obs','ref'),('reference_arm_observed_fingers','ref','obs')]:
        d.qpos[:]=actual;d.qpos[:6]=actual[:6] if arm=='obs' else applied[:6];d.qpos[6:8]=actual[6:8] if finger=='obs' else applied[6:8]
        d.qvel[:]=r['qvel'];d.ctrl[:]=applied
        mj.mj_forward(m,d)
        positions=np.zeros(6);distance=float(mj.mj_geomDistance(m,d,g1,g2,0.2,positions))
        constraints=[float(c.dist) for c in d.contact[:d.ncon] if {c.geom1,c.geom2}=={g1,g2}]
        rows.append(dict(formal_step=r['step'],source_step=r['source_step'],case=tag,using_same_measured_object_pose=True,
            signed_distance_m=distance,mesh_contacts=len(constraints),contact_min_distance_m=min(constraints) if constraints else None,
            qpos=d.qpos.tolist(),closest_points_m=positions.tolist(),final_native_feedback_failure=r['guard_failure']))
with (D/'results/formal_stop_geometry.json').open('x') as f:
    json.dump(dict(model_sha256=cfg['model_sha256'],geom_names=[m.geom(g1).name,m.geom(g2).name],geom_ids=[g1,g2],rows=rows,
        new_integrations=0,images=0,scope='diagnostic FK at the achieved object pose, post-stop; no actual reference tracking or trial replacement'),f,indent=2,allow_nan=False)
print([(r['formal_step'],r['case'],r['signed_distance_m']) for r in rows])

