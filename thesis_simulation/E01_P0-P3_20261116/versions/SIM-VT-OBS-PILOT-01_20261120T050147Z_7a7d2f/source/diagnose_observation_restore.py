"""Compare each restored integration-state field across mj_forward. Never integrate."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import sys


def main(args):
    if os.environ.get('INTEGRATED_SANDBOX')!='1':
        raise RuntimeError('requires the original research isolation')
    os.environ['MUJOCO_GL']='disable'
    sys.path.insert(0,str(args.mujoco_path))
    import mujoco as mj
    import numpy as np
    model=mj.MjModel.from_xml_path(str(args.model))
    saved=json.loads(args.source.read_bytes())
    d=mj.MjData(model)
    integration=mj.mjtState.mjSTATE_INTEGRATION
    v=np.asarray(saved['state'],dtype=np.float64)
    mj.mj_setState(model,d,v,integration)
    before=np.empty_like(v)
    mj.mj_getState(model,d,before,integration)
    if v.tobytes()!=before.tobytes():
        raise RuntimeError('initial restore fails bitwise readback')
    mj.mj_forward(model,d)
    after=np.empty_like(v)
    mj.mj_getState(model,d,after,integration)
    changed=[]
    cursor=0
    flags=('TIME','QPOS','QVEL','ACT','WARMSTART','CTRL','QFRC_APPLIED','XFRC_APPLIED','EQ_ACTIVE',
           'MOCAP_POS','MOCAP_QUAT','USERDATA','PLUGIN')
    for group in flags:
        length=mj.mj_stateSize(model,getattr(mj.mjtState,'mjSTATE_'+group))
        a=before[cursor:cursor+length]
        b=after[cursor:cursor+length]
        if a.tobytes()!=b.tobytes():
            changed.append(dict(field=group,offset=cursor,size=length,
                differing_indices=np.flatnonzero(a.view(np.uint64)!=b.view(np.uint64)).tolist(),
                before=a.tolist(),after=b.tolist(),max_abs_diff=float(np.max(np.abs(a-b)))))
        cursor+=length
    if cursor!=v.size:
        raise RuntimeError('unexpected integration state spec layout')
    result=dict(mu_version=mj.__version__,physics_steps=0,changed_integration_fields=changed,
        exact_before_forward=True,exact_after_forward=v.tobytes()==after.tobytes(),clock=float(d.time),
        source_sha256=hashlib.sha256(args.source.read_bytes()).hexdigest(),model_sha256=hashlib.sha256(args.model.read_bytes()).hexdigest(),
        finite_fields={n:bool(np.isfinite(getattr(d,n)).all()) for n in ('qpos','qvel','qacc','ctrl','actuator_force')},
        warnings=[w.number for w in d.warning],before_full_vector_f64le_sha256=hashlib.sha256(before.tobytes()).hexdigest(),
        after_full_vector_f64le_sha256=hashlib.sha256(after.tobytes()).hexdigest(),support_constraint_count=int(d.nefc),
        qacc_postforward=d.qacc.tolist())
    # Reapply only the source warm-start field if that is the sole field changed.
    if [c['field'] for c in changed]==['WARMSTART']:
        c=changed[0]
        original_warmstart=before[c['offset']:c['offset']+c['size']]
        before_contacts=[(int(ct.geom1), int(ct.geom2), float(ct.dist), int(ct.efc_address)) for ct in d.contact]
        before_act=d.actuator_force.copy()
        before_cam=d.cam_xpos.copy()
        mj.mj_setState(model,d,original_warmstart,mj.mjtState.mjSTATE_WARMSTART)
        recomposed=np.empty_like(v); mj.mj_getState(model,d,recomposed,integration)
        result.update(postforward_warmstart_reapply_exact=recomposed.tobytes()==before.tobytes(),
            recomposition_leaves_actuator_force=np.array_equal(before_act,d.actuator_force),
            recomposition_leaves_contacts=before_contacts==[(int(ct.geom1), int(ct.geom2), float(ct.dist), int(ct.efc_address)) for ct in d.contact],
            recomposition_leaves_camera=np.array_equal(before_cam,d.cam_xpos),
            clock_after_recomposition=float(d.time))
    destination=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])/'restore_forward_diagnostic.json'
    with destination.open('x',encoding='utf-8') as f:
        json.dump(result,f,indent=2,allow_nan=False);f.write('\n')
    print(json.dumps(result,allow_nan=False))

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ('model','source','mujoco-path'):
        parser.add_argument('--'+name,type=Path,required=True)
    main(parser.parse_args())
