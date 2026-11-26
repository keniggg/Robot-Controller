"""Recompute the finite worktop support witness without advancing simulation."""
import argparse
import hashlib
import itertools
import json
import os
from pathlib import Path
import sys


def digest(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def ref(p):
    return dict(path=str(p),sha256=digest(p))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ('release','mujoco-runtime','output'):
        parser.add_argument('--'+name,type=Path,required=True)
    args=parser.parse_args()
    release=args.release
    contract=release/'configs/fixed_fixture_contract.json'
    c=json.loads(contract.read_text())
    model_path=Path(c['model']['path'])
    if digest(model_path)!=c['model']['sha256']:
        raise ValueError('frozen fixture model mismatch')
    native=release/'plans/native_stationary/results.json'
    denied=release/'models/worker_fixture_preflight/research_carton_initial.json'
    readout=json.loads(denied.read_text())
    if readout['reason']!='RESEARCH_CARTON_INITIAL_TARGET_SUPPORT_MISSING':
        raise ValueError('stationary original guard result differs')
    os.environ['MUJOCO_GL']='disable'
    sys.path.insert(0,str(args.mujoco_runtime))
    import mujoco as mj
    import numpy as np

    m=mj.MjModel.from_xml_path(str(model_path))
    data=mj.MjData(m)
    data.qpos[:]=readout['initial_qpos']
    data.ctrl[:]=readout['initial_ctrl']
    mj.mj_forward(m,data)
    work=mj.mj_name2id(m,mj.mjtObj.mjOBJ_GEOM,'carton_work_support_geom')
    carton=mj.mj_name2id(m,mj.mjtObj.mjOBJ_GEOM,'target_obb')
    witness=np.zeros(6)
    d=mj.mj_geomDistance(m,data,work,carton,.1,witness)
    corners=np.array(list(itertools.product([-1.,1.],repeat=3)))*m.geom_size[carton]
    positions=corners@data.geom_xmat[carton].reshape(3,3).T+data.geom_xpos[carton]
    bounds=[positions.min(axis=0).tolist(),positions.max(axis=0).tolist()]
    top=float(data.geom_xpos[work,2]+m.geom_size[work,2])
    gap=float(bounds[0][2]-top)
    contact=[]
    for k in range(data.ncon):
        row=data.contact[k]
        contact.append(dict(geom1=int(row.geom1),geom2=int(row.geom2),signed_dist_m=float(row.dist)))
    result=dict(schema=1, model=c['model'], fixed_fixture=ref(contract), physical_rejection=ref(denied),
                native_stationary_plan=ref(native), signed_analytic_bottom_minus_worktop_m=gap,
                top_z_m=top, carton_world_bounds_xyz_m=bounds,
                mj_geom_distance_m=float(d), native_nearest_points_m=witness.reshape(2,3).tolist(),
                mujo_actual_issued_contacts=contact, simulation_time_s=float(data.time),
                executed_mj_steps=0, dynamic_trials=0, changed_model_or_guard=False,
                interpretation='zero analytic gap with no scheduled support contact in this reset; original worker refusal retained')
    if contact or data.time!=0. or gap!=0.:
        raise ValueError('independent replay disagreed with frozen missing-contact condition')
    with args.output.open('x') as f:
        json.dump(result,f,ensure_ascii=False,indent=2)
        f.write('\n')


if __name__=='__main__':
    main()
