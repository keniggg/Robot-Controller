"""Record one actual A-model mj_forward state for clearly static display."""
import argparse
import json
import os
from pathlib import Path
import time
import uuid

from .evidence import reference, write_new
from .regular_box_scenarios import DEFAULT_CONTRACT_SOURCE


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--inspection',type=Path,required=True)
    parser.add_argument('--run-id',required=True)
    parser.add_argument('--contract-source',type=Path,default=DEFAULT_CONTRACT_SOURCE)
    args=parser.parse_args()
    if os.environ.get('INTEGRATED_SANDBOX')!='1':raise RuntimeError('isolated static capture required')
    if not args.run_id.startswith('mujoco-') or uuid.UUID(args.run_id[7:]).hex!=args.run_id[7:]:
        raise ValueError('new run identity required')
    from .virtual_rgbd import graphics
    mj=graphics()
    import numpy as np
    output=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    inspection=json.loads((args.inspection/'results.json').read_bytes())
    if (inspection.get('selected_CAD')!='A' or inspection.get('physics_activation') is not False
            or inspection.get('real_mj_step_calls')!=0):raise ValueError('expected confirmed A static inspection')
    model_source=Path(inspection['inspection_model']['path'])
    if reference(model_source)['sha256']!=inspection['inspection_model']['sha256']:
        raise ValueError('inspection model changed')
    scene=output/'scene';scene.mkdir();(scene/'assets').mkdir()
    (scene/'model.xml').write_bytes(model_source.read_bytes())
    files={'model.xml':reference(scene/'model.xml')['sha256']}
    for name,pin in inspection['source_meshes'].items():
        original=args.inspection/'assets'/name
        if reference(original)['sha256']!=pin['sha256']:raise ValueError('A asset identity changed')
        target=scene/'assets'/name;target.write_bytes(original.read_bytes())
        files['assets/'+name]=reference(target)['sha256']
    def forbidden_step(*a,**kw):raise RuntimeError('static display forbids mj_step')
    mj.mj_step=mj.mj_step1=mj.mj_step2=forbidden_step
    model=mj.MjModel.from_xml_path(str(scene/'model.xml'));data=mj.MjData(model)
    contract=json.loads(args.contract_source.read_bytes())
    for name,value in list(zip(['Joint%d'%i for i in range(1,7)],contract['current_joint_positions']))+[('left_finger',-.025),('right_finger',.025)]:
        joint=mj.mj_name2id(model,mj.mjtObj.mjOBJ_JOINT,name)
        if joint<0:raise ValueError('missing bound inspection joint')
        data.qpos[model.jnt_qposadr[joint]]=value
    mj.mj_forward(model,data)
    spec=mj.mjtState.mjSTATE_INTEGRATION;size=mj.mj_stateSize(model,spec)
    values=np.empty(size);mj.mj_getState(model,data,values,spec)
    if data.time!=0. or not np.isfinite(values).all():raise ValueError('invalid static state')
    state=dict(schema=1,run_id=args.run_id,model_sha256=files['model.xml'],sequence=0,cycle=0,step=0,
        phase='A_CAD_static_inspection_no_grasp',simulation_time_sec=float(data.time),
        producer_monotonic_ns=time.monotonic_ns(),mode='static_model_inspection',
        state=values.tolist(),contact_count=int(data.ncon),end_to_end_grasp_success=False,
        real_mj_step_calls=0,hardware_connected=False)
    write_new(scene/'frames.json',[state]);files['frames.json']=reference(scene/'frames.json')['sha256']
    manifest=dict(schema=1,run_id=args.run_id,mujoco_version=mj.__version__,capture_kind='static_model_inspection',
        model_sha256=files['model.xml'],files=files,nq=model.nq,nv=model.nv,nu=model.nu,
        state_spec=int(spec),state_size=size,timestep_sec=float(model.opt.timestep),
        recorded_frames_scope='one actual mj_forward state; zero mj_step calls',
        source_inspection=reference(args.inspection/'results.json'),contract_source=reference(args.contract_source),
        view_label='A/v5.5 CAD STATIC inspection; no physics stepping or grasp',
        model_scope='user-confirmed A CAD, static optical/kinematic inspection only',
        complete_task_end_to_end=False,calibrated_to_current_robot=False,hardware_connected=False,
        gripper_max_gap_m=.05,lift_tested=False,viewer_controls='camera only; no control endpoint')
    write_new(scene/'manifest.json',manifest);write_new(output/'latest.json',state)
    write_new(output/'results.json',dict(schema=1,run_id=args.run_id,kind='static_model_inspection',
        real_mj_step_calls=0,grasp_executed=False,physics_activation=False,
        manifest=reference(scene/'manifest.json'),state=reference(output/'latest.json')))
    (output/'trajectory.jsonl').write_text('')
    (output/'events.jsonl').write_text(json.dumps(dict(event='static_state_recorded',run_id=args.run_id,mj_step_calls=0))+'\n')
    (output/'analysis_summary.md').write_text('A 模型静态显示，仅一份真实 mj_forward 状态。没有执行 mj_step 或抓取，不是实时仿真。\n')
    print(json.dumps(dict(run_id=args.run_id,mode=state['mode'],model_sha256=files['model.xml'])),flush=True)


if __name__=='__main__':main()
