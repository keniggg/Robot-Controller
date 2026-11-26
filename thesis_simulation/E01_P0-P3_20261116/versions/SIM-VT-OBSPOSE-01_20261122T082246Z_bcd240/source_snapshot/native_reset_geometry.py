"""Fresh nominal non-contact initial geometry readback, without rendering."""
import importlib.util
import json
import os
from pathlib import Path
import sys


def local_module(name,path):
    spec=importlib.util.spec_from_file_location(name,str(path))
    obj=importlib.util.module_from_spec(spec)
    sys.modules[name]=obj
    spec.loader.exec_module(obj)
    return obj


def main():
    root=Path(__file__).resolve().parents[2]
    prep=local_module('obspose_native_state_prep',root/'source_snapshot/native_prepare.py')
    read,ref=prep.read,prep.ref
    assert os.environ['INTEGRATED_SANDBOX']=='1'
    solved=read(root/'plans/native_selected_linear_bound/continuous_result.json')
    assert len(solved['segments'])==2 and all(x['continuous_fcl_geometry_certified'] for x in solved['segments'])
    assert read(root/'plans/native_selected_linear_bound/isolation_result.json')['passed']
    mj,np,m,d,names=prep.model_and_nominal()
    freeze=read(prep.CHECKPOINT)
    assert freeze['qpos']==d.qpos.tolist() and freeze['qvel']==d.qvel.tolist() and freeze['ctrl']==d.ctrl.tolist()
    mod=local_module('obspose_frozen_projector',prep.BASE/'source_snapshot/native/reappear_geometry.py')
    p=mod.Projector(mj,np,m,prep.MODEL)
    projected=p.sample(d)
    assert projected['fov_ratio']>=.98 and d.ncon==0 and d.time==0
    selected=dict(camera_condition_id='obspose_nominal_start',named_robot_reset=dict(zip(names,d.qpos[:8].tolist())),
        initial_qpos=d.qpos.tolist(),initial_qvel=d.qvel.tolist(),initial_ctrl=d.ctrl.tolist(),
        in_scope_geometry=True, fresh_start_projection=projected, target_occlusion_evaluated=False,
        prospective_separate_AB_design=ref(root/'plans/geometric_selected_pair.json'))
    dest=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    prep.save(dest/'camera_geometry_receipt.json',dict(status='PRE_REGISTERED_GEOMETRY_PASS',selected=selected,
        new_mj_step_calls=0,new_yolo_calls=0,new_formal_attempts=0,new_rgbd_exposures=0,
        scope='nominal fixed start geometry; original base/source and projected outline; actual visibility evaluated only during formal exposures'))
if __name__=='__main__':
    main()

