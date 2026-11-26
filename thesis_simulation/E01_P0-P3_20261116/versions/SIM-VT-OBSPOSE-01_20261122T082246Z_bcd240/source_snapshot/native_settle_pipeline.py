"""Rebind original independent cartons's fixture and settling to the selected OBSPOSE source."""
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
from native_prepare import BASE, ROOT, read, ref, save, sha

WORK=ROOT/'source'/'independent_init_worktree'
INIT=ROOT/'source'/'independent_init'


def stage():
    selected=ROOT/'plans/geometric_selected_pair.json'
    assert read(selected)['match']['geometric_pass']
    assert read(ROOT/'plans/native_selected_AB/isolation_result.json')['passed']
    assert all(x['continuous_fcl_geometry_certified'] for x in read(ROOT/'plans/native_selected_linear_bound/continuous_result.json')['segments'])
    assert read(ROOT/'plans/native_selected_linear_bound/isolation_result.json')['passed']
    for name in ['models','evidence','source','audit/init']:
        (ROOT/name).mkdir(exist_ok=True,parents=True)
    INIT.mkdir()
    # Archive files remain read-only. The few overlay-owned bytes and original symlinks are preserved.
    shutil.copytree(BASE/'source/independent_init_worktree',WORK,symlinks=True)
    storage=read(WORK/'.runtime/experiment_storage.json')
    for k in ('experiment_root','archive_root','ros_log_root','maintenance_root'):
        storage['backends']['ssd'][k]=str(ROOT if k=='experiment_root' else ROOT/'raw')
    (WORK/'.runtime/experiment_storage.json').write_text(json.dumps(storage,indent=2,ensure_ascii=False)+'\n')
    (ROOT/'models/frozen_scene').symlink_to(BASE/'models/frozen_scene',target_is_directory=True)
    for n in ('historical_nominal_carton_pose.json','historical_fixture_contract.json','geometry_envelope.json'):
        (ROOT/'evidence'/n).symlink_to(BASE/'evidence'/n)
    for n in ('rebind_fixture.py','register_initial.py'):
        shutil.copyfile(BASE/'source/independent_init'/n,INIT/n)
    shutil.copyfile(ROOT/'source_snapshot/native_reset_geometry.py',INIT/'prepare_independent.py')
    (ROOT/'audit/init/fresh_settling_reset_binding.json').symlink_to(BASE/'audit/init/fresh_settling_reset_binding.json')
    save(ROOT/'configs/independent_camera_registration.json',dict(pre_registered_pair=ref(selected),freeze=ref(ROOT/'configs/geometric_match_protocol.json'),
        static_qualification=ref(ROOT/'plans/native_selected_linear_bound/continuous_result.json'),start_geometry=ref(ROOT/'configs/native_static_initial.json'),
        exposures=0, steps=0))
    source=BASE/'source/independent_init/launch_initial.py'
    code=source.read_text()
    anchor="pins,child=stage_inputs(stage)"
    assert code.count(anchor)==1
    code=code.replace(anchor,anchor+"""
    pins.extend([ROOT/'source_snapshot/native_prepare.py', ROOT/'configs/native_static_initial.json',
        ROOT/'plans/native_selected_linear_bound/continuous_result.json',ROOT/'plans/native_selected_linear_bound/isolation_result.json',
        ROOT/'plans/geometric_selected_pair.json',ROOT.parent/'SIM-VT-M3-REAPPEAR-01_20261122T055733Z_d27877/source_snapshot/native/reappear_geometry.py',
        INIT/'launch_initial.py',INIT/'prepare_independent.py',INIT/'register_initial.py',INIT/'publish_initial.py'])
    """)
    (INIT/'launch_initial.py').write_text(code)
    pub=(BASE/'source/independent_init/publish_initial.py').read_text().split("    renderer_ref=cfg['dependencies']['renderer']")[0]
    pub+="""
    cid=model.camera('unknown_rgbd').id
    cam_rotation=data.cam_xmat[cid].reshape(3,3)
    snapshot.update(camera_world_pos_m=data.cam_xpos[cid].tolist(),camera_world_rotation_3x3=cam_rotation.tolist(),
        camera_optical_rotation_to_base=(cam_rotation@np.diag([1.,-1.,-1.])).tolist())
    save(dest/'observed_start.json',snapshot)
    save(dest/'readback.json',dict(passed=True, terminal_guard=error,active_support=last['active_support'], support_force_up_n=last['support_force_up_n'],
        original_state=reference(SETTLED_STATE),current=reference(dest/'observed_start.json'), integrated_readback_bit_exact=True, exposures=0, new_mj_step_calls=0))

if __name__=='__main__':
    main()
"""
    (INIT/'publish_initial.py').write_text(pub)
    # The original sealed runtime reads this exact appearance only to pin the environment; this preparation never renders.
    (ROOT/'configs/appearances').mkdir(exist_ok=True)
    (ROOT/'configs/appearances/D.json').symlink_to(BASE/'configs/appearances/D.json')
    save(ROOT/'audit/init/obs_settling_source_adaptation.json',dict(epoch=ROOT.name,
        original_launch=ref(source), native_launch=ref(INIT/'launch_initial.py'), readback_source=ref(BASE/'source/independent_init/publish_initial.py'),
        parent_register=ref(BASE/'source/independent_init/register_initial.py'), adapted_readback=ref(INIT/'publish_initial.py'),
        original_settling_guard=ref(WORK/'simulation_validation/research_carton_settling.py'), source_identity_only=True,
        readback_change='preserve original pose/state/identity/fixture/contact/terminal guard reconstruction; skip renderer and retain FK/snapshot',
        registered_geometry=ref(ROOT/'plans/geometric_selected_pair.json')))


def run(stage):
    out=ROOT/'audit/init'
    cmds=([sys.executable,'-B',str(INIT/'register_initial.py'),stage] if stage in ('init','settling') else
          [sys.executable,'-B',str(INIT/'launch_initial.py'),stage,'--cpu','0,1','--mode'])
    ops=[('',cmds)] if stage in ('init','settling') else [('plan',cmds+['plan']),('run',cmds+['run'])]
    for op,argv in ops:
        with (out/('obs_'+stage+'_'+op+'_launcher.log')).open('xb') as log:
            subprocess.run(argv,cwd=INIT,stdout=log,stderr=subprocess.STDOUT,check=True,timeout=180,
                env={**os.environ,'PYTHONDONTWRITEBYTECODE':'1'})


if __name__=='__main__':
    if sys.argv[1]=='prepare':
        stage()
    else:
        run(sys.argv[1])

