"""Read-only targeted source verification of PILOT-01 evidence reused by PILOT-02."""
import argparse
import hashlib
import json
from pathlib import Path
import struct
import subprocess
import sys
import xml.etree.ElementTree as ET

REFERENCE_SHA = 'a9ea47ddf345f25a30705c15283221d96a8434e398e85a6a27dc2e0324f3e99f'
SOURCE_SHA = 'ebfd21f0bb9df641f6f8080820014ed422e071406f9585381ac15d101138290f'
MODEL_SHA = 'f2dc05fafac156151564496982ebadad54f828720a2fc76e673458cd1a8fae57'
FINGER = (-.025,.025)


def sha(path):
    digest=hashlib.sha256()
    with path.open('rb') as stream:
        for data in iter(lambda:stream.read(1024*1024),b''):
            digest.update(data)
    return digest.hexdigest()


def load(path):
    return json.loads(path.read_bytes())


def packed(values):
    return struct.pack('<%dd'%len(values),*map(float,values))


def collect(parent,child=None):
    receipt={}
    def checked(path,expected=None):
        path=parent/path
        actual=sha(path)
        if expected is not None:
            assert actual==expected, str(path)
        receipt[str(path)]=actual
        return path

    policy=load(checked('configs/observation_pilot_policy.json'))
    for k,v in policy.items():
        if isinstance(v,dict) and {'path','sha256'}<=v.keys():
            checked(v['path'],v['sha256'])
    model=checked(policy['model']['path'],MODEL_SHA)
    assets=policy['model_assets']
    assert {Path(x.attrib['file']).name for x in ET.parse(model).findall('.//*[@file]')}=={
        (checked(x['path'],x['sha256'])).name for x in assets}
    vision=load(checked(policy['vision_config']['path'],policy['vision_config']['sha256']))
    for v in vision['dependencies'].values():
        checked(v['path'],v['sha256'])
    assert vision['model_sha256']==MODEL_SHA and vision['camera_fps']==15 and vision['detection_stride_regular_frames']==3
    assert vision['detector_provenance']['parameters']=={
        'conf':.5,'iou':.45,'imgsz':640,'device':'cpu','target_class':'carton',
        'expected_task':'segment','require_instance_mask':True}
    assert vision['render_group_ids']==dict(carton_side_geom=4,carton_top_skin=3,pure_collision_hidden=5)
    source=load(checked(policy['source_snapshot']['path'],SOURCE_SHA))
    parent_hold=parent.parent/'SIM-VT-CONTROL-HANDOFF-01_20261120T042421Z_0b18bf'
    checked(parent_hold/'raw/hold/end_snapshot.json',SOURCE_SHA)
    assert source['source_step']==228 and source['simulation_time_s']==.45600000000000035
    assert len(source['state'])==146 and packed(source['ctrl'])==packed(load(parent/'configs/last_applied_reference.json')['control_reference'])
    assert tuple(source['ctrl'][6:])==FINGER and source['qpos'][6] != -source['qpos'][7]
    assert source['world_objects'][0]['id']=='diagnostic_target' and len(source['world_objects'])==3
    r=load(checked(policy['reference_trajectory']['path'],REFERENCE_SHA))
    adm=load(checked(policy['native_admission']['path'],policy['native_admission']['sha256']))
    checked('plans/native_trajectory.json',adm['path_sha256'])
    checked('plans/reference_camera_fk.json',adm['reference_camera_fk_sha256'])
    assert (adm['reference_sha256'],adm['source_sha256'],adm['model_sha256'])==(REFERENCE_SHA,SOURCE_SHA,MODEL_SHA)
    assert all(adm[k] is True for k in ('original_native_planned','original_native_retimed','post_transition_dense_fcl_pass','all_reference_fcl_valid'))
    assert adm['checked_reference_count']==len(r['samples'])==860 and adm['native_trajectory_duration_s']>0
    assert r['phase_boundaries']=={'initial_observe_end':100,'transition_end':350,'native_motion_end':684,'end':859}
    assert r['duration_s']==1.718 and r['dt_s']==.002
    assert packed(r['samples'][0]['arm_position_rad']+r['fixed_finger_ctrl_m'])==packed(source['ctrl'])
    assert packed(r['samples'][350]['arm_position_rad'])==packed(source['qpos'][:6])
    assert r['samples'][684]['arm_position_rad'][0]-r['samples'][350]['arm_position_rad'][0] > .024999999999
    assert all(packed(row['arm_position_rad'])==packed(r['samples'][-1]['arm_position_rad']) for row in r['samples'][684:])
    fixture=load(parent/policy['historical_fixture']['path'])
    assert fixture['allowed_pair']==['base_link','observed_support'] and fixture['model']['sha256']==MODEL_SHA
    assert source['model_sha256']==MODEL_SHA and source['source_group_id']==policy['source_group_id']
    specific=(
        'reports/SIM-VT-OBS-PILOT-01_总报告.md','source/check_observation_vision_import_order.py',
        'source/diagnose_worker_visual_import.py','source/launch_observation_stage.py',
        'source/worktree/simulation_validation/a_physics_worker.py',
        'source/worktree/simulation_validation/research_observation_pilot.py',
        'source/worktree/simulation_validation/observation_pilot_vision.py',
        'raw/visual_import_diagnostic/worker_visual_import_diagnostic.json',
        'raw/visual_import_order_check/worker_visual_import_order_check.json',
        'raw/physical/observation_result.json','source/native/audit_obs_native.py',
        'plans/native_observation_v4/isolation_result.json',
        'models/research/alicia_original.srdf','models/research/observed_state_measured_camera_collision.urdf')
    for path in specific:
        checked(path)
    startup=load(parent/'raw/visual_import_order_check/worker_visual_import_order_check.json')
    fail=load(parent/'raw/physical/observation_result.json')
    assert startup['status']=='IMPORT_ORDER_PASS' and startup['frozen_versions_match']
    assert startup['original_engine_numpy_is_canonical'] and startup['new_mj_steps']==0
    assert fail['new_mj_steps']==fail['ctrl_write_calls']==fail['complete_visual_capture_calls']==0
    native=subprocess.run([sys.executable,'-B',str(parent/'source/native/audit_obs_native.py'),
                            '--root',str(parent)],check=True,capture_output=True,text=True)
    native=json.loads(native.stdout)
    assert native['status']=='NATIVE_OBSERVATION_ARCHIVE_READBACK_PASS' and native['planned_reference_checks']==860
    child_match={}
    if child is not None:
        reuse={a['path']:a['sha256'] for a in assets}
        reuse.update({policy[k]['path']:policy[k]['sha256'] for k in (
            'model','historical_fixture','source_initial_configuration','carton_geometry_profile','settling_policy',
            'source_snapshot','source_hold_result','source_hold_acceptance','settle_geometry_receipt',
            'last_applied_reference','reference_trajectory','native_admission','vision_config')})
        reuse.update({n:sha(parent/n) for n in ('plans/native_trajectory.json','plans/reference_camera_fk.json',
            'models/research/alicia_original.srdf','models/research/observed_state_measured_camera_collision.urdf',
            'models/frozen_scene/assets/Grasp_base.STL')})
        for name,expected in reuse.items():
            found=sha(child/name)
            assert found==expected,'PILOT-02 frozen bytes differ: '+name
            child_match[name]=found
    return dict(status='TARGETED_FROZEN_INPUT_READBACK_PASS',files_verified=len(receipt),hashes=receipt,
        prior_source_step=source['source_step'],prior_source_time_s=source['simulation_time_s'],
        fixed_actual_finger_positions_m=source['qpos'][6:8],reference_sha256=REFERENCE_SHA,
        unchanged_historical_physical_failure_counts=dict(mj_steps=0,controller_writes=0,run_exposures=0),
        isolated_import_order_earlier_status=startup['status'],native_archive_independent_readback=native,
        child_match_count=len(child_match),child_match_hashes=child_match,
        planning_calls=0,fcl_calls=0,physics_steps=0,inference_calls=0,
        scope='historical evidence checked, no historical authorization token reused')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--prior',type=Path,required=True)
    parser.add_argument('--new-version',type=Path)
    cli=parser.parse_args()
    print(json.dumps(collect(cli.prior,cli.new_version),indent=2,ensure_ascii=False))
