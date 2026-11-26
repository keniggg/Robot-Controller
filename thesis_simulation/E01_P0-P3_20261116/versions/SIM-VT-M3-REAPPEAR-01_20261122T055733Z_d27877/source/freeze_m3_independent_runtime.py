"""Freeze one independent source and fresh native authorities for the existing contact worker."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import struct

TASK = 'SIM-VT-M3-REAPPEAR-01'
ONLINE = 'SIM-VT-M3-ONLINE-01_20261122T030453Z_7399a9'
OLD_SOURCE = 'ebfd21f0bb9df641f6f8080820014ed422e071406f9585381ac15d101138290f'
OBJECT = 'CARTON_REAL_001_FROZEN_PROXY'
DT = .002
CONTACT_FIELDS = (
    'phase','approach_arm_final_rad','initial_commanded_opening_m','minimum_commanded_opening_m',
    'closure_opening_speed_m_s','actuator_speed_limit_per_side_m_s','dt_s','maximum_aperture_decrease_m_per_step',
    'maximum_commanded_opening_decrease_m','maximum_close_travel_per_finger_m','closing_steps',
    'closing_decrement_intervals','longest_closure_s','maximum_post_stop_observation_s',
    'maximum_post_stop_observation_steps','arrival')
NATIVE_FLAGS = ('original_native_planned','original_native_retimed','post_transition_dense_fcl_pass','all_reference_fcl_valid')
FROZEN_MODULES = ('a_physics_worker','research_contact_runtime','research_contact_tactile',
                  'research_carton_contact_regions','observation_pilot_vision','m3_online_vision',
                  'isolation','research_control_handoff','research_carton_characterization')


def require(condition, code):
    if not condition:
        raise ValueError(code)


def read(path):
    return json.loads(path.read_bytes())


def sha(path):
    h=hashlib.sha256()
    with path.open('rb') as f:
        for b in iter(lambda:f.read(1048576),b''):
            h.update(b)
    return h.hexdigest()


def write(path, data):
    with path.open('x',encoding='utf-8') as f:
        json.dump(data,f,ensure_ascii=False,allow_nan=False,indent=2)
        f.write('\n')


def local(root, item):
    p=(root/item).resolve(strict=True)
    require(root in p.parents and p.is_file(),'NONLOCAL_RUNTIME_DEPENDENCY:'+str(p))
    return p


def record(root, item):
    p=local(root,item)
    return {'path':p.relative_to(root).as_posix(),'sha256':sha(p)}


def exact_backup(root,parent,name):
    fi=root/name
    digest=sha(fi)
    require(digest==sha(parent/name),'FROZEN_PARENT_CONTENT_CHANGED:'+name)
    return dict(path=name,sha256=digest)


def f64_digest(values):
    return hashlib.sha256(struct.pack('<'+'d'*len(values),*values)).hexdigest()


def freeze(root,settling_file,camera_file,identities_file):
    parent=root.parent/ONLINE
    require(root.name.startswith(TASK+'_') and not list((root/'raw').glob('contact_attempt_*')),
            'FRESH_INDEPENDENT_VERSION_REQUIRED')
    old_policy=read(parent/'configs/contact_policy.json')
    old_contract=read(parent/'configs/protocol.json')
    source_ref=record(root,'evidence/observed_start.json')
    source=read(root/source_ref['path'])
    past=read(parent/old_policy['source_snapshot']['path'])
    new_group=source['source_group_id']
    step=source['source_step']; start=source['simulation_time_s']
    model=old_policy['model']['sha256']; source_digest=source_ref['sha256']
    require(source_digest != OLD_SOURCE and source['is_independent_source_group'] is True and
            source['run_id'].startswith(root.name) and new_group.startswith(root.name) and
            type(step)is int and step>0 and abs(start-step*DT)<1e-10 and
            source['model_sha256']==model and source['state_spec']==past['state_spec']==8191 and
            len(source['state'])==len(past['state'])==146 and f64_digest(source['state'])!=f64_digest(past['state']) and
            set(source['robot_named_qpos'])==set(source['robot_named_qvel'])==set(past['robot_named_qpos']) and
            source['ctrl'][-2:]==[-.025,.025], 'INDEPENDENT_SOURCE_MISMATCH')
    settling_ref=record(root,settling_file); settling_path=root/settling_ref['path']; settling=read(settling_path)
    settle_state=read(local(root,settling['snapshot']['path']))
    require(sha(local(root,settling['snapshot']['path']))==settling['snapshot']['sha256'] and
            settling['passed'] is True and settling['status']=='CHARACTERIZATION_PASS' and
            settling['termination']=='STATIONARY_WINDOW_COMPLETE' and not settling['guard_failure'] and
            settling['original_worker_formal_trial'] is False and settling['real_motion_authorized'] is False and
            settling['steps']==step and settling['simulated_seconds']==start and
            settle_state['source_run_id']==source['run_id'] and settle_state['source_group_id']==new_group and
            settle_state['state']==source['state'] and settle_state['qpos']==source['qpos'] and
            settle_state['qvel']==source['qvel'] and settle_state['ctrl']==source['ctrl'], 'SETTLING_QUALIFICATION_NOT_EXACT')
    settle_iso=read(settling_path.parent/'isolation_result.json')
    require(settle_iso['passed'] and settle_iso['returncode']==0 and settle_iso['sandbox']['private_namespace_verified'] and
            not settle_iso['seccomp']['network_syscalls_permitted'] and
            not any(settle_iso[k] for k in ('source_changed','import_violations','boundary_attempts')),
            'SETTLING_ORIGINAL_ISOLATION_NOT_VALID')
    fixture_ref=record(root,settling['fixture']['path'])
    historical_fixture=read(root/old_policy['historical_fixture']['path'])
    fixture=read(root/fixture_ref['path'])
    require(fixture_ref['sha256']==settling['fixture']['sha256'] and
            fixture_ref['sha256']!=old_policy['historical_fixture']['sha256'] and
            all(fixture[k]==historical_fixture[k] for k in ('base_link','observed_support','carton_work_support',
                 'allowed_pair','kind','scope')) and fixture['model']['sha256']==model and
            fixture['parent_model']['sha256']==historical_fixture['parent_model']['sha256'] and
            fixture['source_group_id']==new_group and
            fixture['authorization_scope']=='single current guarded fixed-reference settling only; no formal trial or hardware authority',
            'FRESH_FIXED_FIXTURE_GEOMETRY_OR_BINDING_CHANGED')
    old=read(parent/'raw/contact_attempt_001/start_snapshot.json')
    camera_ref=record(root,camera_file)
    camera_evidence=read(root/camera_ref['path'])
    registration_ref=record(root,'configs/independent_camera_registration.json')
    registration=read(root/registration_ref['path'])
    identity_ref=record(root,identities_file); ids_raw=read(root/identity_ref['path'])
    ids={k:ids_raw[k] for k in ('parent_snapshot_id','initialization_group_id','physical_source_group_id',
        'object_instance_id','rollout_id','camera_condition_id')}
    require(ids['parent_snapshot_id']==source_digest and ids['physical_source_group_id']==new_group and
            ids['initialization_group_id'].startswith(root.name) and ids['object_instance_id']==OBJECT and
            ids['rollout_id']==root.name+'_formal' and
            ids['camera_condition_id']==registration['pre_registered_single_condition'] and
            registration['use_detector'] is False and registration['use_online_masks'] is False,
            'INDEPENDENT_IDENTITY_MISMATCH')
    camera_pos=source['camera_world_pos_m']; camera_rot=source['camera_world_rotation_3x3']
    require(ids_raw['status']==ids_raw['NEW_INITIALIZATION']==ids_raw['NEW_CAMERA_CONDITION']=='PASS' and
            ids_raw['new_independent_initializations']==1 and ids_raw['new_object_instances']==0 and
            ids_raw['exact_reconstruction'] is True and ids_raw['old_integration_state_imported_for_preparation'] is False and
            ids_raw['new_yolo_calls']==ids_raw['formal_physical_trials']==0 and
            source['integration_f64le_sha256']==f64_digest(source['state']) and
            camera_evidence['status']=='PASS' and camera_evidence['parent_snapshot_id']==source_digest and
            camera_evidence['fresh_complete_state_bit_exact'] is True and
            camera_evidence['original_reconstructed_stationary_guard_passed'] is True and
            camera_evidence['candidate_selection_independent_of_detector'] is True and
            camera_evidence['new_yolo_calls']==camera_evidence['new_mj_step_calls']==0 and
            camera_evidence['prepared_snapshot']['sha256']==source_digest and
            camera_evidence['settling_receipt']['sha256']==settling_ref['sha256'] and
            camera_evidence['selected']['camera_condition_id']==ids['camera_condition_id'] and
            camera_evidence['selected']['camera_pose']['position_m']==camera_pos and
            camera_evidence['selected']['camera_pose']['rotation_to_base_optical']==source['camera_optical_rotation_to_base'],
            'INDEPENDENT_GEOMETRIC_CAMERA_QUALIFICATION_NOT_EXACT')
    require(camera_pos!=old['camera_world_pos_m'] and camera_rot!=old['camera_world_rotation_3x3'],
            'NEW_CAMERA_CONDITION_MUST_CHANGE_PHYSICAL_POSE')
    stable=settling['terminal_observation']
    require(stable['active_support'] and not stable['unexpected_pairs'] and not any(stable['warning_counts']),
            'SETTLED_SOURCE_TERMINAL_GUARD_NOT_PASSED')
    init_contract=dict(status='PASS_FRESH_SETTLED_SOURCE_AND_FROZEN_CAMERA', **ids,
         fresh_independent_initialization=True,camera_frozen_before_inference=True,
         source_snapshot=source_ref,source_state_f64le_sha256=f64_digest(source['state']),
         settling_receipt=settling_ref,settling_pass_status=settling['status'],settling_fixed_fixture=fixture_ref,
         settling_isolation_receipt=record(root,settling_path.parent/'isolation_result.json'),
         camera_selection_receipt=camera_ref,camera_registration=registration_ref,
         initialization_identifiers=identity_ref,terminal_feedback=stable,
         camera_world_pos_m=camera_pos,camera_world_rotation_3x3=camera_rot,
         preflight_has_own_fresh_capture=True,formal_has_own_fresh_capture=True)
    refs={k:record(root,'plans/approach/'+leaf+'.json') for k,leaf in (
       ('native_admission','native_admission'),('closure_admission','closure_admission'),
       ('native_isolation','isolation_result'),('reference_trajectory','reference_trajectory'))}
    raw={k:read(root/r['path']) for k,r in refs.items()}
    native,closure,iso,trajectory=(raw[k] for k in ('native_admission','closure_admission','native_isolation','reference_trajectory'))
    old_closure=read(parent/old_policy['closure_admission']['path'])
    require(all(raw[k]['status']=='PASS' and raw[k]['source_sha256']==source_digest and
                raw[k]['model_sha256']==model and raw[k]['reference_sha256']==refs['reference_trajectory']['sha256'] and
                refs[k]['sha256']!=old_policy[k]['sha256'] for k in ('native_admission','closure_admission')) and
            refs['reference_trajectory']['sha256']!=old_policy['reference_trajectory']['sha256'] and
            native['source_step']==step and native['source_time_s']==start and
            all(native[k] is True for k in NATIVE_FLAGS) and native['checked_reference_count']==len(trajectory['samples']) and
            native['exact_reference_grid_s']==DT and trajectory['dt_s']==DT and
            trajectory['source_group_id']==new_group and trajectory['continuation_of']==source['run_id'] and
            all(closure[k]==old_closure[k] for k in CONTACT_FIELDS), 'NEW_NATIVE_AUTHORIZATION_OR_CLOSURE_CHANGED')
    require(iso['passed'] is True and iso['returncode']==0 and iso['sandbox']['private_namespace_verified'] and
            not iso['seccomp']['network_syscalls_permitted'] and
            not any(iso[k] for k in ('source_changed','import_violations','boundary_attempts')), 'NATIVE_ISOLATION_NOT_VALID')
    refs['settling_fixed_fixture']=fixture_ref
    gate=native['reappearance_gate']
    require(gate==record(root,'plans/approach/reappearance_gate.json'),'REAPPEARANCE_GATE_IDENTITY')
    target=read(root/gate['path'])
    require(target['status']=='REFERENCE_GEOMETRY_SEQUENCE_PASS' and target['source_sha256']==source_digest and
            target['reference_sha256']==refs['reference_trajectory']['sha256'] and
            0<target['outside_evidence_first']<target['outside_evidence_end_exclusive']<target['reentry_anchor_first']<
            target['continue_approach_step']<trajectory['steps'] and
            target['min_outside_exposures']==4 and target['min_post_anchor_m3_updates']==2 and
            target['use_ground_truth_in_runtime'] is False and target['force_quality_state'] is False,
            'REAPPEARANCE_GATE_PREREGISTRATION')
    refs['reappearance_gate']=gate
    refs['contact_regions']=record(root,'configs/contact_regions.json')
    previous_regions=read(parent/'configs/contact_regions.json')
    regions=read(root/refs['contact_regions']['path'])
    bound={k:regions[k] for k in ('source_snapshot_sha256','source_step','source_time_s')}
    require(bound==dict(source_snapshot_sha256=source_digest,source_step=step,source_time_s=start) and
            {k:v for k,v in regions.items() if k not in bound}=={k:v for k,v in previous_regions.items() if k not in bound},
            'FROZEN_PAD_BOUNDARY_OR_ALLOWLIST_CHANGED')
    refs['region_validation']=refs['closure_admission']
    frozen_refs={k:exact_backup(root,parent,name) for k,name in (
       ('contact_limits','configs/contact_limits.json'),('tactile_protocol','configs/tactile_contact_protocol.json'),
       ('vision_config','configs/observation_vision.json'),('m3_online_dependencies','configs/m3_online_dependencies.json'),
       ('appearance_config','configs/appearances/D.json'))}
    refs.update(frozen_refs)
    frozen_binaries={n:exact_backup(root,parent,'source/worktree/simulation_validation/'+n+'.py') for n in FROZEN_MODULES}
    bundle=read(root/frozen_refs['m3_online_dependencies']['path'])
    for key, item in bundle['dependencies'].items():
        if 'path' in item:
            require(sha(local(root,item['path']))==item['sha256'], 'FROZEN_M3_DEPENDENCY_CHANGED:'+key)
    require(sha(Path(bundle['weights']['path']))==bundle['weights']['sha256'],'FROZEN_YOLO_WEIGHT_CHANGED')
    for item in [old_policy['model'],*old_policy['model_assets']]:
        require(sha(local(root,item['path']))==item['sha256'],'FROZEN_MODEL_ASSET_CHANGED:'+item['path'])
    approach=trajectory['steps']; close=closure['closing_steps']; post=old_policy['budget']['post_stop_steps']
    require(approach==len(trajectory['samples'])-1 and 0.<trajectory['duration_s']<=180. and
            abs(trajectory['duration_s']-approach*DT)<1e-10 and
            trajectory['samples'][0]['arm_position_rad']==source['ctrl'][:6] and
            set(trajectory['checkpoints'])=={'transition_end','motion_mid','end'}, 'NATIVE_REFERENCE_SEQUENCE_MISMATCH')
    budget={**old_policy['budget'],'approach_steps':approach,'max_steps':approach+close+post}
    vision=read(root/frozen_refs['vision_config']['path'])
    frames=1+math.floor(budget['max_steps']*vision['camera_fps']*DT)
    stride=vision['detection_stride_regular_frames']
    wall_basis={**old_policy['wall_budget_basis'],'scope':'retained original CPU lockstep watchdog limits',
                'exposures_upper_bound':frames,'detector_dispatch_upper_bound':(frames+stride-1)//stride}
    last=dict(source_step=step,simulation_time_s=start,source_group_id=new_group,
         control_reference=source['ctrl'],source_snapshot_sha256=source_digest,
         control_reference_f64le_sha256=f64_digest(source['ctrl']),source_snapshot=source_ref,
         scope='same freshly settled actual applied references')
    reserved=[root/p for p in ('configs/independent_source_contract.json','configs/contact_policy.json','configs/protocol.json',
                'configs/last_applied_reference.json','audit/m3_independent_motion_authority_ready.json')]
    require(not any(p.exists() for p in reserved),'INDEPENDENT_RUNTIME_ALREADY_FROZEN')
    write(reserved[0],init_contract)
    write(reserved[3],last)
    refs['independent_source_contract']=record(root,reserved[0])
    worker_policy={k:v for k,v in old_policy.items() if k not in ('source_hold_result','source_hold_acceptance',
                   'appearance_admission','vision_preview_receipt')}
    plan_artifacts=[record(root,p) for p in sorted((root/'plans/approach').iterdir()) if p.is_file()]
    worker_policy.update(**refs,kind='source1562_carton_contact_coobservation_independent_initialization',
         run_id=ids['rollout_id'],source_snapshot=source_ref,source_step=step,initial_simulation_time_s=start,
         source_group_id=new_group,continuation_of=source['run_id'],last_applied_reference=record(root,reserved[3]),
         plan_artifacts=plan_artifacts,budget=budget,runtime_scope='one guarded contact acquisition from a newly settled source',
         wall_budget_basis=wall_basis)
    write(reserved[1],worker_policy)
    protocol={**old_contract,'task':TASK,'version':root.name,'run_id':ids['rollout_id'],
              'policy_sha256':sha(reserved[1]),'source_snapshot_id':source_digest,
              'independent_initializations_new':1,'parent_contact_trajectory_unchanged':False,
              'new_approach_same_nominal_grasp':True,'sources':{**refs,'settling_receipt':settling_ref,
                  'camera_selection_receipt':camera_ref,'settling_isolation':init_contract['settling_isolation_receipt'],
                  'source_snapshot':source_ref,'camera_registration':registration_ref,'initialization_ids':identity_ref}}
    write(reserved[2],protocol)
    readiness=dict(status='FROZEN_AUTHORIZATION_READY_FOR_FINAL_WORKER', **ids,
         initial_source_sha256=source_digest,new_independent_initializations=1,new_object_instances=0,
         source_time_s=start,source_step=step,guarded_bootstrap_protocol=record(root,reserved[2]),
         native_receipt=refs['native_admission'],closure_receipt=refs['closure_admission'],
         input_sha256=refs,source_qualification=refs['independent_source_contract'],sealed_budget=budget,
         original_source_code=frozen_binaries,formal_execution_slots=1,automatic_retries=False,
         hardware_connected=False,formal_m0_m6='HOLD')
    write(reserved[4],readiness)
    print(json.dumps(readiness,ensure_ascii=False,indent=2))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    p.add_argument('--settling',type=Path,required=True)
    p.add_argument('--camera-selection',type=Path,required=True)
    p.add_argument('--identity',type=Path,required=True)
    a=p.parse_args()
    freeze(a.root.resolve(strict=True),a.settling,a.camera_selection,a.identity)
