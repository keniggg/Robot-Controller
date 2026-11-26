"""Bind the original starting state, new native checks and exact contact policy."""
import argparse
import hashlib
import json
import math
from pathlib import Path

APPEARANCE='SIM-VT-APPEARANCE-01_20261121T030414Z_133f92'
QUALITY='SIM-VT-QUALITY-TRAJ-01_20261121T044849Z_8ea49b'
CONTACT='SIM-VT-CONTACT-COOBS-01_20261121T065251Z_efc508'


def sha(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for b in iter(lambda:f.read(1048576),b''):
            h.update(b)
    return h.hexdigest()


def read(p):
    return json.loads(p.read_bytes())


def write(path,value):
    with path.open('x',encoding='utf-8') as f:
        json.dump(value,f,indent=2,ensure_ascii=False,allow_nan=False)
        f.write('\n')


def check(root, paths):
    quality=root.parent/QUALITY
    appearance=root.parent/APPEARANCE
    policy=read(root/'evidence/appearance_policy.json')
    ancestor={}
    ancestors={
        'evidence/quality_trajectory_protocol.json':(quality,'configs/experiment_protocol.json'),
        'evidence/quality_trajectory_acceptance.json':(quality,'results/acceptance.json'),
        'evidence/quality_trajectory_runtime_reference_readback.json':(quality,'audit/runtime_reference_readback.json'),
        'source_snapshot/research_appearance_parent.py':(appearance,'source/worktree/simulation_validation/research_observation_pilot.py'),
        'source_snapshot/research_observation_pilot.py':(quality,'source/worktree/simulation_validation/research_observation_pilot.py'),
        'source_snapshot/a_physics_worker_before_contact.py':(quality,'source/worktree/simulation_validation/a_physics_worker.py'),
        'source/worktree/simulation_validation/research_observation_pilot.py':(quality,'source/worktree/simulation_validation/research_observation_pilot.py'),
        'source/worktree/simulation_validation/appearance_support.py':(quality,'source/worktree/simulation_validation/appearance_support.py'),
    }
    for key,x in policy.items():
        records=x if key=='model_assets' else [x] if isinstance(x,dict) and set(x)=={'path','sha256'} else []
        if key not in ('reference_trajectory','native_admission','vision_config'):
            for item in records:
                ancestors[item['path']]=(appearance,item['path'])
                assert sha(root/item['path'])==item['sha256'],item['path']
    ancestors['evidence/appearance_policy.json']=(appearance,'configs/observation_pilot_policy.json')
    for key,(base,p) in ancestors.items():
        origin=base/p
        assert sha(root/key)==sha(origin),key
        ancestor[key]={'original':str(origin),'sha256':sha(origin)}
    q=read(root/'evidence/quality_trajectory_acceptance.json')
    assert q['known_dynamic_trajectories']==3 and q['known_formal_exposures']==475
    protocol=read(root/'evidence/quality_trajectory_protocol.json')
    assert protocol['formal_m0_m6']=='HOLD'
    assert not tuple((root/'raw').glob('contact_attempt_*'))
    current_cfg=root/'configs/observation_vision.json'
    parent_cfg=root.parent/CONTACT/'configs/observation_vision.json'
    assert sha(parent_cfg)==policy['vision_config']['sha256']
    cfg=read(current_cfg)
    legacy=read(parent_cfg)
    added_keys=set(cfg)-set(legacy)
    assert len(added_keys)==1 and {k:cfg[k] for k in legacy}==legacy, added_keys
    binding=cfg[next(iter(added_keys))]
    assert isinstance(binding,dict) and set(binding)=={'path','sha256'}
    candidate_path=Path(binding['path'])
    if not candidate_path.is_absolute():
        candidate_path=(current_cfg.parent/candidate_path).resolve() if candidate_path.parts[0]!='configs' else (root/candidate_path).resolve()
    assert candidate_path==root/'configs/m3_online_dependencies.json' and sha(candidate_path)==binding['sha256']
    ancestor['configs/observation_vision.json']=dict(original=str(parent_cfg),sha256=sha(parent_cfg),
        local_sha256=sha(current_cfg),change='only hash-bound M3 dependency pointer')
    ancestor['source/worktree/simulation_validation/observation_pilot_vision.py']=dict(
        original=str(root.parent/CONTACT/'source/worktree/simulation_validation/observation_pilot_vision.py'),
        local_sha256=sha(root/'source/worktree/simulation_validation/observation_pilot_vision.py'),
        change='local research vision adapter, original control guards retained')
    for name,dep in cfg['dependencies'].items():
        if 'path' in dep and 'sha256' in dep:
            assert sha(Path(dep['path']))==dep['sha256'],name
    tactile_src=read(root/'configs/tactile_contact_protocol.json')
    for p,digest in tactile_src['canonical_source_sha256'].items():
        assert sha(Path(p))==digest,p
    native=read(paths['native_admission'])
    closure=read(paths['closure_admission'])
    isolate=read(paths['native_isolation'])
    regions=read(paths['region_validation'])
    trajectory=read(paths['reference_trajectory'])
    assert native['status']==closure['status']=='PASS'
    assert isolate['passed'] is True and isolate['returncode']==0 and not any(
        isolate[k] for k in ('source_changed','import_violations','boundary_attempts'))
    assert isolate['sandbox']['private_namespace_verified'] and not isolate['seccomp']['network_syscalls_permitted']
    for record in (native,closure):
        assert record['model_sha256']==policy['model']['sha256']
        assert record['source_sha256']==policy['source_snapshot']['sha256']
        assert record['reference_sha256']==sha(paths['reference_trajectory'])
    assert native['source_step']==policy['source_step'] and native['source_time_s']==policy['initial_simulation_time_s']
    assert all(native[k] is True for k in ('original_native_planned','original_native_retimed',
         'post_transition_dense_fcl_pass','all_reference_fcl_valid'))
    approach=trajectory['steps']
    assert approach==len(trajectory['samples'])-1 and native['checked_reference_count']==approach+1
    assert trajectory['dt_s']==.002 and tuple(trajectory['fixed_finger_ctrl_m'])==(-.025,.025)
    previous=read(root.parent/CONTACT/'configs/contact_policy.json')
    assert sha(paths['reference_trajectory'])==previous['reference_trajectory']['sha256']
    assert isolate['source_manifest_sha256']==sha(root/'audit/m3_native_source_manifest.json')
    assert paths['native_admission'].resolve().parent==paths['native_isolation'].resolve().parent==root/'plans/approach'
    # Scope closed by the audited numerical reference range, not a legacy cap.
    assert 0.<trajectory['duration_s']<=180. and abs(trajectory['duration_s']-.002*approach)<1e-10
    assert regions['status'] in ('PASS','CONTACT_REGION_REGRESSION_PASS')
    dt=.002
    max_step=closure['closing_steps']
    close_rate=closure['closure_opening_speed_m_s']
    minimum=closure['minimum_commanded_opening_m']
    assert close_rate>0 and 0<minimum<.05 and max_step==1+math.ceil((.05-minimum)/(dt*close_rate)-1e-12)
    hold=500
    count=approach+max_step+hold
    frames=1+math.floor(count*cfg['camera_fps']*dt)
    dispatch=(frames+cfg['detection_stride_regular_frames']-1)//cfg['detection_stride_regular_frames']
    measurements=read(root/'evidence/appearance_cpu_timing.json')['latency_by_detector_scheduling']
    previous_appearance=read(root/'evidence/appearance_observation_result.json')['wall_timing']
    startup_s=previous_appearance['total_worker_wall_s']-previous_appearance['formal_run_wall_s']
    detector_p95_s=measurements['scheduled_yolo']['sample_to_consumer_finish_ms']['p95']/1000.
    track_p95_s=measurements['unscheduled_yolo']['sample_to_consumer_finish_ms']['p95']/1000.
    wall=math.ceil(startup_s+1.7*(detector_p95_s*dispatch+track_p95_s*(frames-dispatch))
                    +2.*count*dt+30.)
    return ancestor,policy,approach,max_step,hold,count,frames,dispatch,wall,startup_s,detector_p95_s,track_p95_s


def freeze(root, paths):
    inputs, policy, approach, close, hold, count, frames, dispatch, wall, cold, detect, track=check(root,paths)
    def ref(p):
        p=p.resolve(strict=True)
        assert root in p.parents
        return dict(path=p.relative_to(root).as_posix(),sha256=sha(p))
    run=root.name+'_formal'
    limits={'target_horizontal_displacement_max_m':.002,'target_bottom_clearance_max_m':1e-12,
            'qualified_side_force_definition':'normal solved contact with frozen 1e-6 N sensor minimum',
            'support_guard':'retain original characterization support active, footprint, vertical bounds, orientation and penetration',
            'numerical_bottom_clearance_scope':'test of no lift with positive support retained; 1e-12 m arithmetic tolerance, no soft contact depth limit',
            'horizontal_basis':'same sim single-finger object-motion cap declared in frozen contact-region validation',
            'phase_use':'finite_closure and post_stop_observe only; before closure inherit settled-source drift checks',
            'stop_feedback_target_duration_s':.5,'maximum_post_request_hold_s':1.0}
    write(root/'configs/contact_limits.json',limits)
    refs={key:ref(path) for key,path in paths.items()}
    refs.update(contact_regions=ref(root/'configs/contact_regions.json'),contact_limits=ref(root/'configs/contact_limits.json'),
              tactile_protocol=ref(root/'configs/tactile_contact_protocol.json'))
    refs.update(vision_config=ref(root/'configs/observation_vision.json'),
                m3_online_dependencies=ref(root/'configs/m3_online_dependencies.json'))
    policy={**policy,**refs,'protocol':'CONTACT_COOBS_01_SAME_PROCESS','run_id':run,
            'kind':'source1562_carton_contact_coobservation_pilot',
            'vision_diagnostic_max_age_s':.20,
            'budget':{**policy['budget'],'approach_steps':approach,'closing_steps':close,
                      'post_stop_steps':hold,'max_steps':count,'wall_limit_s':wall},
            'wall_budget_basis':{'cold_preflight_s':cold,'appearance_detector_p95_s':detect,'appearance_tracker_p95_s':track,
                               'exposures_upper_bound':frames,'detector_dispatch_upper_bound':dispatch,'scope':'CPU lockstep',
                               'latency_multiplier':1.7,'other_s_per_sim_second':2.,'margin_s':30},
            'plan_artifacts':[ref(p) for p in sorted((root/'plans/approach').glob('*.json')) if p.is_file()]}
    inherited_budget=read(root.parent/CONTACT/'configs/contact_policy.json')['budget']
    assert policy['budget']==inherited_budget
    target=root/'configs/contact_policy.json'
    write(target,policy)
    write(root/'audit/frozen_input_sources.json',inputs)
    write(root/'configs/protocol.json',dict(status='CONTACT_PROTOCOL_FROZEN',task='SIM-VT-M3-ONLINE-01',
        version=root.name,run_id=run,policy_sha256=sha(target),sources=refs,isolator_wall_limit_s=wall+30,
        source_snapshot_id=policy['source_snapshot']['sha256'],independent_initializations_new=0,
        stage_scope='observation / original no-contact approach / guarded arrival / bounded closure / original hold reference',
        formal_trial_with_steps_max=1,diagnostic_iou_min=.5,minimum_consecutive_unique_exposures=5,
        minimum_exposure_span_s=.25,post_stop_target_s=.50,post_stop_cap_s=1.0,
        applies_only_to='this simulation-derived single carton proxy',hardware_connected=False,
        echo_original_quality_trajectory_acceptance=ref(root/'evidence/quality_trajectory_acceptance.json'),
        online_modalities='lockstep RGB-D with frozen M3/Q1/Q2 and nominal 100 Hz abstract tactile with frozen R0',
        parent_contact_trajectory_unchanged=True,native_requalified_in_this_version=True,
        historical_weights_frozen=True,stimulus_truth_sensors_separated=True,formal_m0_m6='HOLD'))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    for name in ('native_admission','closure_admission','native_isolation','region_validation','reference_trajectory'):
        p.add_argument('--'+name.replace('_','-'),type=Path,required=True)
    x=p.parse_args()
    freeze(x.root.resolve(strict=True),{k:v for k,v in vars(x).items() if k!='root'})
