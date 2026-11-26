"""Freeze all trajectory and delivery-gap identities before acquiring new sensor data."""
import argparse
import hashlib
import json
import math
from pathlib import Path

APPEARANCE = 'SIM-VT-APPEARANCE-01_20261121T030414Z_133f92'
STAGES = ('N1','N2','N3')
FAMILIES = {'N1':'FULL_FOV_NORMAL', 'N2':'RIGHT_EDGE_OUT_AND_BACK', 'N3':'BOTTOM_EDGE_OUT_AND_BACK'}


def read(path):
    return json.loads(path.read_bytes())


def sha(path):
    with path.open('rb') as stream:
        digest=hashlib.sha256()
        for block in iter(lambda:stream.read(1048576),b''):
            digest.update(block)
        return digest.hexdigest()


def write(path,data):
    with path.open('x',encoding='utf-8') as stream:
        json.dump(data, stream, ensure_ascii=False, indent=2, allow_nan=False)
        stream.write('\n')


def freeze(root):
    parent=root.parent/APPEARANCE
    assert not list((root/'runs').iterdir()),'Physical acquisition already started'
    provenance={}
    copied={'evidence/appearance_policy.json':'configs/observation_pilot_policy.json',
            'evidence/appearance_acceptance.json':'results/acceptance.json',
            'evidence/appearance_observation_result.json':'raw/physical/observation_result.json',
            'evidence/appearance_first_anchor_gate.json':'raw/physical/formal_first_anchor_gate.json',
            'evidence/appearance_cpu_timing.json':'results/p4_tracking/appearance_tracking_metrics.json',
            'source_snapshot/research_observation_pilot.py':'source/worktree/simulation_validation/research_observation_pilot.py',
            'source_snapshot/bootstrap_observation_pilot.py':'source/bootstrap_observation_pilot.py',
            'source/worktree/simulation_validation/a_physics_worker.py':'source/worktree/simulation_validation/a_physics_worker.py',
            'source/worktree/simulation_validation/appearance_support.py':'source/worktree/simulation_validation/appearance_support.py',
            'source/worktree/simulation_validation/observation_pilot_vision.py':'source/worktree/simulation_validation/observation_pilot_vision.py'}
    parent_sums={key[2:] if key.startswith('./') else key:value
            for value,key in (line.split('  ',1) for line in (parent/'SHA256SUMS').read_text().splitlines())}
    baseline=read(root/'evidence/appearance_policy.json')
    for key,value in baseline.items():
        candidates=value if key=='model_assets' else [value] if isinstance(value,dict) and set(value)=={'path','sha256'} else []
        for obj in candidates:
            if key not in ('reference_trajectory','native_admission'):
                copied[obj['path']]=obj['path']
    for local,path in copied.items():
        actual=sha(root/local)
        assert actual==sha(parent/path)==parent_sums[path],path
        provenance[local]={'original':str(parent/path),'sha256':actual}
    cfg=read(root/baseline['vision_config']['path'])
    hold=read(root/'evidence/appearance_observation_result.json')
    previous=read(root/'evidence/appearance_cpu_timing.json')
    assert hold['new_mj_steps']==859 and read(root/'evidence/appearance_first_anchor_gate.json')['status']=='PASS'
    for name,ref in cfg['dependencies'].items():
        if 'path' in ref and 'sha256' in ref:
            assert sha(Path(ref['path']))==ref['sha256'],name
    write(root/'audit/frozen_ancestor_inputs.json',provenance)
    source_step, dt=baseline['source_step'],baseline['budget']['dt_s']
    fps,stride=cfg['camera_fps'],cfg['detection_stride_regular_frames']
    anchors=previous['latency_by_detector_scheduling']
    cold=sum(hold['wall_timing'][key] for key in ('bootstrap_to_worker_entry_s',
        'vision_model_and_render_initialization_s','warmup_s','same_process_zero_step_preflight_s','sequence_reset_s'))
    p95_anchors=anchors['scheduled_yolo']['sample_to_consumer_finish_ms']['p95']/1000
    p95_track=anchors['unscheduled_yolo']['sample_to_consumer_finish_ms']['p95']/1000

    def ref(p):
        return {'path':p.relative_to(root).as_posix(),'sha256':sha(p)}

    cases={}
    for scenario in STAGES:
        folder=root/'plans'/scenario
        design_path=folder/'scenario_plan.json'
        design=read(design_path)
        adm=folder/'native_admission.json'
        trial=folder/'reference_trajectory.json'
        cases[scenario]={
            'scenario_plan':ref(design_path),'status':'BLOCKED_NATIVE',
            'scenario':scenario,'trajectory_family_id':FAMILIES[scenario], 'physical_source_group_id':baseline['source_group_id'],
            'initialization_group_id':'D0_carton_settled_state_228','object_instance_id':'CARTON_REAL_001_FROZEN_PROXY',
            'parent_snapshot_id':baseline['source_snapshot']['sha256'],
            'max_launches':1,'future_planning_after_outcomes':False}
        if not adm.is_file():
            cases[scenario]['reason']=design.get('reason',design.get('status','NO_NATIVE_ADMISSION_RECEIPT'))
            continue
        native=read(adm)
        if native['status']!='PASS':
            cases[scenario]['reason']=native.get('reason',native['status'])
            cases[scenario]['native_receipt']=ref(adm)
            continue
        data=read(trial)
        n=data['steps']
        assert native['scenario']==scenario and native['reference_sha256']==sha(trial)
        assert native['scenario_plan_sha256']==sha(design_path)
        assert native['path_sha256']==sha(folder/'native_trajectory.json')
        assert native['reference_camera_fk_sha256']==sha(folder/'reference_camera_fk.json')
        assert native['exact_reference_grid_s']==dt
        exact_ranges=set()
        for batch in native['references_verified_batches']:
            first,last=batch['first_reference_step'],batch['last_reference_step']
            assert batch['rows']==last-first+1
            exact_ranges.update(range(first,last+1))
        assert exact_ranges==set(range(n+1))
        assert native['source_sha256']==baseline['source_snapshot']['sha256'] and native['source_step']==source_step
        assert native['model_sha256']==baseline['model']['sha256'] and native['checked_reference_count']==n+1
        isolation=folder/'isolation_result.json'
        stamp=read(isolation)
        assert native['physics_steps']==0 and stamp['passed'] and stamp['returncode']==0
        assert stamp['sandbox']['private_namespace_verified'] and not stamp['seccomp']['network_syscalls_permitted']
        assert not any(stamp[k] for k in ('source_changed','import_violations','boundary_attempts'))
        assert all(native[k] is True for k in ('original_native_planned','original_native_retimed','post_transition_dense_fcl_pass','all_reference_fcl_valid'))
        assert n==len(data['samples'])-1 and 500<n<=9500 and data['dt_s']==dt
        start=design['delivery_gap_source_step_start']
        end=design['delivery_gap_source_step_end_exclusive']
        assert source_step+100<=start<end<=source_step+n-100 and end-start==500,(start,end,source_step,n)
        basis={'previous_measured_startup_s':cold,'detector_scheduled_p95_s':p95_anchors,'tracker_only_p95_s':p95_track,
               'latency_multiplier':1.8,'fixed_margin_s':24,'physics_io_budget_s_per_sim_second':3,
               'isolator_margin_s':24}
        frames=math.floor(n*fps/500)+1
        sched=(frames+stride-1)//stride
        wall=math.ceil(cold+1.8*(p95_anchors*sched+p95_track*(frames-sched))+24+3*n*dt)
        run_id=f'{root.name}_{scenario}'
        artifacts=[ref(path) for path in sorted(folder.glob('*.json')) if
                   path not in (adm,trial) and path.is_file()]
        policy={**baseline,'protocol':'QUALITY_TRAJ_01_SAME_PROCESS',
                'scenario':scenario,'rollout_id':run_id,'reference_trajectory':ref(trial),'native_admission':ref(adm),
                'native_artifacts':artifacts,'native_isolation':ref(isolation),'trajectory_family_id':FAMILIES[scenario],
                'initialization_group_id':cases[scenario]['initialization_group_id'],
                'parent_snapshot_id':cases[scenario]['parent_snapshot_id'],
                'physical_source_group_id':cases[scenario]['physical_source_group_id'],
                'object_instance_id':cases[scenario]['object_instance_id'],
                'budget':{**baseline['budget'],'max_steps':n,'wall_limit_s':wall}, 'wall_budget_basis':basis,
                'delivery_gap':{'observation_branch_id':'assumed_detector_delivery_gap','start_source_step':start,
                                'end_source_step_exclusive':end,'duration_s':1.0,
                                'scope':'design level; suppress current detector payload then drop permanently; frozen planned source steps',
                                'anchor':'planned mid-motion' if scenario=='N1' else 'planned first full reveal'}}
        target=root/f'configs/{scenario}.json'
        write(target,policy)
        cases[scenario].update(status='ADMITTED',policy=ref(target),run_id=run_id,expected_steps=n,
            expected_max_formal_exposures=frames,expected_max_detector_dispatches=sched,wall_limit_s=wall,
            isolator_wall_limit_s=wall+basis['isolator_margin_s'],source_snapshot_sha256=baseline['source_snapshot']['sha256'],
            native_admission_sha256=sha(adm),reference_trajectory_sha256=sha(trial),gap=policy['delivery_gap'])
    write(root/'configs/experiment_protocol.json',{
        'task':'SIM-VT-QUALITY-TRAJ-01','status':'FROZEN_BEFORE_ANY_NEW_TRACKER_OR_DETECTOR_OUTPUT','version':root.name,
        'scenario_order':list(STAGES),'scenarios':cases,'physical_attempts_per_scenario':1,
        'sequential_on_host':True,'source_step':source_step,'dt_s':dt,
        'rgbd_fps':fps,'yolo_stride':stride,
        'frozen_detector':cfg['detector_provenance'],'frozen_tracking_dependencies':{
            k:cfg['dependencies'][k] for k in ('tracker','tracker_config','quality','quality_config')},
        'iou_diagnostic_threshold':0.5,
        'gate_comparison':'same pre-quality candidate within method and branch; UNCERTAIN and REJECTED withheld',
        'q_age_scope':'candidate evidence and last legal detector anchor age <= original 0.20 s',
        'seconds_statistic':'left-held quality state by consecutive formal exposure times within observed horizon',
        'receipt_scope':'each admitted native path is discrete at 2 ms reference boundaries; no CCD claim',
        'acceptance_scope':'simulation-derived development source sharing D0 initialization, literal H/W connections 0',
        'physical_source_group_count_planned':1,'new_independent_initialization_count':0,
        'formal_m0_m6':'HOLD','geometry_source_no_inference_for_path_selection':True})


if __name__=='__main__':
    a=argparse.ArgumentParser(description=__doc__)
    a.add_argument('--root',type=Path,required=True)
    freeze(a.parse_args().root.resolve(strict=True))
