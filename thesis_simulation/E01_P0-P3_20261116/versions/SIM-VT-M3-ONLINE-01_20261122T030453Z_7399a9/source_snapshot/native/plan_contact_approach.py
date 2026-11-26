"""Qualify a frozen same-scene approach with the archived native planner and 2 ms FCL."""
import argparse
import json
import math
import os
from pathlib import Path
import subprocess
import sys

sys.path.insert(0,str(Path(__file__).resolve().parent))
from pilot01_readonly import CONF, DT, EPOCH, MODEL, NAMES, REUSE, Native, Preview, ispass, need, normalize_trajectory, sha, write
from plan_quality_trajectory import format_sections, verify_references
from select_trajectory_stimuli import projection


def stitch(first,second,intermediate):
    need(first[-1]['positions']==second[0]['positions']==intermediate,'Native segment endpoints differ')
    dwell=dict(first[-1])
    dwell.update(velocities=[0.]*6,accelerations=[0.]*6)
    elapsed=dwell['time_from_start_sec']
    joined=[*first[:-1],dwell]
    for item in second[1:]:
        joined.append(dict(item,time_from_start_sec=item['time_from_start_sec']+elapsed))
    return joined


def loadlocked(root, item):
    p = Path(item['path'])
    p = p if p.is_absolute() else root / p
    need(sha(p)==item['sha256'],'Plan dependency identity differs: '+str(p))
    return p


def main(args):
    need(os.environ.get('INTEGRATED_SANDBOX')=='1','ORIGINAL_ISOLATION_REQUIRED')
    os.environ['MUJOCO_GL']='disable'
    sys.path[:0]=[str(REUSE/'.runtime/mujoco-3.2.3'),str(REUSE/'src/alicia_flexible_grasp_supervisor/src')]
    import numpy as np

    root=args.root
    out=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    checkpoint=root/'evidence/observed_start.json'
    model=root/'models/frozen_scene/model.xml'
    source=json.loads(checkpoint.read_bytes())
    design=json.loads(args.design.read_bytes())
    native_cfg=json.loads(args.config.read_bytes())
    geom_path=loadlocked(root,design['geometry_evidence'])
    qualified=json.loads(geom_path.read_bytes())
    need(sha(checkpoint)==design['source_sha256']==qualified['source_sha256']
         and sha(model)==design['model_sha256']==qualified['model_sha256']==MODEL
         and source['source_step']==228 and source['simulation_time_s']==.45600000000000035,
         'Frozen approach parent identity differs')
    need(qualified['new_mj_steps']==0 and qualified['detector_calls']==0,
         'Design evidence must be zero-integration and perception free')
    history=loadlocked(root,design['historical_source'])
    scope=dict(scenario='CONTACT_COOBS_01',source_sha256=sha(checkpoint),model_sha256=sha(model),
               source_step=228,source_time_s=source['simulation_time_s'],
               candidate_protocol_sha256=sha(args.design),candidate_geometry_sha256=sha(geom_path),
               historical_source_sha256=sha(history),native_binary_sha256=sha(args.native),
               physics_steps=0,control_writes=0,hardware_connected=False,
               selection_did_not_use_inference=True)
    options=dict(planning_time_sec=design['solver_wall_s'],velocity_scaling=design['native_velocity_scaling'],
                 acceleration_scaling=design['native_acceleration_scaling'])
    cases=design['candidates']
    need(1<=len(cases)<=3 and len({row['id'] for row in cases})==len(cases),'Candidate count/identity differs')
    attempts=[]
    native=Native(args,model,checkpoint,out)
    camera=Preview(model,source)
    actual=native.request('actual_source','check')
    need(ispass(actual['start_valid']) and ispass(actual['valid']),'Original native observed 8-DOF source failed')
    for candidate in cases:
        case=candidate['id']
        assessment=qualified['candidates'][case]
        state=dict(id=case,status='STARTED')
        attempts.append(state)
        if assessment['status']!='PASS':
            state.update(status='GEOMETRY_REJECTED',reason=assessment.get('reason','No qualified local static closure'))
            continue
        try:
            high=candidate['high_arm_rad']
            goal=candidate['grasp_arm_rad']
            need(assessment['high_arm_rad']==high and assessment['grasp_arm_rad']==goal,
                 'Static closure and planner selected different arm positions')
            raw1=native.request(case+'_to_high','plan',goal=high,**options)
            first=normalize_trajectory(raw1)
            raw2=native.request(case+'_to_grasp','plan_post_anchor',anchor_start=high,goal=goal,**options)
            second=normalize_trajectory(raw2)
            path=stitch(first,second,high)
            schedule=format_sections(np,{'outbound':path},{'goal_rad':goal},source,native_cfg,design)
            fork=[dict(step=row['step'],source_step=228+row['step'],phase=row['phase'],
                       elapsed_simulation_s=row['elapsed_simulation_s'],**projection(camera,row['arm_position_rad']))
                  for row in schedule['samples']]
            pathref=write(out/(case+'_native_trajectory.json'),dict(joint_names=NAMES,components={'to_high':first,'to_grasp':second},
                method='archived RRTConnect, FCL and IPTP, stopped planned intermediate',actual_source_sha=sha(checkpoint),
                dense_checked_count={name:int(q['dense_postcheck_count']) for name,q in [('to_high',raw1),('to_grasp',raw2)]},**options))
            forkref=write(out/(case+'_reference_camera_fk.json'),dict(reference_identity=scope,samples=fork,
                method='static kinematics, no prediction or rendered frame used for motion admission'))
            rref=write(out/(case+'_reference_trajectory.json'),schedule)
            prefix=out/case
            prefix.mkdir()
            verify=Native(args,model,checkpoint,prefix)
            count,receipts=verify_references(np,verify,schedule)
            state.update(status='PASS',reference_sha256=sha(rref),discrete_checks=count)
            for suffix in ('native_trajectory','reference_camera_fk','reference_trajectory'):
                (out/f'{suffix}.json').write_bytes((out/f'{case}_{suffix}.json').read_bytes())
            for another in cases[len(attempts):]:
                attempts.append(dict(id=another['id'],status='NOT_SELECTED',reason='Earlier candidate qualified by frozen ranking'))
            plan=write(out/'scenario_plan.json',dict(**scope,selected_candidate=case,candidate_dispositions=attempts,
                        phase_intervals=schedule['stage_intervals'],planned_steps=schedule['steps'],
                        target_arm_rad=goal,closure_probe=assessment,
                        retimed_duration_s=schedule['duration_s'],used_for_online_vision=False))
            evidence=write(out/'native_admission.json',dict(**scope,status='PASS',chosen_candidate=case,
                reference_sha256=sha(rref),scenario_plan_sha256=sha(plan),path_sha256=sha(pathref),
                reference_camera_fk_sha256=sha(forkref),checked_reference_count=count,
                original_native_planned=True,original_native_retimed=True,
                post_transition_dense_fcl_pass=True,all_reference_fcl_valid=True,
                native_trajectory_duration_s=first[-1]['time_from_start_sec']+second[-1]['time_from_start_sec'],
                budget_steps=schedule['steps'],duration_s=schedule['duration_s'],
                min_world_distance_m=min(r['min_world_distance_m'] for r in receipts),
                min_self_distance_m=min(r['min_self_distance_m'] for r in receipts),
                original_native_dense_rad=.005,exact_reference_grid_s=DT,
                collision_scope='discrete checks with measured camera collision and unchanged scene ACM',
                fixed_fixture_scope='only original base_link / observed_support pair',
                references_verified_batches=[dict(**r,directory=case) for r in receipts],
                native_request_result_sha256={p.name:sha(p) for kind in ('*_request.json','*_result.json') for p in out.glob(kind)},
                actual_observed_finger_positions_m=source['qpos'][6:8],control_finger_reference_m=source['ctrl'][6:8]))
            print(evidence.read_text(),flush=True)
            return
        except (ValueError,KeyError,StopIteration,subprocess.TimeoutExpired) as exc:
            state.update(status='NATIVE_REJECTED',reason=str(exc))
    evidence=write(out/'native_admission.json',dict(**scope,status='BLOCKED_NO_LEGAL_APPROACH',
                    candidate_dispositions=attempts,reason='No preregistered candidate passed static contact and original native approach checks'))
    print(evidence.read_text(),flush=True)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ('root','native','design'):
        parser.add_argument('--'+name,type=Path,required=True)
    parser.add_argument('--config',type=Path,default=CONF)
    main(parser.parse_args())
