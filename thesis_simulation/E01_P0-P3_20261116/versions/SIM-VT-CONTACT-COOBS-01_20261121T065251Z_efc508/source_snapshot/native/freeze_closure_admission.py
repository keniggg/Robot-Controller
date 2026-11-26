"""Bind admitted approach and offline contact geometry to one bounded closure scope."""
import argparse
import json
import math
from pathlib import Path
import hashlib


def digest(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def read(p):
    return json.loads(p.read_bytes())


def freeze(root, measured):
    approach=root/'plans/approach'
    native_path=approach/'native_admission.json'
    reference=approach/'reference_trajectory.json'
    admission=read(native_path)
    isolated=read(approach/'isolation_result.json')
    design=read(root/'configs/approach/candidate_protocol.json')
    scenario=read(approach/'scenario_plan.json')
    history=read(root/'evidence/approach/historical_grasp_arrival_summary.json')
    assert isolated['passed'] and not isolated['source_changed'] and not isolated['boundary_attempts']
    assert admission['status']=='PASS' and admission['reference_sha256']==digest(reference)
    assert admission['source_sha256']==digest(root/'evidence/observed_start.json')
    assert admission['model_sha256']==digest(root/'models/frozen_scene/model.xml')
    assert admission['chosen_candidate']==scenario['selected_candidate']
    assert not admission['physics_steps'] and not admission['control_writes']
    candidate=next(c for c in design['candidates'] if c['id']==admission['chosen_candidate'])
    selected=scenario['closure_probe']
    geom=read(measured)
    assert geom['model_sha256']==admission['model_sha256'] and geom['mj_steps']==0
    assert geom['source_steps']==228
    target=geom['identities']['target']
    measured_case=geom['cases']['archived_measured_arm_4645']
    assert measured_case['arm']==history['pregrasp_actual_arm_rad']
    actual=measured_case['first_contacts'][0]
    nominal=selected['first_intended_static_solver_contact']
    def require_onset(result):
        assert result['other_geom_pairs']==[]
        assert len(result['finger_target_contacts'])>=1
        for c in result['finger_target_contacts']:
            assert c['geom_pair']==[target,geom['identities']['fingers'][1]]
            assert c['finger']=='right' and c['efc_address']>=0 and c['force_n']>0
            assert c['normal_body'][2]<-.99
    require_onset(actual)
    require_onset(nominal)
    old_cfg=read(root/'evidence/approach/e02b_p1_final_vision.json')
    orig=next(row for row in old_cfg['trials'] if row['trial_id']=='view_contact_01')
    speed=orig['close_speed_m_s']
    open_coordinate=source_open=.05
    min_coordinate=.01956
    dt=.002
    intervals=math.ceil((open_coordinate-min_coordinate)/(speed*dt))
    maximum_calls=intervals+1
    assert open_coordinate-.001>actual['gap_coordinate_m']>min_coordinate
    assert open_coordinate-.001>nominal['gap_coordinate_m']>min_coordinate
    schedule=read(reference)
    assert schedule['samples'][0]['arm_position_rad']==read(root/'evidence/observed_start.json')['ctrl'][:6]
    assert schedule['samples'][-1]['arm_position_rad']==candidate['grasp_arm_rad']
    assert schedule['fixed_finger_ctrl_m']==[-.025,.025]
    def ref(p):
        return dict(path=p.relative_to(root).as_posix(),sha256=digest(p))
    record=dict(status='PASS',
        source_sha256=admission['source_sha256'],model_sha256=admission['model_sha256'],
        reference_sha256=digest(reference),original_native_admission=ref(native_path),chosen_candidate=candidate['id'],
        phase=['finite_closure','post_stop_observe'],approach_arm_final_rad=candidate['grasp_arm_rad'],
        initial_commanded_opening_m=source_open,minimum_commanded_opening_m=min_coordinate,
        closure_opening_speed_m_s=speed,actuator_speed_limit_per_side_m_s=speed/2,dt_s=dt,
        maximum_aperture_decrease_m_per_step=speed*dt,
        maximum_commanded_opening_decrease_m=open_coordinate-min_coordinate,
        maximum_close_travel_per_finger_m=(open_coordinate-min_coordinate)/2,
        closing_steps=maximum_calls,closing_decrement_intervals=intervals,longest_closure_s=maximum_calls*dt,
        maximum_post_stop_observation_s=.5,maximum_post_stop_observation_steps=250,
        position_units='SI m signed left slider increases toward zero; right decreases toward zero; q_right-q_left is joint-coordinate opening',
        closure_command_provenance='E02-B p1_final_vision view_contact_01, run_physics_b gap_move and final 0.01956 m opening, reauthorized as bound only',
        close_scope='Stop after first causal confirmed single or bilateral contact with no drive beyond the bounded curve',
        command_planned_symmetrical=True,uses_target_truth_for_tactile_or_visual=False,
        source_phase_hold_s=schedule['stage_intervals']['terminal_hold']['scaled_duration_s'],
        arrival=dict(max_arm_error_rad=.05,max_arm_velocity_rad_s=.01,max_finger_velocity_m_s=.00025,
                     min_pad_clearance_m=.001,min_contact_onset_coordinate_clearance_m=.001,
                     minimum_clearance_basis='Positive distance in signed joint-coordinate gap between current live 50 mm open state and first qualified solver event (nominal 19.35mm; measured-proxy 11.35mm). 1 mm minimum is a conservative design margin, not Cartesian pad-distance calibration.',
                     pose_speed_basis='SETTLE/CONTROL-HANDOFF original .05rad and stationary .01rad/s arm, .00025m/s fingers; prior archived same-command measured .016208rad,.001812rad/s.',
                     compiled_collision_witness_required=True),
        on_arrival_before_closure='Actual measured positions/velocities and uncontaminated open active-contact guard; independently reconstruct private same-state MjData and check bounded qualified contact corridor, zero extra integration',
        nominal_exact_arm_first_right_contact=nominal, archived_measured_arm_replay_first_right_contact=actual,
        offline_static_evidence=ref(measured),archived_measured_arm_source=ref(root/'evidence/approach/historical_grasp_arrival_summary.json'),
        static_qualification_scope='No physics integration, only archived pose migration with same model geometry and current support. No planned-force persistence or physical result claim.',
        static_geom_distance_disposition='Near-boundary mesh distance API can be negative for an unforced clear pair under this frozen model. Open collision witness is the compiled contact set and positive first eligible slider-gap margin.',
        actual_physics_apply_authority=False,hardware_connected=False,physics_steps=0,control_writes=0)
    with (approach/'closure_admission.json').open('x',encoding='utf-8') as f:
        json.dump(record,f,ensure_ascii=False,allow_nan=False,indent=2)
        f.write('\n')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',required=True,type=Path)
    p.add_argument('--measured-static-evidence',required=True,type=Path)
    args=p.parse_args()
    freeze(args.root,args.measured_static_evidence)
