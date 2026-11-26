"""Apply scoped policy/identity changes to the accepted APPEARANCE-01 worker."""
import difflib
import hashlib
import json
from pathlib import Path


def once(data, origin, replacement):
    if data.count(origin) != 1:
        raise ValueError(f'Expected one frozen match: {origin}')
    return data.replace(origin, replacement, 1)


def prepare(root):
    snapshot = root / 'source_snapshot'
    worker = root / 'source/worktree/simulation_validation/research_observation_pilot.py'
    bootstrap = root / 'source/bootstrap_quality_trajectory.py'
    archived = root.parent / 'SIM-VT-APPEARANCE-01_20261121T030414Z_133f92'
    assert hashlib.sha256((snapshot/'research_observation_pilot.py').read_bytes()).hexdigest() == (
        hashlib.sha256((archived/'source/worktree/simulation_validation/research_observation_pilot.py').read_bytes()).hexdigest())
    old = (snapshot/'research_observation_pilot.py').read_text()
    baseline = json.loads((root/'evidence/appearance_policy.json').read_bytes())
    prior_ref = baseline['reference_trajectory']['sha256']
    prior_admission = baseline['native_admission']['sha256']
    data = once(old, f"REFERENCE_SHA = '{prior_ref}'\nNATIVE_ADMISSION_SHA = '{prior_admission}'", f"""APPEARANCE_BASELINE_REFERENCE = '{prior_ref}'
APPEARANCE_BASELINE_ADMISSION = '{prior_admission}'
MAX_PROTOCOL_STEPS = 9500
TRAJECTORIES = ('N1','N2','N3')""")
    data = once(data, "5 <= len(samples) <= 5001",
                "5 <= len(samples) <= MAX_PROTOCOL_STEPS + 1")
    data = once(data, "np.max(np.abs(pos[-1]-pos[transition])) > 1e-6",
                "np.max(np.abs(pos[motion_start:motion_end+1]-pos[transition])) > 1e-6")
    data = once(data, """    output_matches=(out.name=='preflight' if phase_name=='preflight' else
                    re.fullmatch(r'physical(?:_attempt_[0-9]{3})?',out.name) is not None)
    need(os.environ.get('INTEGRATED_SANDBOX')=='1' and cfg.parent==root/'configs' and
         out.parent==root/'raw' and output_matches, 'OBS_REQUIRES_ORIGINAL_ISOLATION_IN_NEW_VERSION')
    run_id = opts.observation_run_id
    p = json.loads(cfg.read_bytes())""", """    scenario = cfg.stem
    need(os.environ.get('INTEGRATED_SANDBOX')=='1' and phase_name=='physical' and
         cfg.parent==root/'configs' and scenario in TRAJECTORIES and
         out.parent==root/'runs' and out.name==scenario, 'OBS_REQUIRES_ORIGINAL_ISOLATION_IN_NEW_VERSION')
    run_id = opts.observation_run_id
    p = json.loads(cfg.read_bytes())
    combined_protocol = root/'configs/experiment_protocol.json'
    freeze = json.loads(combined_protocol.read_bytes())
    registered = freeze['scenarios'][scenario]
    need(freeze['status']=='FROZEN_BEFORE_ANY_NEW_TRACKER_OR_DETECTOR_OUTPUT' and
         tuple(freeze['scenarios'])==TRAJECTORIES and registered['status']=='ADMITTED' and
         registered['policy']['path']==cfg.relative_to(root).as_posix() and
         registered['policy']['sha256']==sha256_file(cfg) and registered['run_id']==run_id and
         p['rollout_id']==run_id and p['scenario']==scenario and
         registered['source_snapshot_sha256']==PARENT_SNAPSHOT_SHA and
         p['reference_trajectory']['sha256']==registered['reference_trajectory_sha256'] and
         p['native_admission']['sha256']==registered['native_admission_sha256'] and
         p['reference_trajectory']['sha256']!=APPEARANCE_BASELINE_REFERENCE and
         p['native_admission']['sha256']!=APPEARANCE_BASELINE_ADMISSION and
         p['delivery_gap']['end_source_step_exclusive']-p['delivery_gap']['start_source_step']==500,
         'QUALITY_TRAJ_PROTOCOL_OR_SCENARIO_IDENTITY_MISMATCH')""")
    data = once(data, "p['protocol']=='APPEARANCE_01_SAME_PROCESS' and p['reference_trajectory']['sha256']==REFERENCE_SHA",
                "p['protocol']=='QUALITY_TRAJ_01_SAME_PROCESS'")
    data = once(data, "budget['dt_s']==DT and budget['max_steps']==859 and",
                """budget['dt_s']==DT and 0 < budget['max_steps'] <= MAX_PROTOCOL_STEPS and
         budget['max_steps']==registered['expected_steps'] and
         budget['wall_limit_s']==registered['wall_limit_s'] and""")
    data = once(data, """    need(p['native_admission']['sha256'] == NATIVE_ADMISSION_SHA and
         appearance['scope']""", """    for proof in p['native_artifacts']:
        locked(proof)
    need(admission['scenario']==scenario and admission['checked_reference_count']==budget['max_steps']+1 and
         admission['reference_sha256']==p['reference_trajectory']['sha256'] and
         admission['physics_steps']==0 and read(p['native_isolation'])['passed'] is True,
         'QUALITY_TRAJ_WRONG_NATIVE_RECEIPT')
    need(appearance['scope']""")
    data = once(data, "appearance_gate['model_sha256'] == COLLISION_MODEL and appearance_gate['reference_sha256'] == REFERENCE_SHA",
                "appearance_gate['model_sha256'] == COLLISION_MODEL and appearance_gate['reference_sha256'] == APPEARANCE_BASELINE_REFERENCE")
    data = once(data, """        first_formal_anchor_gates_execution_only=True,
        restore_verification=""", """        first_formal_anchor_gates_execution_only=True, scenario=scenario, rollout_id=run_id,
        trajectory_family_id=p['trajectory_family_id'], initialization_group_id=p['initialization_group_id'],
        parent_snapshot_id=p['parent_snapshot_id'], physical_source_group_id=p['physical_source_group_id'],
        object_instance_id=p['object_instance_id'], observation_branch_id='nominal_online',
        quality_trajectory_protocol=reference(combined_protocol), replay_delivery_gap=p['delivery_gap'],
        restore_verification=""")
    old_boot = (snapshot/'bootstrap_observation_pilot.py').read_text()
    boot = once(old_boot,"output.parent == root / 'raw'","output.parent == root / 'runs' and output.name == policy_path.stem")
    boot = once(boot,"policy['protocol'] == 'APPEARANCE_01_SAME_PROCESS'","policy['protocol'] == 'QUALITY_TRAJ_01_SAME_PROCESS'")
    diff = []
    for name, before, after in ((worker,old,data),(bootstrap,old_boot,boot)):
        compile(after,str(name),'exec')
        name.write_text(after,encoding='utf-8')
        diff.extend(difflib.unified_diff(before.splitlines(keepends=True),after.splitlines(keepends=True),
                    f'APPEARANCE-01/{name.name}',f'QUALITY-TRAJ-01/{name.name}'))
    (snapshot/'quality_trajectory_worker.patch').write_text(''.join(diff))


if __name__=='__main__':
    import sys
    prepare(Path(sys.argv[1]).resolve())
