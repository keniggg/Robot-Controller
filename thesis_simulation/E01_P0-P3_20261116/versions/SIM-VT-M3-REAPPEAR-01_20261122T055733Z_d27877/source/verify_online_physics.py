"""Seal terminal online artifacts, then independently check physical and tactile evidence."""
import argparse
from collections import Counter
from itertools import zip_longest
import json
from pathlib import Path

from audit_contact_runtime_reference import audit as original_physics
from audit_tactile_stop_archive import audit as original_tactile, sha


PARENT='SIM-VT-CONTACT-COOBS-01_20261121T065251Z_efc508'


def read(path):
    return json.loads(path.read_bytes())


def rows(path):
    with path.open(encoding='utf-8') as f:
        for line in f:
            yield json.loads(line)


def require(condition,message):
    if not condition:
        raise ValueError(message)


def save(path,data):
    with path.open('x',encoding='utf-8') as f:
        json.dump(data,f,ensure_ascii=False,indent=2,allow_nan=False)
        f.write('\n')


def ensure_terminal(root,trial):
    require(root in trial.parents and trial.parent==root/'raw','Trial is not inside new raw directory')
    iso=read(trial/'isolation_result.json')
    require(isinstance(iso['returncode'],int),'Terminal outer execution receipt missing')
    candidates=[trial/name for name in ('observation_result.json','worker_exception.json','bootstrap_or_worker_exception.json')]
    present=[p for p in candidates if p.is_file()]
    require(present,'No terminal worker result')
    return iso,present


def seal(root,trial):
    iso,terminal=ensure_terminal(root,trial)
    path=root/'audit/online_trial_prediction_seal.json'
    mapping={}
    for p in sorted(trial.rglob('*')):
        if p.is_symlink():
            continue
        if p.is_file() and p.suffix not in ('.pyc','.pyo'):
            label=p.relative_to(root).as_posix()
            mapping[label]={'sha256':sha(p),'bytes':p.stat().st_size}
    require(all(p.relative_to(root).as_posix() in mapping for p in terminal),'Terminal raw result absent from seal')
    require(not any('/supervision/' in k for k in mapping),'Supervision must stay outside prediction seal')
    detail=dict(status='ONLINE_ARTIFACTS_SEALED_BEFORE_SUPERVISION',
      run_directory=trial.relative_to(root).as_posix(),file_count=len(mapping),identity=mapping,
      engine_returncode=iso['returncode'],isolation_passed=iso.get('passed'),
      terminal_results=[p.relative_to(root).as_posix() for p in terminal],
      observed_raw_sequence=True,supervision_in_online_prediction_file_set=False)
    save(path,detail)
    return dict(status=detail['status'],file_count=len(mapping),seal_sha256=sha(path))


def side(x):
    names={x.get('body1'),x.get('body2')}
    if 'Link7' in names:
        return 'left'
    if 'Link8' in names:
        return 'right'
    return 'unmapped'


def physical_readback(root,trial):
    frozen=read(root/'configs/independent_source_contract.json')
    iso,terminal=ensure_terminal(root,trial)
    sealed=root/'audit/online_trial_prediction_seal.json'
    lineage=read(sealed)
    require(lineage['status']=='ONLINE_ARTIFACTS_SEALED_BEFORE_SUPERVISION','Prediction seal missing')
    for p in [trial/'isolation_result.json',*terminal]:
        require(sha(p)==lineage['identity'][p.relative_to(root).as_posix()]['sha256'],'Raw result no longer sealed')
    worker=read(terminal[0])
    if terminal[0].name!='observation_result.json' or not worker.get('real_mj_step_calls'):
        result=dict(status='NO_ADMITTED_PHYSICAL_EVIDENCE',terminal_file=terminal[0].relative_to(root).as_posix(),
            observed_steps=worker.get('real_mj_step_calls',worker.get('new_mj_steps')),
            observed_writes=worker.get('ctrl_write_calls'),terminal_status=worker.get('status'),
            isolation_passed=iso.get('passed'),seal_sha256=sha(sealed),no_new_readback_actions=True)
        save(root/'results/physical_tactile_readback.json',result)
        return result
    require(worker['actual_physical_trials']==1 and worker['original_worker_step_owner'] and
            worker['hardware_connected'] is False and worker['production_motion_authority'] is False,
            'Original simulation execution authority or trial count mismatch')
    identity_keys=('parent_snapshot_id','initialization_group_id','physical_source_group_id',
                   'object_instance_id','rollout_id','camera_condition_id')
    require(all(worker.get(k)==frozen.get(k) and isinstance(worker.get(k),str) and worker[k] for k in identity_keys),
            'Current physical source identity disagrees with independent initialization')
    require(worker['source_step']==read(trial/'start_snapshot.json')['source_step'] and worker['independent_source_group'],
            'Actual worker did not use new independent state')
    controls=original_physics(root,trial)
    tactile=original_tactile(trial/'tactile',trial/'decisions')
    require(not controls['known_guard_stops'] or not worker['complete_admitted_sequence'],
            'Guard stop hidden from physical status')
    preflight=read(trial/'same_process_preflight.json')
    require(preflight['pid']==worker['execution_pid'] and preflight['actual_mj_step_calls']==0 and
            preflight['actual_ctrl_write_calls']==0 and preflight['complete_source_integration_vector_unchanged'],
            'Same-process initialization was not zero-integration or state-exact')
    new_file=trial/'trajectory.jsonl'
    prior_file=root.parent/PARENT/'raw/contact_attempt_001/trajectory.jsonl'
    compare_fields=('source_step','simulation_time_s','ctrl','qpos','qvel','target_pos_m','target_quaternion_wxyz',
                    'opening_m','phase','robot_qpos','robot_qvel')
    counts=Counter()
    differences=Counter()
    side_counts=Counter()
    first_contact=None
    first_drift=None
    stop=read(trial/'decisions/stop_summary.json')
    confirmed_t=None
    for a,b in zip_longest(rows(new_file),rows(prior_file)):
        if a is not None:
            count={side(x) for x in a['strict_pad_contacts'] if x['pad_region_qualified'] and x.get('active_force_contact')}
            if count:
                side_counts['both' if count=={'left','right'} else '|'.join(sorted(count))]+=1
                if first_contact is None:
                    first_contact=dict(source_step=a['source_step'],time_s=a['simulation_time_s'],side=sorted(count))
            if a['source_step']==stop['confirmed_stop_source_step']:
                confirmed_t=a['simulation_time_s']
        if a is None or b is None:
            counts['unpaired_suffix_boundaries']+=1
            continue
        counts['paired_rows']+=1
        drift=[k for k in compare_fields if a[k]!=b[k]]
        if drift:
            if first_drift is None:
                first_drift=dict(new_step=a['source_step'],parent_step=b['source_step'],fields=drift)
            differences.update(drift)
        else:
            counts['exact_physical_rows']+=1
    post=worker['terminal_simulation_time_s']-confirmed_t if confirmed_t is not None else None
    if worker['termination_reason']=='POST_STOP_OBSERVATION_TARGET_REACHED':
        require(post is not None and abs(post-.500)<2e-8,'Post-stop 0.500 s drift')
        require(not controls['per_boundary_counts']['forbidden_pair_boundaries'],'Forbidden physical pairs in complete run')
    result=dict(status='PHYSICAL_TACTILE_EVIDENCE_VERIFIED',run_id=worker['run_id'],isolation_passed=iso['passed'],
      actual_simulation_trials=1,actual_mj_steps=worker['real_mj_step_calls'],actual_control_writes=worker['ctrl_write_calls'],
      hardware_connected=False,terminal_status=worker['termination_reason'],worker_pid=worker['execution_pid'],
      parent_snapshot_id=worker['parent_snapshot_id'],physical_source_group_id=worker['physical_source_group_id'],
      new_independent_initializations=1,new_object_instances=0,source_identity={k:worker[k] for k in identity_keys},
      actual_first_pad_contact=first_contact,active_pad_contact_sides=dict(side_counts),
      guard_readback=controls,tactile_readback=tactile,same_process_preflight_status=preflight['status'],
      post_confirm_observation_s=post,isolated_worker_wall_s=iso['wall_sec'],
      comparison_to_archived_physical_run={'paired_counts':dict(counts),'different_rows_by_field':dict(differences),
         'first_nonidentical_boundary':first_drift,'compared_fields':compare_fields,
         'comparison_basis':'position by relative row index, illustrative only, independent initialization',
         'parent_trajectory_sha256':sha(prior_file)},seal_sha256=sha(sealed),no_new_readback_actions=True)
    save(root/'results/physical_tactile_readback.json',result)
    return result


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    p.add_argument('--trial',type=Path,required=True)
    p.add_argument('--mode',choices=('seal','readback'),required=True)
    args=p.parse_args()
    root,trial=args.root.resolve(strict=True),args.trial.resolve(strict=True)
    result=(seal if args.mode=='seal' else physical_readback)(root,trial)
    print(json.dumps(result,ensure_ascii=False,indent=2))
