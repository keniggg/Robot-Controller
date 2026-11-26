"""Offline cross-check of the native observation admission and exact checked samples."""
import argparse
import hashlib
import json
from pathlib import Path
import struct


def digest(path):
    h = hashlib.sha256()
    with path.open('rb') as src:
        for buf in iter(lambda: src.read(1024*1024), b''):
            h.update(buf)
    return h.hexdigest()


def load(path):
    return json.loads(path.read_bytes())


def packed(values):
    return struct.pack('<%dd' % len(values), *map(float, values))


def enabled(matrix):
    names = matrix['names']
    assert not matrix['default_names'] and not matrix['default_values']
    assert len(names)==len(matrix['entries'])
    assert all(len(row)==len(names) for row in matrix['entries'])
    return {(a,b) for a,row in zip(names,matrix['entries']) for b,value in zip(names,row) if value=='true'}


def audit(version):
    plans = version/'plans'
    run = plans/'native_observation_v4'
    iso = load(run/'isolation_result.json')
    assert iso['passed'] and iso['sandbox']['private_namespace_verified']
    assert not iso['seccomp']['network_syscalls_permitted']
    assert not any(iso[k] for k in ('source_changed','import_violations','boundary_attempts'))
    adm = load(plans/'native_admission.json')
    assert adm['status']=='PASS'
    assert adm['source_sha256']==digest(version/'evidence/observed_start.json')
    assert adm['model_sha256']==digest(version/'models/frozen_scene/model.xml')
    for key,name in (('reference_sha256','reference_trajectory.json'),('path_sha256','native_trajectory.json'),
                     ('reference_camera_fk_sha256','reference_camera_fk.json')):
        assert adm[key]==digest(plans/name)==digest(run/name)
    picked = adm['chosen_candidate']
    raw_refs = run/(picked+'_verify_references_result.json')
    raw_req = run/(picked+'_verify_references_request.json')
    raw_native_plan = run/(picked+'_plan_result.json')
    assert (adm['native_result_sha256'],adm['native_request_sha256'],adm['plan_result_sha256'])==(
            digest(raw_refs),digest(raw_req),digest(raw_native_plan))
    c = load(raw_refs)
    assert c['verified']=='true' and c['start_valid']=='true'
    assert c['source_sha256']==adm['source_sha256']==load(raw_req)['source_sha256']
    original, amended = map(lambda k: enabled(c[k]),('collision_acm_before','collision_acm_after'))
    delta={('base_link','observed_support'),('observed_support','base_link')}
    assert amended-original==delta and not original-amended
    source = load(version/'evidence/observed_start.json')
    assert source['source_step']==228 and source['model_sha256']==adm['model_sha256']
    native_state=list(map(float,(c['actual_start_readback'][n] for n in
        ('Joint1','Joint2','Joint3','Joint4','Joint5','Joint6','left_finger','right_finger'))))
    assert packed(native_state)==packed(source['qpos'][:8])
    assert len(c['world_objects'])==len(source['world_objects'])==3
    world={x['id']:x for x in source['world_objects']}
    for x in c['world_objects']:
        assert x['type']==world[x['id']]['type']
        assert all(packed(x[key])==packed(world[x['id']][key]) for key in ('transform','size'))
    r = load(plans/'reference_trajectory.json')
    cam = load(plans/'reference_camera_fk.json')
    qs = r['samples']
    n=len(qs)
    assert n==adm['checked_reference_count']==int(c['reference_count'])==len(cam['samples'])
    assert n==len(c['reference_checks'])==len(load(raw_req)['reference_positions'])
    for i,(q,y,camrow) in enumerate(zip(qs, c['reference_checks'], cam['samples'])):
        assert i==q['step']==int(y['step'])==camrow['step']
        assert y['valid']=='true' and camrow['frustum_all_box_corners']
        assert packed(q['arm_position_rad'])==packed(y['positions'])
        assert q['elapsed_simulation_s']==i*.002 and camrow['elapsed_simulation_s']==q['elapsed_simulation_s']
    assert min(float(y['world_distance_m']) for y in c['reference_checks'])==adm['min_world_distance_m']>0.
    assert min(float(y['self_distance_m']) for y in c['reference_checks'])==adm['min_self_distance_m']>0.
    assert packed(qs[0]['arm_position_rad']+r['fixed_finger_ctrl_m'])==packed(source['ctrl'])
    assert packed(qs[r['checkpoints']['transition_end']]['arm_position_rad'])==packed(source['qpos'][:6])
    result = load(raw_native_plan)
    assert result['solved']=='true' and result['start_valid']=='true' and result['goal_valid']=='true'
    assert result['points'][0]['positions']!=result['points'][-1]['positions']
    assert float(result['points'][-1]['time_from_start_sec'])==adm['native_trajectory_duration_s']>0.
    return dict(status='NATIVE_OBSERVATION_ARCHIVE_READBACK_PASS', planned_reference_checks=n,
        native_validity_checks=int(result['validity_checks']), native_geometric_dense_checks=int(result['dense_postcheck_count']),
        native_trajectory_duration_s=adm['native_trajectory_duration_s'], trials_run=0, physics_steps=0,
        same_source_exact_modalities=['measured_8_state','carton_pose','fixed_mount','worktop'],
        authority='historical directory checks only; no original static token reused', acm_only_addition=[list(pair) for pair in sorted(delta)],
        motion_controller='original Noetic polynomial with C2 boundary adaptation; checked final reference rows', continuous_fcl=False)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,default=Path('.'))
    print(json.dumps(audit(p.parse_args().root.resolve()),indent=2,ensure_ascii=False))
