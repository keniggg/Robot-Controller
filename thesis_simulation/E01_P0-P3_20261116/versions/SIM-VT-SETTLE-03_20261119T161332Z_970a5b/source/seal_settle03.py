"""Verify the SSD evidence, then seal new artifacts (no simulator dependency)."""
import csv
import datetime
import hashlib
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def sha(p):
    h = hashlib.sha256()
    with p.open('rb') as f:
        for chunk in iter(lambda: f.read(1024 * 1024), b''):
            h.update(chunk)
    return h.hexdigest()


def read(p):
    return json.loads((ROOT / p).read_bytes())


def new(p, value):
    with (ROOT / p).open('x', encoding='utf-8') as f:
        f.write(json.dumps(value, indent=2, ensure_ascii=False, allow_nan=False) + '\n')


def ref(p):
    return {'path': str(p), 'sha256': sha(ROOT / p)}


def checked(entry):
    if sha(ROOT / entry['path']) != entry['sha256']:
        raise ValueError('Evidence identity mismatch: ' + entry['path'])


def close():
    q = Path('characterization/physical')
    post = Path('characterization/restore')
    native = Path('runs/native_rejection')
    p, r, n = read(q/'settling_result.json'), read(post/'post_settle_revalidation.json'), read(native/'native_measured_state_rejection.json')
    anchor = read('configs/geometry_envelope.json')
    acceptance = read('evaluation/acceptance.json')
    for rr in (p['trajectory'],p['snapshot'],p['policy'],p['model'],p['characterization_profile'],
               p['fixture'],r['snapshot'],n['native_queries'],n['native_startup_readiness'],n['native_stdout']):
        checked(rr)
    for rr in anchor['source_files'].values():
        checked(rr)
    for loc in [Path('characterization/preflight_v2'),q,post,native]:
        iso = read(loc/'isolation_result.json')
        assert iso['passed'] and iso['returncode'] == 0 and iso['sandbox']['private_namespace_verified']
        assert iso['seccomp']['installed'] and not iso['seccomp']['network_syscalls_permitted']
        assert not (iso['source_changed'] or iso['import_violations'] or iso['boundary_attempts'])

    assert p['status']=='CHARACTERIZATION_PASS' and p['steps']==128 and p['active_support_steps']==128
    assert not p['guard_failure'] and not p['motion_permission']
    rows = [json.loads(l) for l in (ROOT/q/'trajectory.jsonl').read_text().splitlines()]
    assert len(rows) == p['steps']+1
    assert rows[0]['step']==0 and not rows[0]['active_support']
    assert all(y['step']==i and abs(y['simulated_seconds']-i*.002)<1e-12 for i,y in enumerate(rows))
    assert all(y['actuator_position_reference']==rows[0]['actuator_position_reference'] for y in rows)
    assert all(y['active_support'] and len(y['support_contacts'])==4 and y['stage_guard']=='CLEAR'
               and y['support_force_up_n']>1e-6 and not any(y['warning_counts']) and not y['unexpected_pairs']
               and all(z['active'] and z['efc_address']>=0 and {z['geom1'],z['geom2']}=={21,23}
                       for z in y['support_contacts']) for y in rows[1:])
    lo,hi = p['window']['first_step'],p['window']['last_step']
    w = rows[lo:hi+1]
    assert len(w)==101 and math.isclose(w[-1]['simulated_seconds']-w[0]['simulated_seconds'],.2,abs_tol=1e-12)
    assert all(y['stable_sample'] and y['linear_speed_m_s']<=.00125 and
               y['angular_speed_rad_s']<=.03030029084417448 for y in w)
    assert next(y['step'] for y in rows if y['original_0p250mm_center_exceeded'])==17
    endpoint=('target_pos_m','target_quaternion_wxyz','support_force_up_n','support_penetration_m',
              'linear_speed_m_s','angular_speed_rad_s','actuator_position_reference')
    assert (r['passed'] and r['new_physical_steps']==0 and r['full_integration_vector_exact_after_import']
            and r['persistent_state_exact_after_forward'] and r['source_time_preserved']==p['simulated_seconds']
            and r['original_guard']['passed'] is False and r['original_support_subcondition_violated']
            and not r['execution_authority'])
    assert all(r['recomputed'][k]==rows[-1][k] for k in endpoint)
    assert n['native_requests']==1 and n['new_actual_state_fcl_checks']==0 and n['raw_native_rejection_verified']
    assert n['raw_native_response']['error']=='50mm aperture exceeded' and not n['execution_authority']
    assert n['request']['objects'][0] or n['request']['objects']
    assert n['request']['right_finger_position_m']==r['native_projection']['right_finger_m']>.025
    exact_target=next(x for x in n['request']['objects'] if x['id']=='diagnostic_target')
    assert exact_target==r['native_projection']['diagnostic_target']
    assert 'fixed_fixture_contact_contract' not in n['request']
    assert acceptance['NATIVE_FCL_RECHECK']['status']=='BLOCKED' and acceptance['STATIC_HOLD_PILOT']['status']=='NOT_RUN'
    # The one-use token and physical outputs are the sole new characterization.
    launches=list((ROOT/'runs').glob('one_physical_launch*.json'))
    assert len(launches)==1 and not list(ROOT.glob('runs/*hold*'))
    assert sum((x/'trajectory.jsonl').exists() for x in (ROOT/'characterization').iterdir())==1
    pref=read('evaluation/SETTLE-03_prefix_comparison.json')
    assert pref['all_common_fields_equal'] and not pref['new_changed_reference_steps']
    new('tests/archive_invariant_check.json', dict(passed=True, physics_steps=len(rows)-1,
        active_support_steps=128, sampled_window_boundaries=len(w), archive_prefix_fields_equal=True,
        original_native_request_rejected=True, same_state_fcl_checks=0, audit_only=True))

    figures=read('audit/SETTLE-03_figure_entries.json')
    if isinstance(figures,dict):
        figures=figures['figures']
    assert len(figures)==5
    for f in figures:
        for record in [*f['source'],*f['outputs'],*f['numerical_source'],f['generator']]:
            checked(record)
    new('figure_manifest.json',dict(version=ROOT.name, figures=figures))
    with (ROOT/'data_lineage.csv').open('x',encoding='utf-8',newline='') as f:
        w=csv.writer(f)
        w.writerow(('artifact','artifact_sha256','source','source_sha256','generator','generator_sha256','scope'))
        for fig in figures:
            gen=fig['generator']
            for a in fig['outputs']:
                for entry in fig['source']+fig['numerical_source']:
                    w.writerow((a['path'],a['sha256'],entry['path'],entry['sha256'],gen['path'],gen['sha256'],fig['scope']))
        for out, source, gen, note in [
            (q/'trajectory.jsonl', 'configs/geometry_envelope.json','source/worktree/simulation_validation/research_carton_settling.py','one baseline fixed-reference physical run'),
            (q/'physically_settled_initial_state.json',q/'trajectory.jsonl','source/worktree/simulation_validation/research_carton_settling.py','sealed physical endpoint, not admitted start'),
            (post/'post_settle_revalidation.json',q/'physically_settled_initial_state.json','source/worktree/simulation_validation/research_carton_post_settle.py','independent restore, zero integration'),
            (native/'native_measured_state_rejection.json',post/'post_settle_revalidation.json','source/check_measured_native_rejection.py','one input rejection; no actual-state FCL'),
            ('configs/geometry_envelope.json','source/derive_geometry_envelope.py','source/derive_geometry_envelope.py','pre-registered characterization envelope')]:
            o,i,g=ref(out),ref(source),ref(gen)
            w.writerow((o['path'],o['sha256'],i['path'],i['sha256'],g['path'],g['sha256'],note))
    new('models/frozen_model_identity.json',dict(model=ref(q/'scene/model.xml'),
        measured_camera=ref(q/'measured_camera_audit.json'), assets=[
            ref(i.relative_to(ROOT)) for i in sorted((ROOT/q/'scene/assets').iterdir()) if i.is_file()],
        fixture=p['fixture'], same_as_settle01=p['model']))
    new('audit/linked_source_paths.json',{str(i.relative_to(ROOT)):str(i.resolve(strict=True))
        for i in ROOT.rglob('*') if i.is_symlink()})
    new('experiment_manifest.json',dict(version=ROOT.name,
        sealed_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),
        status='CHARACTERIZATION_PASS__RESTORE_PASS__NATIVE_ADMISSION_BLOCKED',
        model_sha256=anchor['frozen_model_sha256'], source_group_id=p['terminal_observation']['source_group_id']
            if 'source_group_id' in p['terminal_observation'] else rows[0]['source_group_id'],
        physical_characterization_trials=1, new_stepping=128, physical_simulated_s=.256,
        state_restorations=1, restoration_integrations=0, native_diagnostic_requests=1,
        actual_recovered_state_fcl_checks=0, formal_static_hold_trials=0, robot_motion_permissions=0,
        hardware_connections=0, rgbd_frames=0, tactile_samples=0, T1_T6='NOT_RUN', M0_M6='HOLD', C0_C4='NOT_RUN',
        acceptance=ref('evaluation/acceptance.json'), primary_results=[ref(q/'settling_result.json'),
            ref(post/'post_settle_revalidation.json'),ref(native/'native_measured_state_rejection.json')],
        model_identity=ref('models/frozen_model_identity.json'), frozen_physics_budget=ref('configs/frozen_budget.json'),
        source_manifest=ref('audit/execution_source_manifest_v2.json'), native_probe_manifest=ref('audit/native_rejection_source_manifest.json'),
        figures=ref('figure_manifest.json'), lineage=ref('data_lineage.csv'), checksums='SHA256SUMS'))
    pairs=[(p.relative_to(ROOT),sha(p)) for p in sorted(ROOT.rglob('*')) if p.is_file() and p.name!='SHA256SUMS']
    with (ROOT/'SHA256SUMS').open('x',encoding='utf-8') as f:
        for p,d in pairs:
            f.write(f'{d}  {p}\n')
    print(f'Sealed {len(pairs)} archived artifacts and source links, including {len(figures)} figure pairs.')


if __name__=='__main__':
    close()
