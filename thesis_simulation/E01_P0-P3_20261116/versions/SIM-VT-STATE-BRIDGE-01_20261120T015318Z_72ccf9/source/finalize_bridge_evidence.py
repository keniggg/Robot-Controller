"""Bind independent restored state to the audit-only native input decision."""
import csv
import datetime
import hashlib
import json
from pathlib import Path

ROOT=Path(__file__).resolve().parents[1]


def sha(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for x in iter(lambda:f.read(1024*1024),b''):h.update(x)
    return h.hexdigest()


def read(rel):
    return json.loads((ROOT/rel).read_bytes())


def new(rel,value):
    with (ROOT/rel).open('x',encoding='utf-8') as f:
        f.write(json.dumps(value,ensure_ascii=False,indent=2,allow_nan=False)+'\n')


def ref(rel):
    return dict(path=str(rel),size_bytes=(ROOT/rel).stat().st_size,sha256=sha(ROOT/rel))


def row(status,reason,evidence):
    return dict(status=status,reason=reason,evidence=ref(evidence))


def finalize():
    recovery='runs/restore_v3/restore_identity.json'
    source_snapshot='evidence/parent/settled_snapshot.json'
    model='models/frozen_scene/model.xml'
    native='evidence/parent/native_rejection.json'
    mapping='evaluation/bilateral_mapping_receipt.json'
    decision='evaluation/native_admission.json'
    accept='evaluation/acceptance.json'
    r=read(recovery); s=read(source_snapshot); n=read(native); m=read(mapping)
    x=read('evaluation/fresh_restore_mapping_crosscheck.json')
    iso=read('runs/restore_v3/isolation_result.json')
    assert iso['passed'] and iso['sandbox']['private_namespace_verified'] and not iso['seccomp']['network_syscalls_permitted']
    assert not (iso['source_changed'] or iso['import_violations'] or iso['boundary_attempts'])
    assert r['status']=='STATE_RESTORE_IDENTITY_PASS' and r['physics_integrations']==0 and r['forward_calls']==1
    assert r['source_integrated_state']==r['readback_integrated_state']==r['post_forward_integrated_state']==s['state']
    assert r['exact_full_vector_on_import'] and r['exact_full_vector_after_forward']
    assert r['simulation_time_s']==s['source_simulated_seconds'] and not r['cold_start_guard_called']
    assert n['raw_native_response']['error']=='50mm aperture exceeded' and n['new_actual_state_fcl_checks']==0
    q={name:j['qpos'] for name,j in r['robot_joints'].items()}
    l, v=q['left_finger'],q['right_finger']
    assert l==m['named_signed_positions_unchanged_m']['left_finger']
    assert v==m['named_signed_positions_unchanged_m']['right_finger'] and v>.025
    assert l!=-v and not m['native_exact_encoding_eligible']
    assert all(j['joint_range'][0]<=j['qpos']<=j['joint_range'][1] for j in r['robot_joints'].values())
    for z in read('audit/windows_source_crosswalk.json').values():
        assert sha(ROOT/z['bundle_path'])==z['sha256'],z['bundle_path']
    label=datetime.datetime.now(datetime.timezone.utc)
    expires=datetime.datetime.fromisoformat(r['historical_fixture_valid_until'].replace('Z','+00:00'))
    assert label>=expires
    new(decision,dict(
        status='BLOCKED', mode='POST_SETTLE', moveit_state_kind='candidate record only; not an instantiated native RobotState',
        named_joint_positions_unchanged=q, projection_performed=False, platform_source=ref(recovery),
        parents=[ref(source_snapshot),ref(native)], authority=False,
        source_step=r['source_step'], source_sim_time_s=r['simulation_time_s'], model_sha256=r['model_sha256'],
        historical_scene_sha256=r['scene_sha256'],historical_fixture_contract_sha256=r['fixture_sha256'],
        actual_world_geometry=r['world_objects']+[r['carton_free_joint']['current_world_geom']],
        actual_right_m=v, actual_left_m=l, native_scalar_cap_m=.025, over_cap_m=v-.025, strict_mimic_residual_m=l+v,
        status_origin='current lossless software precheck; corroborated by archived native refusal',
        native_input_guard_reference='moveit_native_core_fixture.cpp:141-143',
        historical_fixture_expired_utc=r['historical_fixture_valid_until'], historical_fixture_current=False,
        historical_fixture_applied=False, fixture_pair_change_count=0, collision_result=None,
        reason_codes=['NATIVE_RIGHT_INPUT_OUTSIDE_LIMIT','EXACT_DOUBLE_FINGER_UNREPRESENTABLE_BY_NATIVE_MIMIC',
                      'HISTORICAL_FIXTURE_EXPIRED_AND_TARGET_TRANSFORM_DIFFERENT'],
        referenced_historical_native_response=n['raw_native_response'], new_native_requests=0, new_fcl_queries=0,
        zero_displacement_plan=None, nonzero_observation_plan=None,
        execution_authority=False, steps=0, hardware_connections=0))
    rows=dict(
        STATE_RESTORE_IDENTITY=row('PASS','zero-step import and one forward; all 146 state elements bit-identical',recovery),
        GRIPPER_JOINT_MAPPING=row('PASS','exact named SI positions, no conversion or clamping; ten targeted tests',mapping),
        BILATERAL_APERTURE_SEMANTICS=row('PASS','independent joint travel, command stroke and CAD mesh projection',recovery),
        NATIVE_LIMIT_CONSISTENCY=row('PARTIAL','joint model ranges agree; strict legacy native input cap and mimic cannot represent measured endpoint','evaluation/gripper_semantics_audit.json'),
        MOVEIT_START_STATE=row('BLOCKED','right cap and exact mimic incompatibility',decision),
        NATIVE_FCL=row('BLOCKED','start precondition fails; no new FCL query or collision result',decision),
        STATIC_PLANNING=row('NOT_RUN','no native start/FCL',decision),
        NONZERO_OBSERVATION_PLAN=row('NOT_RUN','no prerequisite static plan or FCL',decision))
    new(accept,rows)
    g=read('audit/archived_gripper_plot_sources.json')
    g['portable_inputs']=[ref('evidence/parent/trajectory.jsonl'),ref('evidence/parent/settling_result.json')]
    for item in g['outputs']+[g['generator']]:
        assert sha(ROOT/item['path'])==item['sha256']
    new('figure_manifest.json',dict(version=ROOT.name,figures=[g]))
    with (ROOT/'data_lineage.csv').open('x',encoding='utf-8',newline='') as f:
        w=csv.writer(f)
        w.writerow(['artifact','sha256','source','source_sha256','generator'])
        for a, ins, id_ in [
          (recovery,[source_snapshot,model,'configs/restore_inputs_v3.json'],'source/restore_state_bridge_v3.py'),
          (mapping,[source_snapshot,'evidence/parent/post_settle_revalidation.json'],'source/gripper_state_mapping.py'),
          (decision,[recovery,native],'source/finalize_bridge_evidence.py'),
          ('evaluation/fresh_restore_mapping_crosscheck.json',[recovery,mapping],'source/verify_restore_mapping.py')]+[
          (item['path'],[i['path'] for i in g['portable_inputs']],g['generator']['path']) for item in g['outputs']]:
            for b in ins:
                w.writerow([a,sha(ROOT/a),b,sha(ROOT/b),id_])
    reports=[ref(p.relative_to(ROOT)) for p in sorted((ROOT/'reports').glob('*.md'))]
    assert len(reports)==7
    new('manifest.json',dict(
        version=ROOT.name,status='RESTORE_AND_MAPPING_PASS__NATIVE_START_BLOCKED',
        sealed_utc=label.isoformat(), parent='SIM-VT-SETTLE-03_20261119T161332Z_970a5b',
        source_clock=r['simulation_time_s'],source_step=r['source_step'],
        physically_integrated_steps_new=0,settling_trials_new=0,restored_state_successes=1,
        new_motion=0,hardware_connections=0, new_native_query_count=0,new_FCL_query_count=0,
        new_static_plans=0,new_nonzero_observation_plans=0,M0_M6='HOLD',T1_T6='NOT_RUN',C0_C4='NOT_RUN',
        key_evidence=[ref(recovery),ref(mapping),ref(decision),ref('evaluation/fresh_restore_mapping_crosscheck.json'),ref(native)],
        acceptance=ref(accept),reports=reports,figure_manifest=ref('figure_manifest.json'),
        source_inventory=ref('audit/windows_source_crosswalk.json'),lineage=ref('data_lineage.csv'),
        windows_handoff=dict(folder='handoff',zip='Windows_手动交接_'+ROOT.name+'.zip',
              manifest='文件清单.csv', verification='ZIP校验.json'),
        checksum_list='SHA256SUMS'))


if __name__=='__main__':
    finalize()
