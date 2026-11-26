#!/usr/bin/env python3
"""Verify decisions against source-bound evidence and seal the release."""
import csv
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path


ROOT=Path(__file__).resolve().parents[1]
NATIVE='plans/original_native_replay'
DETAILS='plans/contact_detail_replay'


def load(path):
    return json.loads((ROOT/path).read_text())


def sha(path):
    path=Path(path)
    digest=hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda:stream.read(1024*1024),b''):
            digest.update(block)
    return digest.hexdigest()


def ref(path):
    return dict(path=path,sha256=sha(ROOT/path))


def write(name,obj):
    with (ROOT/name).open('x',encoding='utf-8') as stream:
        json.dump(obj,stream,ensure_ascii=False,indent=2)
        stream.write('\n')


def require(value,message):
    if not value:
        raise ValueError(message)


def main():
    g=load('results/support_geometry.json')
    h=load('results/historical_support_identity.json')
    n=load(f'{NATIVE}/exact_replay.json')
    sensitivity=load(f'{NATIVE}/plane_sensitivity.json')
    detail=load(f'{DETAILS}/contact_coordinates.json')
    proof=load(f'{DETAILS}/contact_coordinates_receipt.json')
    acm=load(f'{NATIVE}/planning_scene_and_acm.json')
    library=load('results/fcl_runtime_identity.json')
    figure=load('figures/figure_manifest.json')
    source=load('audit/execution_source_manifest_diagnostic.json')
    current = source['current_source_sha256']
    require(all(sha(path)==expected for path,expected in current.items()), 'execution source drift')
    for isolate in (NATIVE,DETAILS):
        require(load(isolate+'/isolation_result.json')['passed'],'original isolation failed')
    require(n['status']=='REJECTED_AS_ARCHIVED' and n['native_result']['start_valid'] is False
        and n['native_result']['valid'] is False and n['native_result_deterministic_fields_match'],
        'the original native refusal was not preserved')
    require(proof['unchanged_baseline_fields'] and detail['states'][0]['bounds']=='true'
            and detail['states'][0]['collision']=='true', 'diagnostic changed the source probe result')
    require(detail['fcl_header_version']=='0.6.1' and detail['base_link_factory_bvh_obbrss_double']=='true'
        and len({links['libraries']['libfcl.so.0.6']['sha256'] for links in library['links'].values()})==1,
        'FCL identity unverified')
    contacts=detail['states'][0]['contacts']
    require(len(contacts)==5 and {(c['first'],c['second']) for c in contacts}=={('base_link','observed_support')}
        and all(float(c['depth_m'])==-g['independent_raw_stl_plane_geometry']['lowest_signed_distance_m']
                and list(map(float,c['normal_in_planning_frame']))==[0.,0.,-1.]
                and float(c['position_in_planning_frame_m'][2])==0. for c in contacts),
        'contact data differ from stored mesh geometry')
    require(g['urdf_mjcf_base_mesh_byte_identical'] and g['mujoco']['same_weld_filter_applies']
        and g['mujoco']['mj_step_calls']==0 and g['mujoco']['render_calls']==0
        and not g['mujoco']['base_support_contact_in_forward'] and len(g['mujoco']['ordered_numerical_contacts'])==4,
        'MuJoCo same-state contact audit failed')
    require('detected_support' not in acm['acm']['entry_names'] and not acm['acm']['default_entry_names']
        and h['historical_native_counts']['objects_empty']==9151
        and h['historical_native_counts']['objects_nonempty']==0
        and h['install_fixture_identity_established'] is False, 'historical or ACM identity drift')
    require(all(v['diagnostic_only'] and not v['execution_authority'] for v in sensitivity['variants']),
        'diagnostic variant incorrectly attributed as admitted')
    require(all(sha(ROOT/'figures'/name)==digest for name,digest in figure['artifacts'].items())
        and sha(ROOT/figure['geometry_source']['path'])==figure['geometry_source']['sha256'], 'figure lineage mismatch')
    require(not list((ROOT/'runs').rglob('trajectory.jsonl')) and not list((ROOT/'runs').rglob('measurement_release.json')),
            'unexpected motion artifact')

    timestamp=datetime.now(timezone.utc).isoformat()
    decision=dict(case='D', status='BLOCKED', selected_utc=timestamp,
                  exact_frozen_scene_required=True, model_edited=False, collision_gate_edited=False,
                  changed_collision_pairs=[], source_planner_modified=False,
                  permitted_diagnostics=[ref(f'{NATIVE}/plane_sensitivity.json'),
                                         ref('source/moveit_scene_probe_diagnostic.patch')],
                  prerequisites_missing=['independent evidence identifying this specific support as installed base mate',
                    'validated design datum or uncertainty budget demonstrating no actual penetration for the intended scene'],
                  new_motion_authorized=False)
    write('configs/p2_decision.json',decision)
    status=dict(stop_phase='P2_CASE_D', native_fcl_start_valid=False, native_state_replay_count=1,
                fcl_scene_readback_count=1, diagnostic_shift_queries=4, probe_original_and_diagnostic_calls=2,
                p3_recovery_regression='NOT_ENTERED', p4_dynamic_trial='NOT_ENTERED',
                original_mujoco_worker_launched=False, trajectory_admitted=False,
                source_group_id=None, new_physical_source_groups=0, dynamic_trials=0,
                mj_forward_calls=g['mujoco']['mj_forward_calls'], mujoco_integration_steps=0,
                rgbd_exposures=0, renders=0, tactile_samples=0, yolo_inferences=0, hardware_connections=0,
                T1_T6_started=0, M0_M6='HOLD', sealed_utc=timestamp)
    write('runs/status.json',status)
    sections=[
        ('SUPPORT_GEOMETRY_ALIGNMENT','PASS','results/support_geometry.json'),
        ('SUPPORT_COLLISION_SEMANTICS','BLOCKED','configs/p2_decision.json'),
        ('NATIVE_FCL_START_VALIDITY','BLOCKED',f'{NATIVE}/exact_replay.json'),
        ('NATIVE_PLANNING_GUARDS','BLOCKED','reports/SIM-VT-SUPPORT-01_原生规划准入报告.md'),
        ('CARTON_DYNAMIC_PILOT','BLOCKED','runs/status.json'),
        ('RGBD_TACTILE_CAPTURE','BLOCKED','reports/SIM-VT-SUPPORT-01_动态先导结果.md'),
        ('ONLINE_DELIVERY_READINESS','BLOCKED','reports/SIM-VT-SUPPORT-01_后续独立工况准入.md'),
    ]
    acceptance={key:dict(status=outcome,evidence=ref(evidence)) for key,outcome,evidence in sections}
    write('results/acceptance.json',acceptance)
    with (ROOT/'audit/decision_log.jsonl').open('x',encoding='utf-8') as stream:
        for key, outcome, evidence in sections:
            stream.write(json.dumps(dict(item=key, outcome=outcome, evidence=ref(evidence),utc=timestamp),
                                    ensure_ascii=False)+'\n')
    lineage=[
        (f'{NATIVE}/exact_replay.json','source/support_native_replay.py','configs/source_binding.json'),
        (f'{NATIVE}/plane_sensitivity.json','source/support_native_replay.py',f'{NATIVE}/exact_replay.json'),
        (f'{NATIVE}/planning_scene_and_acm.json','source/support_native_replay.py',f'{NATIVE}/explicit_planning_scene.ros'),
        (f'{DETAILS}/contact_coordinates.json','source/moveit_scene_probe_diagnostic.cpp',f'{DETAILS}/exact_query.json'),
        ('results/support_geometry.json','source/inspect_support_geometry.py','configs/source_binding.json'),
        ('results/historical_support_identity.json','source/audit_historical_support.py','configs/source_binding.json'),
        ('results/fcl_runtime_identity.json','source/runtime_identity.py',f'{DETAILS}/contact_coordinates_receipt.json'),
        ('figures/figure_manifest.json','source/plot_support_evidence.py','results/support_geometry.json')]
    with (ROOT/'data_lineage.csv').open('x',encoding='utf-8',newline='') as stream:
        writer=csv.writer(stream)
        writer.writerow(['artifact','artifact_sha256','source','source_sha256','input','input_sha256'])
        for item in lineage:
            writer.writerow([part for path in item for part in (path,sha(ROOT/path))])
    write('experiment_manifest.json',dict(schema=1, task=ROOT.name, status=status, acceptance=acceptance,
        case_selection=ref('configs/p2_decision.json'), source_inputs=ref('configs/source_binding.json'),
        executed_source=ref('audit/execution_source_manifest_diagnostic.json'), figures=ref('figures/figure_manifest.json'),
        lineage=ref('data_lineage.csv'), decision_log=ref('audit/decision_log.jsonl')))
    files=sorted(p for p in ROOT.rglob('*') if p.is_file() and not p.is_symlink())
    with (ROOT/'SHA256SUMS').open('x',encoding='utf-8') as stream:
        for path in files:
            stream.write(f'{sha(path)}  {path.relative_to(ROOT)}\n')
    print(f'{len(files)} archived objects hashed, no authorized physical motion')


if __name__=='__main__':
    main()
