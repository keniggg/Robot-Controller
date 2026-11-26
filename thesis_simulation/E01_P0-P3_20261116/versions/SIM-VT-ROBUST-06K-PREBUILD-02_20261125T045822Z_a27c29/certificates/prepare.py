"""Reconcile the sealed decision matrix and give each item its own new-identity artifact contract."""
import csv,hashlib,json,shutil
from collections import Counter
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
J=ROOT.parent/'SIM-VT-ROBUST-06J_20261125T030413Z_2aa19c'
OUT=ROOT/'certificates'
# Each field denotes a distinct role to be satisfied by the new, independently pinned build evidence.
fields={
 1:('terminal_set_check','equilibrium dynamics_fp solver_map terminal_metric inclusion_receipt'),
 2:('terminal_set_check','partition_root partition_nodes leaf_bounds roundoff_terms inclusion_receipt'),
 3:('prefix_247_check','control_reference equilibrium prefix_manifest reachable_edges terminal_receipt'),
 4:('timing_493_check','control_reference stop_owner sampling_clock timing_manifest'),
 5:('inflight_986_check','reachable_edges timing_manifest inflight_manifest dwell_hold_drift local_geometry'),
 6:('local_geometry_review','mesh_transforms joint_tube stop_reachable rounding_reserve all_pair_lower_bounds'),
 7:('state_108_check','equilibrium reference_row0 state_layout raw_state_bytes readback_receipt'),
 8:('model_structure_check','left_right_qpos actual_finger_bounds position_servos equality_terms equality_activation'),
 9:('prefix_247_check','control_reference controller equilibrium environment joint_limits local_geometry'),
 10:('stop_owner_review','writer_identity queue_contract latch_behavior feedback_clock failure_receipt'),
 11:('watchdog_review','watchdog_policy supervisor_identity clock_domain disconnection_receipt durable_stop'),
 12:('new_release_review','new_release_manifest zero_budget_elf candidate_elf runtime_dependencies step_entry_audit'),
 13:('new_authority_review','release_manifest external_authority off_guest_witness epoch_and_ledger new_domain'),
 14:('independent_post_step_review','observer_identity release_manifest pre_post_states fcl_before_after event_sequence')}
def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()
idx=json.loads((OUT/'parent/certificate_sources_portable.json').read_text())
source={r['source_key']:r for r in idx}
with (OUT/'parent/certificate_rebinding_matrix.csv').open(encoding='utf-8-sig') as f:rows=list(csv.DictReader(f))
contracts=[]
for row in rows:
    i=int(row['编号']);key=row['bench_evidence/source_hashes.json_key'];item=source[key];origin=J/item['snapshot']
    assert sha(origin)==item['sha256'] and origin.stat().st_size==item['bytes']
    dest=OUT/'historical'/item['snapshot']
    dest.parent.mkdir(exist_ok=True,parents=True);shutil.copyfile(origin,dest)
    group=row['classification']
    action='REPLACE_AUTHORITY' if group=='INVALID_UNDER_NEW_IDENTITY' else 'VERIFY_NEW_BINDING'
    vid,roles=fields[i]
    contracts.append({'id':i,'item':row['审查对象'],'classification':group,'action':action,
        'historical_file':dest.relative_to(ROOT).as_posix(),'historical_sha256':item['sha256'],
        'validation_owner':vid,'new_artifact_roles':['model_bytes','build_receipt',*roles.split()],
        'acceptance':row['新身份验收条件'],'failure':row['失败或阻断条件'],'new_build_id':None,
        'mathematical_or_execution_qualification':'PENDING','release_authority':False})
assert [r['id'] for r in contracts]==list(range(1,15))
assert Counter(r['classification'] for r in contracts)=={'REUSABLE':2,'REBOUND_REQUIRED':5,'RECOMPUTE_REQUIRED':5,'INVALID_UNDER_NEW_IDENTITY':2}
(OUT/'binding_contracts.json').write_text(json.dumps(contracts,ensure_ascii=False,indent=2)+'\n')
with (ROOT/'CERTIFICATE_REBINDING_READY.csv').open('x',encoding='utf-8-sig',newline='') as f:
    writer=csv.DictWriter(f,fieldnames=list(contracts[0]));writer.writeheader()
    for row in contracts:writer.writerow({**row,'new_artifact_roles':'|'.join(row['new_artifact_roles'])})
