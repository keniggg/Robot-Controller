import hashlib,json
from pathlib import Path
W=Path(__file__).resolve().parents[2]
S=Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_frozen_no_skin_20261012T021050Z')
D=W/'.runtime/gen10_supplement_handoff_authority_20261012/delivery_manifest.json'
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
read=lambda p:json.loads(Path(p).read_text())
assert sha(D)=='c03b53086f089974be7c3672df56dfffec7ca3ae42f5ab99c5ed66cebcfe13ae'
d=read(D);stage=Path(d['candidate_root'])
for row in d['files']:
 assert sha(stage/row['path'])==row['candidate_sha256'],row['path']
 p=W/row['destination'];assert (sha(p) if p.exists() else None)==row['base_sha256'],row['path']
r=read(S/'verification/gen10_handoff_lifecycle_final/result.json')
assert r['passed'] and r['source_unchanged'] and r['delivery_sha256']==sha(D)
assert r['summary']==dict(tests=40,failures=0,errors=0,skipped=0)
for p,h in r['source_sha256'].items():assert sha(stage/p)==h,p
imports=read(S/'verification/gen10_handoff_lifecycle_final/imports.json')
assert all(str(Path(v['path']).resolve()).startswith(str(stage.resolve())+'/') and sha(v['path'])==v['sha256'] for v in imports.values())
fixture=read(S/'verification/gen10_ingress_fixture_corrected/result.json')
assert fixture['passed'] and fixture['summary']==dict(tests=64,failures=0,errors=0,skipped=0)
for p,h in fixture['source_sha256'].items():assert sha(stage/p)==h,p
remote='src/alicia_grasp_modes/src/alicia_grasp_modes/station_compute_wait_remote.py'
assert sha(stage/remote)==sha(W/remote)=='a3cfb38bee9aafb7e808660f29a25244a01f9fc5763e85f251866076bacf8831'
other=read(S/'verification/gen10_handoff_independent_candidate_r3/result.json')
assert other['passed'] and other['counts']==dict(tests=67,failures=0,errors=0,skipped=0)
for v in other['files'].values():assert sha(v['path'])==v['sha256'],v['path']
analysis=S/'gen10_analysis/handoff_lifecycle_independent/lifecycle_analysis.json'
assert sha(analysis)=='8c4b481a752faf4ffd3336768168173661519f7d7afd6791edeb50ddc2d25ef7'
evidence=[analysis,analysis.with_suffix('.md'),D]
for directory,names in {
 'verification/gen10_handoff_lifecycle_final':['result.json','imports.json','pytest.xml','pytest.log'],
 'verification/gen10_ingress_fixture_corrected':['result.json','imports.json','pytest.xml','pytest.log'],
 'verification/gen10_ingress_existing_baseline':['pytest.xml','pytest.log'],
 'verification/gen10_handoff_independent_candidate_r3':['result.json','imports.json','pytest.xml','pytest.log'],
 'verification/gen10_handoff_independent_baseline_r2':['result.json','imports.json','pytest.xml','pytest.log'],
 'gen10_analysis/authority_revocation_independent':['closed_events.json'],
}.items():evidence.extend(S/directory/n for n in names)
result=dict(schema=1,passed=True,review_kind='independent_static_and_offline_lifecycle_review',
 delivery=str(D),delivery_sha256=sha(D),candidate_root=str(stage),
 source_sha256={p:h for p,h in r['source_sha256'].items()},
 test_scope=sorted(set(r['test_scope']+fixture['scope'])),
 tests=dict(final_lifecycle=r['summary'],existing_ingress_and_requalification=fixture['summary'],
   separate_independent_actual_mro=other['counts'],original_ingress_baseline={'tests':16,'failures':2,'errors':0,'skipped':0},
   original_handoff_counterexample={'tests':12,'failures':12,'errors':0,'skipped':0}),
 findings_resolved=[
  'Exact old owner retained before disarm; no restoration of station lease, geometry or execution authority.',
  'False objects require matching same-source typed status; unresolved messages block commits, waits release callback locks, and wait-to-lock races re-enter the same bounded wait without retrying an action.',
  'Remote session ACK does not retire unknown producer. Source intake closes only after original preparation verifies both executing ACKs; original old-worker normal and exception paths honor the measurement lease.',
  'Original parent contract is validated at max(message source,parent source); both are bounded by current time and the successful two-ACK cutoff.',
  'At most two prior transitions preserve delayed exact old notifications across a new station and another handoff. Shared unresolved obligations cannot disappear on transition.',
  'Original real loss, stop, manual, epoch, malformed or untyped proof, rich invalid plan, source and phase/session expiry remain rejecting.',
  'Real base near-field contact freeze now uses the existing bound action guard; direct freeze cannot clear a real revocation or pending obligation.',
  'Two unrelated old ingress fixture failures reproduced on actual baseline; isolated fixtures now consume existing first requalification before checking permanent second-fault rejection and use original locks. Remote source is byte-identical.',
 ],
 lifecycle_matrix_analysis={'path':str(analysis),'sha256':sha(analysis)},
 validation_limits=[
  'Final 40 consists of 8 finite-history cases, 4 producer in-flight completion cases, and 28 original supplemental measurement admission cases. Producer-only tests do not certify the full handoff.',
  'Finite-history tests isolate session/measurement transport. Separate 67-case real ModeAware callback/MRO evidence covers both ACKs, real near-field main-loop freeze, notification permutations and commit-gap races.',
  'The previously reported candidate wait-to-lock race is preserved in the sealed analysis; candidate final bound loops and independent event-order tests resolve it. Earlier producer 32-pass and preliminary history results were never treated as final acceptance.',
  'All test commands use an unreachable ROS master and inert test transports; no hardware actions, temperature queries or online node changes occurred.',
  'Actual combined regression and deployment checks remain root responsibilities. No physical grasp success or guarantee that other original freshness, geometry, collision, simulation or timeout gates will pass.',
 ],
 evidence_sha256={str(p):sha(p) for p in evidence},
 reproduction={'runner':str(W/'.runtime/gen10_handoff_lifecycle_review_20261012/run_final_review.py'),'command':r['command'],'environment':r['environment']},
 production_modified=False,no_hardware_actions=True,requires_actual_combined_regression=True)
out=S/'verification/gen10_handoff_lifecycle_independent_review.json'
assert not out.exists()
out.write_text(json.dumps(result,indent=2,ensure_ascii=False)+'\n')
print(json.dumps({'path':str(out),'sha256':sha(out),'passed':True,'delivery_sha256':sha(D)},indent=2))
