"""Seal the independent offline GEN10 review against its immutable delivery."""
from pathlib import Path
import hashlib
import json

W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
S=Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_frozen_no_skin_20261012T021050Z')
stage=W/'.runtime/gen10_supplement_handoff_authority_20261012'
manifest=stage/'delivery_manifest.json'
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
m=json.loads(manifest.read_text())
candidate=S/'verification/gen10_handoff_independent_candidate_r3/result.json'
baseline=S/'verification/gen10_handoff_independent_baseline_r2/result.json'
c=json.loads(candidate.read_text());b=json.loads(baseline.read_text())
assert c['counts']==dict(tests=67,failures=0,errors=0,skipped=0) and c['passed']
assert b['counts']==dict(tests=12,failures=12,errors=0,skipped=0) and not b['passed']
expected={
'src/alicia_grasp_modes/src/alicia_grasp_modes/station_compute_wait_task.py':'0f8c3bce82dd40349b429baad26988ec3a029ae5c91023b67ed6999d4e5da272',
'src/alicia_flexible_grasp_supervisor/scripts/grasp_task_node.py':'c5d14e98abcb6498f901f54e87e21df9a86c6ef40731fce40442cae618cc5f8f',
'src/alicia_grasp_modes/tests/test_gen10_handoff_authority_independent.py':'9bb0f7729592577ddb5830c56b383647352bd72cdbe7c3443aa29c159e882942'}
for rel,digest in expected.items():assert sha(stage/rel)==digest,(rel,sha(stage/rel))
rows=m['files']
for rel,digest in expected.items():
    row=next(r for r in rows if r['path']==rel)
    assert row['candidate_sha256']==digest,row
verified=[]
for row in rows:
    assert sha(stage/row['path'])==row['candidate_sha256'],row['path']
    verified.append(dict(path=row['path'],candidate_sha256=row['candidate_sha256']))
receipt=dict(
    passed=True, reviewer='/root/startup_preheat_review',
    scope='independent actual ModeAware MRO authority/callback/threading and real near-field rebind orchestration review',
    delivery_manifest=str(manifest),delivery_sha256=sha(manifest),
    files=verified,reviewed_production_paths=list(expected)[:2],
    test_scope=['src/alicia_grasp_modes/tests/test_gen10_handoff_authority_independent.py'],
    candidate_result=dict(path=str(candidate),sha256=sha(candidate),**c),
    baseline_counterexample=dict(path=str(baseline),sha256=sha(baseline),**b),
    verified_behaviors=[
        'Old registered metric authority is disarmed before asynchronous publish; only exact typed historical identity is quarantined.',
        'All 6 geometry/object/status orders during ACK and after ACK preserve old metadata rebind without restoring geometry.',
        '24 successor-source geometry/object/status/plain-preview orders validate the original same-owner recovery chain; rich invalid execution plans still revoke.',
        'Real false-object callback before action and in wait-return/plan-lock gap blocks until exact same-source status; no callback/action lock is held while waiting; action executes once.',
        'ROS deadline equality, monotonic equality, real stop and epoch callbacks, manual owner, target loss and selection change reject without action.',
        'Original measurement begin/publish/ACK callbacks/prepare require both exact participants; rejected or missing ACK never establishes source cutoff.',
        'Closed history permits later observation/contact phases, while their late old false-object pairing remains bounded and atomic.',
        'Real _maybe_rebind_near_field_grasp6d_plan runs before-hook, atomic bound rebind, freeze and after-hook notice once; post-hook real stop/geometry/manual/epoch cannot revive authority.',
        'Current contact phase deadline equality terminates an unresolved old status wait before the later shared session deadline; no base freeze or notice.',
        'Nested/direct freeze independently rejects existing revocation, unpaired messages and control epoch mismatch before base resets authority.'
    ],
    static_notes=[
        'Base near-field selection now uses the existing bound action guard and repeats its original phase/time predicate inside the metadata callback.',
        'No solver/collision/geometry budget or physical permission gate was relaxed; stop and invalid rich-plan handlers remain intact.',
        'Retired passive history without outstanding pairs adds no new later-phase deadline; original subsequent action checks still execute.',
        'InitialPreflightAttempt generic submissions log also labels metadata rebind calls; these labels alone are not evidence of physical motion.'
    ],
    limitations=[
        'Offline controlled scheduling and fixtures only; no new ROS transport, action, real grasp, sensor or temperature access.',
        'The fixture stubs previously admitted visual drift input, preview-copy and upstream registered-contact audit lookup; it does not prove fresh perception, path feasibility or physical contact.',
        'Contact geometry uses explicit synthetic bilateral evidence from the existing sequence fixture; complete original bound-plan integrity/contact validation executes.',
        'Measurement participants use inert publishers with real wire ACK builders and task callbacks, not live producers.',
        'Other delivery tests and full actual-tree integration are covered by owner/root receipts, not claimed as independent 67-test execution.'
    ],
    artifacts={name:dict(path=str(p),sha256=sha(p)) for name,p in {
        'candidate_xml':candidate.parent/'pytest.xml','candidate_log':candidate.parent/'pytest.log',
        'candidate_imports':candidate.parent/'imports.json','baseline_xml':baseline.parent/'pytest.xml',
        'baseline_log':baseline.parent/'pytest.log','baseline_imports':baseline.parent/'imports.json',
        'root_cause':S/'gen10_analysis/authority_revocation_independent/result.json'}.items()})
nested=S/'verification/gen10_handoff_lifecycle_final/result.json'
n=json.loads(nested.read_text())
assert n['passed'] is True and n['delivery_sha256']==sha(manifest), n
receipt['test_scope']=list(dict.fromkeys(receipt['test_scope']+n['test_scope']))
receipt['additional_independent_review']=dict(path=str(nested),sha256=sha(nested),
    passed=True,delivery_sha256=n['delivery_sha256'],scope='producer late-worker and multiple retired handoff lifecycle; independently executed by compute_guard_review')
out=S/'verification/gen10_handoff_authority_independent_review.json'
out.write_text(json.dumps(receipt,indent=2,ensure_ascii=False)+'\n')
print(json.dumps(dict(path=str(out),sha256=sha(out),delivery_sha256=receipt['delivery_sha256'],passed=True,tests=67)))
