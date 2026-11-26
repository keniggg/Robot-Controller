"""Replay complete archived notes and counterfactual proven deficits without ROS I/O."""
import hashlib
import importlib.util
import json
from copy import deepcopy
from pathlib import Path
from types import SimpleNamespace as NS

import pytest
import test_mode_runner

HERE = Path(__file__).resolve().parent
SRC = HERE / 'mode_aware_grasp_runner.py'
spec = importlib.util.spec_from_file_location('candidate_wait_report', SRC)
candidate = importlib.util.module_from_spec(spec)
spec.loader.exec_module(candidate)
CASE = (Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance') /
        'handeye_pair_grasp_20261124T062039.820252Z_eb643972795f48b19e40b03fa7f4e8b4/observation_request_208_audit.json')
original = json.loads(CASE.read_text())
assert hashlib.sha256(CASE.read_bytes()).hexdigest() == '83f9e105a3ea4810ab2170a87a0f6bb9a37097c3cd4cdf80b17899a4e99e8ca4'
LIVE = CASE.parent.parent / 'handeye_downstream_repair_20261124_a01/live_gateway.json'
strict = json.loads(LIVE.read_text())
assert strict['all_verified'] is True and strict['execute'] is False and strict['archived_request'] == 208
assert len(strict['rows']) == 70 and all(row['success'] is False for row in strict['rows'])

def rebuilt():
    """Keep original rows and scheduling order; associate unique candidate angles/range, not positional ZIP."""
    d = deepcopy(original)
    diag = d['observation_failure_diagnostics']
    search = diag['observation_orientation_search']
    cands = diag['observation_candidates']
    def key(row):
        return tuple(row[k] for k in ('search_family','camera_target_distance_m','camera_roll_offset_deg','camera_tilt_offset_deg'))
    by = {key(c): int(c['candidate_index']) for c in cands}
    assert len(by) == len(cands) == 70
    proofs = {r['candidate']: r['diagnostic'] for r in strict['rows']}
    for row in search['variant_results']:
        row.update(failure_code='MOVEIT_UNREACHABLE', reason=proofs[by[key(row)]])
    search.update(search_complete=True,pending_variant_count=0)
    return d

def test_archived_timeout():
    s = candidate.observation_wait_diagnostic(original)
    assert (s['planning_timeouts'],s['model_reach_excluded'],s['checked_rows'],s['producer_search_complete']) == (70,0,70,False)

def test_counterfactual_reach():
    s=candidate.observation_wait_diagnostic(rebuilt())
    assert s['model_reach_excluded']==70 and s['planning_timeouts']==0
    assert s['whole_batch_identified'] is True
    assert s['request_id']==208 and s['snapshot_stamp_ns']==1795501373122031450
    assert 'OBSERVATION_MODEL_REACH_EXCLUDED' in s['sample_original_reason']

@pytest.mark.parametrize('kind',['model','type','distance','mixed_timeout','unchecked'])
def test_unrecognised_or_nonfinal_row(kind):
    d=rebuilt()
    r=d['observation_failure_diagnostics']['observation_orientation_search']['variant_results'][0]
    if kind=='model':r['reason']=r['reason'].replace(strict['robot_description_sha256'],'a'*64)
    if kind=='type':r['failure_code']='MOVEIT_CHECK_ERROR'
    if kind=='distance':
        import re
        r['reason']=re.sub(r'wrist_distance_m=[0-9.]+','wrist_distance_m=0.000000000',r['reason'])
    if kind=='mixed_timeout':r.update(failure_code='OBSERVATION_PLANNING_TIMEOUT',reason='timeout')
    if kind=='unchecked':r['checked']=False
    s=candidate.observation_wait_diagnostic(d)
    assert s['whole_batch_identified'] is False
    assert s['model_reach_excluded']==69 and s['planning_timeouts']==int(kind=='mixed_timeout')

@pytest.mark.parametrize('kind',['other_source','old_selection','digest','freshness'])
def test_actual_audit_callback_fails_closed(kind,monkeypatch,tmp_path):
    d=rebuilt()
    n=candidate.ModeAwareGraspRunner()
    n.selection=deepcopy(d['grasp_mode_selection'])
    n.minimum_stamp_ns=n.selection['stamp_ns']+1
    if kind=='other_source':d['observation_failure_diagnostics']['source']['captured_binding']['request_id']+=1
    if kind=='old_selection':n.selection['generation']+=1
    if kind=='freshness':n.minimum_stamp_ns=d['snapshot_stamp_ns']+1
    fn=tmp_path/'audit.json';fn.write_text(json.dumps(d))
    sha=hashlib.sha256(fn.read_bytes()).hexdigest()
    n.on_gate_audit(NS(data=json.dumps(dict(report_path=str(fn),report_sha256='0'*64 if kind=='digest' else sha))))
    assert n.last_observation_wait is None and not n.terminal_reason and not n.committed_audits

@pytest.mark.parametrize('use_proof',[False,True])
def test_actual_runner_timeout_only_reports(monkeypatch,tmp_path,capsys,use_proof):
    monkeypatch.setattr(test_mode_runner,'module',candidate)
    n,params,calls=test_mode_runner.fake_run(monkeypatch,lambda *args:pytest.fail('no start'))
    n.expected_strategy='observe_return'
    params[candidate.SELECTION_PARAM]=deepcopy(original['grasp_mode_selection'])
    d=rebuilt() if use_proof else deepcopy(original)
    f=tmp_path/'audit.json';f.write_text(json.dumps(d))
    ref=NS(data=json.dumps(dict(report_path=str(f),report_sha256=hashlib.sha256(f.read_bytes()).hexdigest())))
    def wait(timeout):
        assert timeout==300.
        monkeypatch.setattr(candidate.rospy.Time,'now',staticmethod(lambda: candidate.rospy.Time(
            original['snapshot_stamp_ns']//10**9+2, original['snapshot_stamp_ns']%10**9)))
        n.on_gate_audit(ref)
        first=capsys.readouterr().out
        assert ('OBSERVATION_SEARCH_PROGRESS' in first) is use_proof
        if use_proof: assert 'request_id=208' in first and 'excluded=70/70' in first
        n.on_gate_audit(ref)
        assert 'OBSERVATION_SEARCH_PROGRESS' not in capsys.readouterr().out
        assert not n.terminal_reason and n.preview is None and not n.execution_inflight
        return None
    n.wait_for_preview=wait
    assert n.run()==3 and calls==[('inference',True),('inference',False)]
    output=capsys.readouterr().out
    assert 'PREVIEW_WAIT_EXPIRED last_verified_observation_search=' in output
    assert ('"model_reach_excluded":70' if use_proof else '"planning_timeouts":70') in output

@pytest.mark.parametrize('fault', ['duplicate_row','wrong_pose','duplicate_candidate','stale_goal','pending_count','unfinished'])
def test_progress_requires_complete_unique_matching_goals(fault):
    d=rebuilt()
    x=d['observation_failure_diagnostics']
    search=x['observation_orientation_search']
    rows=search['variant_results']
    c=x['observation_candidates']
    if fault=='duplicate_row':rows[0]=deepcopy(rows[1])
    if fault=='wrong_pose':c[0]['base_from_tool'][0][3]+=.05
    if fault=='duplicate_candidate':c[0]['candidate_index']=c[1]['candidate_index']
    if fault=='stale_goal':c[0]['source_stamp_ns']-=1
    if fault=='pending_count':search['pending_variant_count']=1
    if fault=='unfinished':search['search_complete']=False
    assert candidate.observation_wait_diagnostic(d)['whole_batch_identified'] is False

def test_pending_progress_is_once_per_attempt_across_new_requests(monkeypatch,tmp_path,capsys):
    d=rebuilt()
    n=candidate.ModeAwareGraspRunner()
    n.selection=deepcopy(d['grasp_mode_selection'])
    n.minimum_stamp_ns=n.selection['stamp_ns']+1
    def emit(report):
        f=tmp_path/'latest.json';f.write_text(json.dumps(report))
        n.on_gate_audit(NS(data=json.dumps(dict(report_path=str(f),report_sha256=hashlib.sha256(f.read_bytes()).hexdigest()))))
        return capsys.readouterr().out
    n.plan_validity_sec=240.
    monkeypatch.setattr(candidate.rospy.Time,'now',staticmethod(lambda: candidate.rospy.Time(
        d['snapshot_stamp_ns']//10**9+2,d['snapshot_stamp_ns']%10**9)))
    assert 'OBSERVATION_SEARCH_PROGRESS' in emit(d)
    newer=deepcopy(d)
    newer['request_id']+=1; newer['snapshot_stamp_ns']+=1000
    diag=newer['observation_failure_diagnostics'];newer['observe_return']['origin_snapshot_stamp_ns']+=1000
    for b in (diag['source']['expected_binding'],diag['source']['captured_binding'],diag['joint_space_fk_search']['audit']['binding']):
        b.update(request_id=newer['request_id'],snapshot_stamp_ns=newer['snapshot_stamp_ns'])
    for c in diag['observation_candidates']:c['source_stamp_ns']=newer['snapshot_stamp_ns']
    assert 'OBSERVATION_SEARCH_PROGRESS' not in emit(newer)
    assert n.last_observation_wait['request_id']==209 and not n.terminal_reason
    assert 'OBSERVATION_SEARCH_PROGRESS' not in emit(d)
    assert n.last_observation_wait['request_id']==209

@pytest.mark.parametrize('delay',[-.01,240.01])
def test_future_or_expired_diagnostic_retained_without_progress(monkeypatch,tmp_path,capsys,delay):
    d=rebuilt(); n=candidate.ModeAwareGraspRunner()
    n.selection=deepcopy(d['grasp_mode_selection'])
    n.minimum_stamp_ns=n.selection['stamp_ns']+1
    n.plan_validity_sec=240.
    now=d['snapshot_stamp_ns']+round(delay*1e9)
    monkeypatch.setattr(candidate.rospy.Time,'now',staticmethod(lambda:candidate.rospy.Time(now//10**9,now%10**9)))
    f=tmp_path/'latest.json';f.write_text(json.dumps(d))
    n.on_gate_audit(NS(data=json.dumps(dict(report_path=str(f),report_sha256=hashlib.sha256(f.read_bytes()).hexdigest()))))
    assert n.last_observation_wait['fresh_at_receipt'] is False
    assert 'OBSERVATION_SEARCH_PROGRESS' not in capsys.readouterr().out
    assert not n.terminal_reason and not n.reported_full_observation_exclusion
