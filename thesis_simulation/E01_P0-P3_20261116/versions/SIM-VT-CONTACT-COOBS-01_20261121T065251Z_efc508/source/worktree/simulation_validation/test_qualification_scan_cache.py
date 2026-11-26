"""Constructed qualification fixtures test caching, never physical success."""
import json
import pytest
from simulation_validation.evidence import reference
from simulation_validation import a_twin_evaluator as module


def test_exact_trace_cache_rehashes_bytes_and_rechecks_results_and_original_gate(tmp_path,monkeypatch):
    owner=module.ADynamicTwinEvaluator.__new__(module.ADynamicTwinEvaluator)
    owner.binding={};owner._verified_trace_sequences={}
    owner.assert_sources_current=lambda:None
    gates=[];owner.original_gate=lambda response,request:gates.append((response,request)) or {}
    monkeypatch.setattr(module,'accepted_qualification',lambda proof:proof)
    monkeypatch.setattr(module,'qualification_checks',lambda reports:{'qualified':True})
    proof=dict(kind='a_dynamic_twin_qualification',qualified=True,binding={},hardware_qualified=False,cases=[])
    traces=[];reports=[]
    for index,role in enumerate(('positive','repeat','collision_negative')):
        trace=tmp_path/('%d.jsonl'%index)
        trace.write_text(json.dumps(dict(step=1,simulation_time_sec=.002))+'\n')
        request=tmp_path/('%d.request'%index);request.write_text('{}')
        final=tmp_path/('%d.bin'%index);final.write_bytes(b'constructed final state')
        report=dict(binding={},request=reference(request),trace=reference(trace),
            final_state=reference(final),final_state_sha256=reference(final)['sha256'],
            prediction_mj_step_calls=1,simulation_time_sec=.002,response={},original_gate={})
        path=tmp_path/('%d.result'%index);path.write_text(json.dumps(report))
        proof['cases'].append(dict(role=role,result=reference(path),return_wall_sec=.1))
        traces.append(trace);reports.append((path,report))
    assert owner._validate_qualification(proof)
    assert len(owner._verified_trace_sequences)==3 and len(gates)==3
    assert owner._validate_qualification(proof) and len(gates)==6
    # Cached sequence summary must never conceal a different report count.
    path,report=reports[0];report['prediction_mj_step_calls']=2
    path.write_text(json.dumps(report));proof['cases'][0]['result']=reference(path)
    assert not owner._validate_qualification(proof)
    # Nor may a same-path byte mutation inherit the previously verified SHA.
    traces[0].write_text('changed trace')
    with pytest.raises(ValueError):owner._validate_qualification(proof)
