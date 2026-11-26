"""Mock boundary and endpoint contracts; no physics or task success claims."""
from copy import deepcopy
import json
from types import SimpleNamespace as NS
import pytest
from simulation_validation.closure_phase_adapter import validator,finish_without_lift
from simulation_validation.evidence import reference,write_new
from simulation_validation.test_closure_phase import response


def boundary(tmp_path):
    r=response();req=write_new(tmp_path/'request.json',dict(plan_id='test'))
    r['request_sha256']=req['sha256']
    proof=write_new(tmp_path/'report.json',dict(response=r,request=req))
    r['report']=proof
    owner=NS(phase_qualified=True,binding=r['binding'],assert_sources_current=lambda:None)
    b=NS(closure_phase=True,available=True,evaluator=owner,
        phase_responses={'test':json.dumps(r,sort_keys=True,allow_nan=False)})
    return b,r


def invoke(fn,r,require_lift=False):
    return fn(r,'test',80.,expected_candidate_source='tabletop_geometry',
        expected_candidate_source_lineage=('tabletop_geometry',),require_lift_success=require_lift)


def test_only_current_issued_immutable_phase_reply_is_accepted(tmp_path):
    b,r=boundary(tmp_path);calls=[]
    f=validator(lambda *a,**k:calls.append((a,k)),b)
    assert invoke(f,r).ok and not calls
    for changed in ('plan','issued','qualification','lift','report'):
        bb,rr=deepcopy(b),deepcopy(r)
        if changed=='plan':rr['plan_id']='different'
        elif changed=='issued':bb.phase_responses={}
        elif changed=='qualification':bb.evaluator.phase_qualified=False
        elif changed=='report':rr['report']['sha256']='0'*64
        assert not invoke(validator(lambda *a,**k:None,bb),rr,changed=='lift').ok
    assert not calls


def test_untyped_production_reply_keeps_original_validator(tmp_path):
    b,r=boundary(tmp_path);r['kind']='production';calls=[]
    f=validator(lambda *a,**k:calls.append((a,k)) or 'original',b)
    assert invoke(f,r)=='original' and len(calls)==1
    assert calls[0][1]['require_lift_success'] is False


@pytest.mark.parametrize('reject_at',[0,1,None])
def test_endpoint_keeps_both_checkpoints_and_never_claims_success(tmp_path,reject_at):
    calls=[];states=[]
    def checkpoint(plan,cfg,label):
        calls.append(label);return len(calls)-1!=reject_at
    task=NS(_execution_checkpoint=checkpoint,set_state=lambda *a:states.append(a))
    graph=NS(bus=NS(now_ns=100),closure_endpoint=None)
    plan=NS(plan_id='p',header=NS(stamp=NS(to_nsec=lambda:99)),refinement_status='VALID_3D',
        fused_view_count=2,candidate_source='tabletop_geometry',target_track_id='t',
        serialize=lambda b:b.write(b'constructed plan'))
    assert finish_without_lift(task,plan,{},graph,tmp_path) is False
    if reject_at is not None:
        assert graph.closure_endpoint is None and not states
    else:
        assert calls==['hold after closure','hold result acknowledgement']
        assert states[0][0]==10 and states[0][2] is False
        row=json.loads((tmp_path/'endpoint_request.json').read_bytes())
        assert row['simulation_contact_verification']=='pending_physics_owner'
        assert row['original_production_success'] is False and row['real_tactile_claim'] is False
