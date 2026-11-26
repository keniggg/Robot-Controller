"""Bind evidenced terminal membership to HOLD windows and aggregate all legal STOP orderings."""
import sys
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT/'settling_criteria'),str(ROOT/'supervisor_integration')]
from common import *
from finite_hold import terminal_window
from terminal_gate import SourceBoundTerminal

def main():
    chosen=read(ROOT/'terminal_sets/terminal_set_certificate.json')
    p=read(ROOT/'settling_criteria/policy.json');dt=p['dt_ns']*1e-9
    data_file=ROOT/'terminal_sets/selected_membership.npz'
    selection=read(ROOT/'prefix_coverage/terminal_binding_fields.json')
    assert sha(ROOT/'terminal_sets/terminal_set_certificate.json')==selection['certificate']
    assert sha(data_file)==selection['membership']
    with np.load(data_file) as m: members=m['all_contained']
    extended=read(ROOT/'nonlinear_invariance/extended_graph.json')
    ex_path=ROOT/'nonlinear_invariance/extended_graph.npz'
    assert sha(ex_path)==extended['archive']
    with np.load(sealed(C,'interval_transition/finite_states.npz')) as d,np.load(sealed(C,'interval_transition/finite_enclosures.npz')) as e,np.load(sealed(C,'interval_transition/inflight_extra.npz')) as z,np.load(ex_path) as a:
        assert np.array_equal(z['destination'],a['states'][:,0,:])
        x=np.concatenate([d['frozen'],a['states']],axis=1)
        ee=np.concatenate([e['frozen'],z['enclosures'][:,None],a['enclosures']],axis=1)
    assert x.shape==(247,448,24) and ee.shape==(247,447,8,4) and members.shape==x.shape[:2]
    qlo=np.concatenate([x[:,0:1,:8],ee[...,0]],axis=1)
    qhi=np.concatenate([x[:,0:1,:8],ee[...,1]],axis=1)
    vlo=ee[...,2];vhi=ee[...,3]
    up=lambda a:np.nextafter(a,np.inf)
    dn=lambda a:np.nextafter(a,-np.inf)
    # Physical solver qvel and finite differences must both be under the threshold at each entire step.
    dlo=np.minimum(vlo,dn(dn(qlo[:,1:]-qhi[:,:-1])*500))
    dhi=np.maximum(vhi,up(up(qhi[:,1:]-qlo[:,:-1])*500))
    speed=np.maximum(abs(dlo),abs(dhi))
    common=np.maximum(abs(dn(dn(dlo[...,6]+dlo[...,7])*.5)),abs(up(up(dhi[...,6]+dhi[...,7])*.5)))
    opening=np.maximum(abs(dn(dlo[...,7]-dhi[...,6])),abs(up(dhi[...,7]-dlo[...,6])))
    residual=np.maximum(abs(dn(qlo[...,6]+qlo[...,7])),abs(up(qhi[...,6]+qhi[...,7])))
    g=read(sealed(C,'geometry_binding/local_safe_domain.json'))
    assert np.all(qlo>=g['lower']) and np.all(qhi<=g['upper'])
    assert np.all(x[..., :8]>=qlo) and np.all(x[...,:8]<=qhi)
    assert np.all(x[:,1:,8:16]>=vlo) and np.all(x[:,1:,8:16]<=vhi)
    identities=read(ROOT/'prefix_coverage/owner_replay.json')['bindings']
    identities=dict(identities,terminal_certificate_hash=selection['certificate'],terminal_membership_hash=selection['membership'])
    # No claim about an unbound polynomial: a positive invariance flag requires an exact, explicit affirmative document.
    invariant=selection['invariant']
    assert type(invariant)==bool
    gate=SourceBoundTerminal(selection['certificate'],selection['membership'],identities,invariant,members)
    native=[json.loads(s) for s in (ROOT/'prefix_coverage/raw_subcases.jsonl').read_bytes().splitlines()]
    caps=p['maximum_drift_by_axis']
    within_speed=np.all(speed<=p['arm_speed_rad_s']+p['finger_speed_m_s'],axis=2)&(common<=p['common_speed_m_s'])&(up(opening*.5)<=p['differential_speed_m_s'])&(opening<=p['relative_slider_speed_m_s'])
    details=[]
    for rec in native:
        j=rec['last_reference_row'];off=rec['freeze_native_offset'];a=rec['hold_start_boundary'];b=rec['diagnostic_end_boundary'];dur=p['additional_hold_ns']//p['dt_ns']
        interval=terminal_window(members[j],a,off,dur,x[j,:,:8],np.array(caps))
        anchored=None if interval is None else interval[:2]
        good_end=bool(members[j,b]);good_hold=bool(members[j,a:b+1].all())
        both=None;span=None
        if anchored is not None:
            t,u=anchored
            # Validate every intervening step since freeze, including the latency to first entry and any subsequent HOLD.
            same=within_speed[j,off:u].all() and (residual[j,off:u+1]<=p['coupling_residual_m']).all()
            span=up(qhi[j,t:u+1].max(axis=0)-qlo[j,t:u+1].min(axis=0))
            original_drift=up(np.maximum(abs(dn(qlo[j,a:u+1]-qhi[j,a-1])),abs(up(qhi[j,a:u+1]-qlo[j,a-1])))).max(axis=0)
            same=bool(same and (span<=caps).all() and (original_drift<=caps).all())
            if same:both=(t,u)
        if both is not None:
            # Recheck membership, identity, freshness, complete graph state (including warmstart) at each paired HOLD boundary.
            # Shared original+extension arrays are the authoritative offline feedback source.
            for h in range(both[0],both[1]+1):
                event=gate.verify_frame(j,h,x[j,h],x[j,h],identities,j+h,j+h,identities['continuous_certificate_hash'])
                assert event['status']=='IN'
        final=SourceBoundTerminal(selection['certificate'],selection['membership'],identities,invariant,members[j:j+1])
        full=final.finish(rec['conditional_result']=='PASS',both is not None,rec['latched_through_last_boundary'],rec['stale_ticket_rejected'])
        entered=np.where(members[j,off:])[0]
        details.append(dict(branch_index=rec['branch_index'],request_after_row=rec['request_after_row'],inflight_reference=rec['inflight_reference'],
            last_reference_row=j,freeze_native_offset=off,stop_accept_source_boundary=j+off,
            stop_request_order='before original owner accept',stop_accept_order='before eight-reference freeze',stop_wall_provenance='test clock',
            entry_s=None if entered.size==0 else float(entered[0]*dt),arm_dwell_s=(rec['arm_dwell_boundary']-off)*dt,
            finger_dwell_s=(rec['finger_dwell_boundary']-off)*dt,
            native_owner_prehold_all_settled_s=(rec['native_owner_all_settled_boundary']-off)*dt,
            hold_start_s=(a-off)*dt,hold_end_s=(b-off)*dt,diagnostic_all_settled_s=(b-off)*dt,
            diagnostic_pass=rec['conditional_result']=='PASS',original_hold_start_in_candidate=bool(members[j,a]),
            original_hold_end_in_candidate=good_end,original_hold_wholly_in_candidate=good_hold,
            terminal_hold_start_s=None if both is None else (both[0]-off)*dt,terminal_hold_end_s=None if both is None else (both[1]-off)*dt,
            terminal_hold_pass=both is not None,terminal_hold_uses_extension=False if both is None else both[1]>247,
            full_stop_hold_pass=full['complete'], min_clearance_certified_m=rec['geometry_certificate_lower_m'],
            max_arm_drift_rad=max(rec['drift_at_diagnostic_completion'][:6]),max_finger_drift_m=max(rec['drift_at_diagnostic_completion'][6:]),
            terminal_hold_arm_span_upper_rad=None if span is None else float(max(span[:6])),terminal_hold_finger_span_upper_m=None if span is None else float(max(span[6:])),
            logical_stop_wall_upper_s=None,blocking_reason=full['reason']))
    table('prefix_coverage/timing_subcases.csv',details)
    bres=[]
    for i in range(493):
        pair=details[2*i:2*i+2]
        rec=dict(pair[0]);assert [r['freeze_native_offset'] for r in pair]==[0,1]
        for key in ['freeze_native_offset','stop_accept_source_boundary']:rec.pop(key)
        for key in rec:
            if type(rec[key]) is bool:
                rec[key]=(any if key=='terminal_hold_uses_extension' else all)(r[key] for r in pair)
            elif key.endswith(('_s','_rad','_m')) and key!='min_clearance_certified_m':
                rec[key]=None if any(r[key] is None for r in pair) else max(r[key] for r in pair)
        rec['full_stop_hold_pass']=all(r['full_stop_hold_pass'] for r in pair)
        rec['blocking_reason']=';'.join(sorted({r['blocking_reason'] for r in pair if r['blocking_reason']})) or None
        bres.append(rec)
    table('prefix_coverage/493_branches.csv',bres)
    pres=[]
    for k in range(247):
        subset=[r for r in bres if r['request_after_row']==k]
        pres.append(dict(prefix=k,branch_count=len(subset),diagnostic_pass=all(r['diagnostic_pass'] for r in subset),
            full_stop_hold_pass=all(r['full_stop_hold_pass'] for r in subset), latest_diagnostic_all_settled_s=max(r['diagnostic_all_settled_s'] for r in subset),
            all_original_holds_end_in_candidate=all(r['original_hold_end_in_candidate'] for r in subset),
            all_original_holds_wholly_in_candidate=all(r['original_hold_wholly_in_candidate'] for r in subset),
            all_terminal_holds_finite=all(r['terminal_hold_pass'] for r in subset),
            latest_terminal_hold_end_s=None if any(r['terminal_hold_end_s'] is None for r in subset) else max(r['terminal_hold_end_s'] for r in subset),
            blocking_reason=';'.join(sorted({r['blocking_reason'] for r in subset if r['blocking_reason']})) or None))
    table('prefix_coverage/247_prefixes.csv',pres)
    totals=dict(branches=len(bres),prefixes=len(pres),kinematic_subcases=len(details),frozen_candidate=selection,
        source_clock='mathematical exact frozen binary64 states; sim times relative to freeze; branch columns are worst among offsets, conservative finite clearance is shared certificate not measured minimum',
        diagnostic_pass_branches=sum(r['diagnostic_pass'] for r in bres),diagnostic_pass_prefixes=sum(r['diagnostic_pass'] for r in pres),
        original_hold_end_in_candidate_branches=sum(r['original_hold_end_in_candidate'] for r in bres),
        original_entire_hold_in_candidate_branches=sum(r['original_hold_wholly_in_candidate'] for r in bres),
        finite_terminal_holds_branches=sum(r['terminal_hold_pass'] for r in bres),finite_terminal_holds_prefixes=sum(r['all_terminal_holds_finite'] for r in pres),
        branches_requiring_extension=sum(r['terminal_hold_uses_extension'] for r in bres),
        full_stop_hold_branches=sum(r['full_stop_hold_pass'] for r in bres),full_stop_hold_prefixes=sum(r['full_stop_hold_pass'] for r in pres),
        latest_diagnostic_s=max(r['diagnostic_all_settled_s'] for r in bres),
        latest_terminal_hold_end_if_present_s=max((r['terminal_hold_end_s'] for r in bres if r['terminal_hold_end_s'] is not None),default=None),
        latest_finite_entry_if_present_s=max((r['entry_s'] for r in bres if r['entry_s'] is not None),default=None),
        qualified_physical_trials=0,wall_worst_s=None,native_integrations=0,
        actual_dynamic_stop_observed=False, included_feedback=('state graph; after old first HOLD completion the original lock remains latched; '
        'for an extra candidate-aligned HOLD interval directly verify all subsequent speed, freshness by source-step in the synchronous graph, original anchor drift and terminal-window span.'
        ' An extended interval is a finite offline proof and does not create a second owner action.'))
    dump('prefix_coverage/coverage.json',totals)
    print(totals)
if __name__=='__main__':main()
