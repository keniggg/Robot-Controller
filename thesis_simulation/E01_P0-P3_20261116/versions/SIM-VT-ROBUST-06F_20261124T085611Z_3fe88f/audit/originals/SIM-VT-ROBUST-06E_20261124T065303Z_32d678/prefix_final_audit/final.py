"""Rebuild 247 independent proof indexes for the selected 06E terminal candidate."""
from pathlib import Path
from collections import defaultdict
import sys
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'controller_integration'))
from source06e import *
from boundary_criteria import Bounds
from stage_contract import hold_finished
def summary(a):
    return dict(cases=len(a),at_freeze_in=sum(x['at_freeze_in'] for x in a),finite_hold=sum(x['finite_hold'] for x in a),
       complete=sum(x['complete'] for x in a),at_original_hold_end=sum(x['at_original_hold_end_in'] for x in a),in_original_hold=sum(x['original_hold_all_in'] for x in a),
       latest_entry_s=max((x['entry_s'] for x in a if x['entry_s'] is not None),default=None),
       latest_kinematic_settled_s=max((x['all_settled_s'] for x in a if x['all_settled_s'] is not None),default=None),
       latest_terminal_hold_end_s=max((x['terminal_hold_end_s'] for x in a if x['terminal_hold_end_s'] is not None),default=None))
def main():
    pm=ROOT/'terminal_candidates/terminal_selection.json';sel=read(pm)
    bits=ROOT/sel.get('membership_relative_path','terminal_candidates/selected_membership.npz')
    assert bits.resolve().parent==(ROOT/'terminal_candidates').resolve() and digest(bits)==sel['membership_sha256']
    inclusion=ROOT/'nonlinear_invariance/native_inclusion.json';native_receipt=read(inclusion)
    cand=sel.get('selected_candidate',sel.get('selected'))
    assert digest(inclusion)=='1f34893245f0bab0f3ac17514cfc6e1bb6edbee6f7a195c54777b540b0fa0aa2'
    assert cand and type(sel['full_native_invariance_proved']) is bool and cand==native_receipt['selected_candidate']
    assert sel['terminal_set_hash']==native_receipt['terminal_set_hash'] and sel['full_native_invariance_proved'] is native_receipt['full_native_invariance_proved']
    assert native_receipt['model_hash']==sel['model_and_source_ids']['model_hash'] and native_receipt['permitted_native_steps']==0
    assert native_receipt['status']=='BLOCKED' and native_receipt['selected_unresolved_full_dimension_cells']==1
    for path,h in native_receipt['evidence'].items():assert digest(ROOT/path)==h
    # Only formally complete candidates can reach the all-set gate; a separate proof review is required if the upstream claim changes.
    invariant=sel['full_native_invariance_proved']
    if invariant:raise ValueError('positive terminal claim requires direct independent check of the exact whole-set certificate')
    with np.load(bits) as z:members=z['contained'].copy()
    assert members.shape==(247,448) and members.dtype==np.bool_
    f=source(D,'settling_criteria/policy.json');policy=read(f)
    sol=read(source(C,'geometry_binding/binding.json'));normal,refs,x,box,_=graph()
    bounds=Bounds(x,box,policy);dom=read(source(C,'geometry_binding/local_safe_domain.json'))
    assert (bounds.lo>=dom['lower']).all() and (bounds.hi<=dom['upper']).all() and sol['unresolved']==0 and sol['interval_pairs']==85
    dt=policy['dt_ns']*1e-9;nh=policy['additional_hold_ns']//policy['dt_ns']
    owner=rows(ROOT/'prefix_final_audit/owner_events.csv');assert len(owner)==986
    shape=ROOT/'terminal_candidates/selected_shape_definition.json';assert digest(shape)==sel['terminal_set_hash']
    matrices=ROOT/'terminal_candidates/shapes.npz';assert digest(matrices)==sel['shapes_sha256']
    for path,h in sel['source_graphs'].items():assert digest(Path(path))==h
    for path,h in sel['source_sha256'].items():assert digest(ROOT/path)==h
    certfiles=[pm,bits,inclusion,shape,matrices,ROOT/'prefix_final_audit/owner_receipt.json',ROOT/'prefix_final_audit/owner_events.csv',f,
       source(C,'geometry_binding/binding.json'),source(C,'interval_transition/finite_states.npz'),source(C,'interval_transition/finite_enclosures.npz'),
       source(C,'interval_transition/inflight_extra.npz'),source(D,'nonlinear_invariance/extended_graph.npz')]
    sources={str(v.relative_to(VERS)):digest(v) for v in certfiles}
    per=[];cache={}
    for r in owner:
        br=int(r['branch_index']);k=int(r['prefix']);j=int(r['last_reference_row']);off=int(r['freeze_offset'])
        assert j==k+int(r['pending_reference']) and r['latched']==r['fenced']=='True'
        if (j,off) not in cache:
            ma=bounds.dwell(j,off,True);mf=bounds.dwell(j,off,False);h0=max(ma,mf)+1;h1=h0+nh
            kin=bounds.hold(j,h0,h1)
            assert r['result']=='PASS' and kin and hold_finished(int(r['owner_end_hold_boundary']),h0,nh,True,r['latched']=='True',bool(kin))
            entry=np.flatnonzero(members[j,off:]);first=int(off+entry[0]) if entry.size else None
            orig=bool(members[j,h0:h1+1].all());late=None
            for a in range(h0,members.shape[1]-nh):
                b=a+nh
                if members[j,a:b+1].all() and bounds.hold(j,a,b):
                    # The original owner anchors maximum drift at its pre-HOLD ALL_SETTLED sample.
                    prev=h0-1; cap=policy['maximum_drift_by_axis']
                    drift=np.maximum(abs(bounds.lo[j,prev:b+1]-bounds.hi[j,prev]),abs(bounds.hi[j,prev:b+1]-bounds.lo[j,prev]))
                    if (np.nextafter(drift,np.inf).max(axis=0)<=cap).all() and bounds.quiet_arm[j,h0:b].all() and bounds.quiet_finger[j,h0:b].all():
                        late=(a,b);break
            span=bounds.span(j,h0,h1);interval=slice(off,h1)
            cache[(j,off)]=dict(arm=ma,finger=mf,hs=h0,he=h1,first=first,late=late,orig=orig,
                axis_speed=bounds.speed[j,interval].max(axis=0).tolist(),axis_drift=span.tolist(),
                terminal_drift=bounds.span(j,*late).tolist() if late else None,
                peak_arm=float(bounds.speed[j,interval,:6].max()),peak_finger=float(bounds.speed[j,interval,6:].max()),
                common=float(bounds.common[j,interval].max()),diff=float(bounds.differential[j,interval].max()),
                residual=float(bounds.residual[j,off:h1+1].max()),arm_drift=float(span[:6].max()),finger_drift=float(span[6:].max()))
        z=cache[j,off]
        assert (z['arm'],z['finger'],z['hs'],z['he'])==tuple(int(r[key]) for key in ['arm_dwell_boundary','finger_dwell_boundary','hold_start_boundary','owner_end_hold_boundary'])
        sec=lambda n:None if n is None else (n-off)*dt
        end=None if z['late'] is None else z['late'][1]
        per.append(dict(prefix=k,branch=br,pending_reference=int(r['pending_reference']),last_reference_row=j,freeze_offset=off,
          at_freeze_in=bool(members[j,off]),entry_s=sec(z['first']),arm_dwell_s=sec(z['arm']),finger_dwell_s=sec(z['finger']),
          native_early_all_settled_s=sec(z['hs']-1),hold_start_s=sec(z['hs']),all_settled_s=sec(z['he']),
          native_hold_end_s=sec(z['he']),terminal_hold_start_s=sec(end-nh) if end is not None else None,terminal_hold_end_s=sec(end),
          terminal_hold_within_247_edges=(end<=247) if end is not None else False,
          peak_arm_rad_s=z['peak_arm'],peak_finger_m_s=z['peak_finger'],peak_common_m_s=z['common'],peak_differential_m_s=z['diff'],
          peak_8axis_speed_arm_rad_s_fingers_m_s=json.dumps(z['axis_speed']),original_hold_8axis_drift_arm_rad_fingers_m=json.dumps(z['axis_drift']),
          terminal_hold_8axis_drift_arm_rad_fingers_m=json.dumps(z['terminal_drift']),residual_upper_m=z['residual'],max_hold_arm_drift_rad=z['arm_drift'],max_hold_finger_drift_m=z['finger_drift'],
          minimum_static_domain_clearance_lower_m=sol['continuous_lower_m'],at_original_hold_end_in=bool(members[j,z['he']]),
          original_hold_all_in=z['orig'],finite_hold=end is not None,complete=end is not None and invariant,
          failed_gate=('terminal_whole_set_unproven' if end is not None else 'terminal_finite_window_unproven'),
          source_event_sha256=r['event_row_sha256'],mujoco_steps=0,actual_wall_stop_upper_s=None))
    assert len(per)==len({(r['branch'],r['freeze_offset']) for r in per})==986
    csvtable('prefix_final_audit/986_subcases.csv',per)
    branches=[]
    for i in range(493):
        sub=[r for r in per if r['branch']==i];s=summary(sub)
        assert [r['freeze_offset'] for r in sub]==[0,1]
        branches.append(dict(branch=i,prefix=sub[0]['prefix'],pending_reference=sub[0]['pending_reference'],last_reference_row=sub[0]['last_reference_row'],
          at_freeze_in=all(r['at_freeze_in'] for r in sub),entry_s=s['latest_entry_s'],
          arm_dwell_s=max(r['arm_dwell_s'] for r in sub),finger_dwell_s=max(r['finger_dwell_s'] for r in sub),
          hold_start_s=max(r['hold_start_s'] for r in sub),all_settled_s=s['latest_kinematic_settled_s'],terminal_hold_end_s=s['latest_terminal_hold_end_s'],
          at_original_hold_end_in=s['at_original_hold_end']==2,original_hold_all_in=s['in_original_hold']==2,finite_hold=s['finite_hold']==2,complete=s['complete']==2))
    csvtable('prefix_final_audit/493_branches.csv',branches)
    prefix=[];certroot=ROOT/'prefix_final_audit/certificates';certroot.mkdir()
    for k in range(247):
        sub=[r for r in per if r['prefix']==k];b=[r for r in branches if r['prefix']==k];sm=summary(sub)
        rel='prefix_final_audit/certificates/prefix_%03d.json'%k
        stamp(rel,dict(prefix=k,terminal_candidate=cand,frozen_sources=sources,timing_rows=sub,summary=sm,
            scope='All possible independent orderings for this STOP prefix: candidate-compliant finite HOLD and whole-set closure scored separately.'))
        prefix.append(dict(prefix=k,branches=len(b),subcases=len(sub),at_freeze_in=all(r['at_freeze_in'] for r in sub),
            entry_s=sm['latest_entry_s'],all_settled_s=sm['latest_kinematic_settled_s'],terminal_hold_end_s=sm['latest_terminal_hold_end_s'],
            at_original_hold_end_in=sm['at_original_hold_end']==len(sub),original_hold_all_in=sm['in_original_hold']==len(sub),finite_hold=sm['finite_hold']==len(sub),complete=sm['complete']==len(sub),
            certificate=rel,sha256=digest(ROOT/rel)))
    csvtable('prefix_final_audit/247_prefixes.csv',prefix)
    stamp('prefix_final_audit/final_coverage.json',dict(terminal_candidate=cand,terminal_selection_receipt_sha256=digest(pm),terminal_set_sha256=digest(shape),
       underlying_shape_sha256=digest(matrices),members_sha256=digest(bits),membership_relative_path=str(bits.relative_to(ROOT)),native_inclusion_sha256=digest(inclusion),source_hashes=sources,
       final_reference_rows_at_freeze_inside=int(members[:,0].sum()),previous_06D_rows_numerator_not_used=True,
       latest_entry_from_final_row_s=dt*int(members.argmax(axis=1).max()) if members.any(axis=1).all() else None,
       membership_all_set_invariance=invariant,subcases=summary(per),branches=summary(branches),prefixes=summary(prefix),
       actual_physical_sources=0,claimed_independent_trials=0,measured_wall_latency=None,
       scoped_reason='positive results concern the mathematical source graph, no physical integration or real-world wall deadline',
       independent_prefix_indexes=247,permitted_native_steps=0))
    print(cand,summary(prefix),summary(branches),summary(per))
if __name__=='__main__':main()
