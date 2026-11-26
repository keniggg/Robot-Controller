"""Re-evaluate only changed terminal memberships on the sealed finite graph."""
import sys
from pathlib import Path
from collections import defaultdict
from fractions import Fraction as F
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'audit'))
from common import *

def main():
    e=PARENTS['E']; d=PARENTS['D']
    sources={}
    def used(k,path):
        p=source(k,path);sources[str(p.relative_to(VERS))]=digest(p);return p
    for name in ['controller_integration/source06e.py','prefix_final_audit/boundary_criteria.py']:
        used('E',name)
    for name in ['interval_transition/finite_states.npz','interval_transition/finite_enclosures.npz',
                 'interval_transition/inflight_extra.npz','geometry_binding/binding.json','geometry_binding/local_safe_domain.json']:
        used('C',name)
    used('D','nonlinear_invariance/extended_graph.npz')
    sys.path[:0]=[str(e/'controller_integration'),str(e/'prefix_final_audit')]
    from source06e import graph
    from boundary_criteria import Bounds
    _,refs,x,box,_=graph()
    policy=get(used('D','settling_criteria/policy.json'))
    bound=Bounds(x,box,policy);cap=policy['maximum_drift_by_axis']
    dt_ns=policy['dt_ns']; n=policy['additional_hold_ns']//dt_ns
    assert n==100 and dt_ns==2000000
    domain=get(used('C','geometry_binding/local_safe_domain.json'));geo=get(used('C','geometry_binding/binding.json'))
    assert (bound.lo>=domain['lower']).all() and (bound.hi<=domain['upper']).all()
    assert geo['interval_pairs']==85 and geo['unresolved']==0
    z=np.load(used('E','terminal_candidates/selected_membership.npz'));low=z['lower'];high=z['upper']
    assert low.shape==high.shape==(247,448)
    rref=np.load(used('E','terminal_candidates/shapes.npz'))['refs'];assert np.array_equal(refs,rref)
    shape=get(used('E','terminal_candidates/selected_shape_definition.json'))
    parent=rows(used('E','prefix_final_audit/247_prefixes.csv'))
    for row in parent:
        p=source('E',row['certificate']);assert digest(p)==row['sha256']
    own=rows(used('E','prefix_final_audit/owner_events.csv'))
    old=rows(used('E','prefix_final_audit/986_subcases.csv'))
    assert len(own)==len(old)==986 and all(r['latched']==r['fenced']=='True' for r in own)
    masks={}
    for div in (32,40,48):
        threshold=F(1,div*div);t=float(threshold)
        tl=float(np.nextafter(t,-np.inf)) if F(t)>threshold else t
        tu=float(np.nextafter(t,np.inf)) if F(t)<threshold else t
        inside=high<=tl
        if not (inside|(low>tu)).all():raise ArithmeticError('unclassified boundary, scale '+str(div))
        masks[div]=inside
    assert np.array_equal(masks[32],np.load(used('E','terminal_candidates/membership_A_R32.npz'))['contained'])
    cache={};stats=[];details=[];groups=[]
    for div,member in masks.items():
        local=[]
        for r,previous in zip(own,old):
            j=int(r['last_reference_row']);off=int(r['freeze_offset']);k=int(r['prefix']);br=int(r['branch_index'])
            assert (k,br,off)==tuple(int(previous[key]) for key in ['prefix','branch','freeze_offset'])
            key=(div,j,off)
            if key not in cache:
                arm=bound.dwell(j,off,True);finger=bound.dwell(j,off,False);hs=max(arm,finger)+1;he=hs+n
                assert bound.hold(j,hs,he)
                loc=np.flatnonzero(member[j,off:]);entry=off+int(loc[0]) if len(loc) else None
                suffixloc=np.flatnonzero(np.logical_and.accumulate(member[j,::-1])[::-1][off:])
                suffix=off+int(suffixloc[0]) if len(suffixloc) else None
                begin=None
                for a in range(hs,448-n):
                    b=a+n
                    if not member[j,a:b+1].all() or not bound.hold(j,a,b): continue
                    drift=np.nextafter(np.maximum(abs(bound.lo[j,hs-1:b+1]-bound.hi[j,hs-1]),abs(bound.hi[j,hs-1:b+1]-bound.lo[j,hs-1])),np.inf)
                    if (drift.max(axis=0)<=cap).all() and bound.quiet_arm[j,hs:b].all() and bound.quiet_finger[j,hs:b].all():
                        begin=a;break
                sec=lambda t:None if t is None else (t-off)*.002
                cache[key]=dict(at_freeze=bool(member[j,off]),first_entry_s=sec(entry),final_entry_s=sec(suffix),
                    all_settled_event_s=sec(hs-1),original_hold_end_s=sec(he),original_hold_inside=bool(member[j,hs:he+1].all()),
                    qualified_hold_start_s=sec(begin),finite_end_s=sec(begin+n) if begin is not None else None,
                    arm_dwell_s=sec(arm),finger_dwell_s=sec(finger),
                    hold_drift_by_axis=bound.span(j,begin,begin+n).tolist() if begin is not None else None,
                    finite=begin is not None,geometry_lower_m=geo['continuous_lower_m'])
            v=cache[key]
            if div==32:
                assert (previous['finite_hold']=='True')==v['finite'] and abs(float(previous['entry_s'])-v['first_entry_s'])<1e-12
                assert abs(float(previous['terminal_hold_end_s'])-v['finite_end_s'])<1e-12
            local.append(dict(radius_denominator=div,prefix=k,branch=br,last_reference_row=j,offset=off,
                old_event_sha256=r['event_row_sha256'],**v))
        details.extend(local)
        aggregates={}
        for label,key in [('prefixes','prefix'),('branches','branch')]:
            subsets=defaultdict(list)
            for row in local:subsets[row[key]].append(row)
            group=[]
            for i,rr in sorted(subsets.items()):
                item=dict(radius_denominator=div,kind=label,id=i,subcases=len(rr),
                    all_in_at_freeze=all(x['at_freeze'] for x in rr),finite=all(x['finite'] for x in rr),
                    latest_entry_s=max(x['first_entry_s'] for x in rr if x['first_entry_s'] is not None),
                    finite_end_s=max(x['finite_end_s'] for x in rr) if all(x['finite'] for x in rr) else None)
                group.append(item)
            groups.extend(group);aggregates[label]=sum(r['finite'] for r in group)
        stats.append(dict(denominator=div,raw_rows_at_freeze=int(member[:,0].sum()),prefixes=aggregates['prefixes'],
            branches=aggregates['branches'],subcases=sum(r['finite'] for r in local),unique_reference_rows=247,
            latest_entry_s=max(r['first_entry_s'] for r in local if r['first_entry_s'] is not None),
            latest_end_s=max(r['finite_end_s'] for r in local if r['finite_end_s'] is not None),
            original_hold_entirely_in=sum(r['original_hold_inside'] for r in local)))
    table('prefix_rebinding/alternative_subcases.csv',details);table('prefix_rebinding/alternative_groups.csv',groups)
    put('prefix_rebinding/finite_comparison.json',dict(candidate32_identity=digest(e/'terminal_candidates/selected_shape_definition.json'),
        source_reference_sha256=get(used('E','bench_single_axis/preflight_receipt.json'))['identities']['bench_path_hash'],
        policy_sha256=digest(d/'settling_criteria/policy.json'),historical_index_hashes_verified=len(parent),rows=stats,
        old_finite_R32_reproduced=True,geometry_pairs=geo['interval_pairs'],geometry_lower_m=geo['continuous_lower_m'],
        finite_interval_s=n*dt_ns/1e9,limits=cap,source_hashes=sources,physical_edges_executed=0,
        continuous_invariance='See separate current proof decision; this file covers finite graph only.'))
    print(stats)
if __name__=='__main__':main()
