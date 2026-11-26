"""Score the separate A_R/32 candidate over the same 493 orderings and 986 race cases."""
from pathlib import Path
import sys
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'controller_integration'))
from source06e import *
from boundary_criteria import Bounds
def main():
    source_mask=ROOT/'terminal_candidates/membership_A_R32.npz'
    with np.load(source_mask) as z:m=z['contained'].copy()
    assert m.shape==(247,448) and m.dtype==np.bool_
    pol=read(source(D,'settling_criteria/policy.json'));_,_,x,e,_=graph();bounds=Bounds(x,e,pol);uni={}
    lim=pol['maximum_drift_by_axis']
    for j in range(247):
        for off in range(2):
            arm=bounds.dwell(j,off,True);finger=bounds.dwell(j,off,False);hs=max(arm,finger)+1;he=hs+100
            assert bounds.hold(j,hs,he)
            suffix=next((k for k in range(off,448) if m[j,k:].all()),None)
            def pair(c):
                if c is None or c+100>447:return None
                a=max(hs,c);b=a+100
                if b>447:return None
                # Old owner remains latched and continues enforcing the original post-dwell anchor throughout.
                drift=np.nextafter(np.maximum(abs(bounds.lo[j,hs-1:b+1]-bounds.hi[j,hs-1]),abs(bounds.hi[j,hs-1:b+1]-bounds.lo[j,hs-1])),np.inf).max(axis=0)
                if not np.all(drift<=lim) or not bounds.hold(j,a,b) or not bounds.quiet_arm[j,hs:b].all() or not bounds.quiet_finger[j,hs:b].all():return None
                return (b-off)*.002
            uni[j,off]=dict(j=j,off=off,at_freeze=bool(m[j,off]),orig_entire=bool(m[j,hs:he+1].all()),orig_end=bool(m[j,he]),
                 suffix_boundary=suffix,finite_hold_end_s=pair(suffix),full_window_inside_since_freeze=(pair(suffix) is not None))
    cases=rows(ROOT/'prefix_final_audit/owner_events.csv');details=[]
    for r in cases:
        j=int(r['last_reference_row']);off=int(r['freeze_offset'])
        details.append(dict(prefix=int(r['prefix']),branch=int(r['branch_index']),**uni[j,off]))
    csvtable('prefix_final_audit/A_R32_subcases.csv',details)
    def grouped(key,field):return sum(all(r[field] for r in details if r[key]==k) for k in {r[key] for r in details})
    result=dict(shape='A_R/32',mask_sha256=digest(source_mask),registered_actual_rows=247,at_freeze_reference_rows=int(m[:,0].sum()),
       admissible_orderings=493,kinematic_subcases=986,latest_entry_s=float(max(v['suffix_boundary']-v['off'] for v in uni.values())*.002),
       original_0p202_to_0p402_entire_candidate_branches=grouped('branch','orig_entire'),original_end_in_candidate_branches=grouped('branch','orig_end'),
       extended_finite_200ms_candidate_window_branches=grouped('branch','full_window_inside_since_freeze'),
       extended_finite_200ms_candidate_window_prefixes=grouped('prefix','full_window_inside_since_freeze'),
       extended_finite_200ms_candidate_window_subcases=sum(r['full_window_inside_since_freeze'] for r in details),
       latest_extended_window_end_relative_to_freeze_s=max(r['finite_hold_end_s'] for r in details if r['finite_hold_end_s'] is not None),
       checked_steps_per_final_row=447,native_whole_set_proof='see independent P2/P3; finite occupancy does not prove invariance',physical_steps=0)
    stamp('prefix_final_audit/A_R32_finite.json',result);print(result)
if __name__=='__main__':main()
