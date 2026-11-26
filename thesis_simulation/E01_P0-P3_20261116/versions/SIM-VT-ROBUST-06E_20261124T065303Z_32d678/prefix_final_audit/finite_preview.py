"""Recompute conditional finite member and hold witnesses for all candidate types before global selection."""
from pathlib import Path
import sys
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'controller_integration'))
from source06e import *
from boundary_criteria import Bounds
def main():
    identities=read(ROOT/'terminal_candidates/membership_identity.json')
    for p,h in identities['sources'].items():assert digest(Path(p))==h
    path=ROOT/'terminal_candidates/selected_membership.npz'
    assert identities['selected_membership']==digest(path)
    with np.load(path) as a:
        selected=a['contained'].copy()
    p=read(source(D,'settling_criteria/policy.json'));nominal,refs,x,box,_=graph()
    bounds=Bounds(x,box,p);dt=p['dt_ns']*1.e-9
    duration=p['additional_hold_ns']//p['dt_ns'];rows_out=[]
    for j in range(247):
        for off in [0,1]:
            arm=bounds.dwell(j,off,True);finger=bounds.dwell(j,off,False)
            hs=max(arm,finger)+1;he=hs+duration;entered=np.flatnonzero(selected[j,off:])
            rows_out.append(dict(last_reference_row=j,freeze_offset=off,at_freeze=bool(selected[j,off]),entry_relative_boundary=int(entered[0]) if entered.size else None,
               arm_dwell_from_freeze_s=(arm-off)*dt,finger_dwell_from_freeze_s=(finger-off)*dt,hold_start_from_freeze_s=(hs-off)*dt,
               all_settled_from_freeze_s=(he-off)*dt,all_hold_boundaries_inside=bool(selected[j,hs:he+1].all()),policy_window=bounds.hold(j,hs,he)))
    csvtable('prefix_final_audit/finite_geometry_preview.csv',rows_out)
    stamp('prefix_final_audit/finite_geometry_preview.json',dict(candidate=identities['preselected_candidate'],candidate_mask_sha256=digest(path),
        final_reference_rows=247,at_freeze_original=int(selected[:,0].sum()),at_freeze_inflight=int(selected[:,1].sum()),
        preview_pass=sum(r['all_hold_boundaries_inside'] and r['policy_window'] for r in rows_out),meaning='finite frozen-source result only; native all-set decision pending separate mathematical adjudication',
        physical_steps=0))
if __name__=='__main__':main()
