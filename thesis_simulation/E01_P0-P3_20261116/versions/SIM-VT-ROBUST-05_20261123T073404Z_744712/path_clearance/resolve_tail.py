"""Independently query all nominally weak historical stress states plus their paired six-axis state."""
import numpy as np
from historical_margin import *
pmap=np.load(P/'stepwise_transfer.npz')
ref=np.load(checked(T,'candidate_paths/B/trajectory.npz'))['ref']
threshold=read(checked(A,'certificate_binding/coverage.json'))['fixed_finger_box_mm']['world']*.001
known={}
for batch in ('native_registered','native_primary_resume01','native_multisource'):
    a=np.load(P/batch/'actual_fcl.npz')
    for i,q in enumerate(a['q8']):known[q.tobytes()]=(batch,i)
new={};hits=0;total=0
for p in sorted((D/'raw_index').glob('*.npz')):
    tag=p.stem; e=np.load(p)['e8']
    for s in SEG:
        for m in ('source_clock','restart','align_end'):
            key=tag+'_'+s+'_'+m
            if key not in pmap.files:continue
            a=pmap[key];low=np.min(a[:,2:],axis=1)<=threshold
            idx=a[low,0].astype(int); hist=a[low,1].astype(int)-1
            for vf in ('arm_only','full'):
                dq=e[hist].copy()
                if vf=='arm_only':dq[:,6:]=0
                for q in ref[idx]+dq:
                    u=q.tobytes();total+=1
                    if u in known:hits+=1
                    elif u not in new:new[u]=len(new)
q8=np.array([np.frombuffer(u,dtype=np.float64) for u in new]);n=len(q8)
dest=P/'static_tail_inputs.npz'
np.savez_compressed(dest,q8=q8,stage=np.full(n,'low_bound'),variant=np.full(n,'matched_q8'),row=np.arange(n),old_formal_local_step=np.full(n,-1))
roster=dict(read(P/'static_registered_roster.json')['canonical_source_sha256'])
roster.update({str(dest):sha(dest),str(Path(__file__).resolve()):sha(Path(__file__).resolve())})
save(P/'static_tail_roster.json',{'canonical_source_sha256':roster})
save(P/'tail_protocol.json',dict(fixed_trigger_m=threshold,source='ROBUST-04A exact predecessor nominal-finger joint-box global lower bound',pair_logic='both six and eight; active source row and path identity kept',mapped_weak_cases=total//2,paired_queries_requested=total,existing_native_hits=hits,new_unique_rows=n,other_requests_reused=total-hits-n,
 closed_rows_only=True,nearest_witness_extrapolation_used=False,reason='CONTACT_COOBS/B_hold/align_end nearby-anchor extrapolation exceeded a direct native pair response by 0.001812 mm. Its interpolation bounds are excluded. Native direct evidence is kept.'))
print(n,'new unique static states',flush=True)
