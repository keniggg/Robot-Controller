"""Direct complete empirical sample roster at the weakest already queried path-time centre."""
import sys,os
from pathlib import Path
D=Path(__file__).resolve().parent;sys.path.insert(0,str(D))
from path_robust import DIAG,ROOT,OUT,S,read,ref,save,sha,launch,EXE
from path_native_grid import query_many,dump_raw,trace_q6
import numpy as np
if __name__=='__main__':
    mode,label=sys.argv[1:3];p=OUT/('path_'+label);src=ROOT/'collision_analysis'/('path_robust_'+label)
    if mode=='launch':
        launch('path_section',label,Path(__file__).resolve(),[D/'path_robust.py',D/'path_plan.py',D/'path_native_grid.py',D/'endpoint_native.py',DIAG/'source_snapshot/candidate_planning.py',EXE,S,p/'offline_reference.npz',src/'probe_empirical.npz'])
    else:
        assert os.environ.get('INTEGRATED_SANDBOX')=='1';out=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
        with np.load(src/'probe_empirical.npz') as x:i=int(x['center_time_index'][np.argmin(x['distance_m'][:,0])])
        with np.load(p/'offline_reference.npz') as x:q=x['q8'][i];phase=str(x['phase'][i]);t=float(x['time_s'][i])
        with np.load(S) as x:E=x['e6'];steps=x['local_step']
        qs=trace_q6(q[:6]+E);v=query_many(qs,2);d,bd,cs=dump_raw(out,'all_22835',qs,v,{'physical_local_step':steps,'perturbation_rad':E})
        k=int(d[:,0].argmin());save(out/'empirical_section.json',dict(criterion='minimum directly evaluated world distance across original 16 empirical centres in all candidate risk cells',ref_index=i,stage=phase,time_s=t,nominal_q8=q.tolist(),n=len(E),within_joint_limits=bool(bd.all()),collision_count=sum(bool(c) for c in cs),argmin_recorded_local_step=int(steps[k]),worst_q8=qs[k].tolist(),min_world_m=float(d[k,0]),min_self_m=float(d[:,1].min()),worst_contacts=cs[k],worst_pair=v[1][k][0],source=ref(p/'offline_reference.npz')))

