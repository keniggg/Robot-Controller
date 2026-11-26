"""Rebuild signed and synchronized arm error sets from a single archived observation approach."""
import csv,hashlib,itertools,json
from pathlib import Path
import numpy as np
D=Path(__file__).resolve().parents[1]
V=D.parent
T=V/'SIM-VT-OBSPOSE-03-TRACK-DIAG-01_20261122T103208Z_b1f984'
P=V/'SIM-VT-OBSPOSE-03_20261122T093211Z_dc1228'
O=V/'SIM-VT-OBSPOSE-02_20261122T090810Z_26f7d7'
I=V/'SIM-VT-M3-INDEP-01_20261122T042025Z_e2d526'
def sha(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for x in iter(lambda:f.read(1<<20),b''):h.update(x)
    return h.hexdigest()
def jsonread(p):return json.loads(p.read_text())
def dump(p,data):p.write_text(json.dumps(data,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
def csvwrite(p,fields,rows):
    with p.open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.writer(f);w.writerow(fields);w.writerows(rows)
def main():
    records={}
    def check(p,expected,role):
        actual=sha(p);assert actual==expected,(p,expected,actual)
        records[str(p)]=[role,str(p),p.stat().st_size,actual]
    for row in csv.DictReader((T/'raw/input_sha256.csv').open(encoding='utf-8-sig')):
        check(Path(row['absolute_path']),row['sha256'],row['role'])
    extra={T:['tracking/joint_feedback.npz','candidate_trajectories/error_bounds.json','candidate_trajectories/design.json','candidate_trajectories/nominal/VIA_PITCH/candidate.npz','candidate_trajectories/plan/native_path_planning.json','candidate_trajectories/envelope/A_summary.json','candidate_trajectories/native_readonly_r2/native_measured','source_snapshot/candidate_native_build.py','candidate_trajectories/admission_decision.json','raw/input_sha256.csv'],O:['configs/independent_camera_registration.json','results/decision.json','results/window_summary.json'],P:['configs/native_routes_frozen_AB.json','configs/independent_camera_registration.json','configs/native_static_initial.json','source_snapshot/native_build/native_measured.cpp','audit/init/independent_camera_settled/observed_start.json'],I:['reports/SIM-VT-M3-INDEP-01_总报告.md']}
    for base,rels in extra.items():
        man=base/'SHA256SUMS'
        lookup={n.lstrip('./'):h for h,n in (line.split('  ',1) for line in man.read_text().splitlines() if '  ' in line)}
        for rel in rels:check(base/rel,lookup[rel],'sealed input')
        records[str(man)]=['archive index',str(man),man.stat().st_size,sha(man)]
    design=jsonread(T/'candidate_trajectories/design.json')
    for r in design['inputs']+[design['source'],design['previous_design'],design['native_route']]:
        check(Path(r['path']),r['sha256'],'binding')
    frozen=jsonread(P/'configs/native_routes_frozen_AB.json')
    assert frozen['positions']['A']==design['original_A']
    z=np.load(T/'tracking/joint_feedback.npz',allow_pickle=False)
    with np.load(P/'plans/native_formal_reference.npz',allow_pickle=False) as f:refs=f['refs']
    e=z['error'][1:,:6].copy();step=z['local_step'][1:];assert np.array_equal(step,np.arange(1,22836))
    actual8=z['q_native'];controls8=z['ctrl']
    with (P/'raw/physics/formal_001/physics_trace.jsonl').open() as f:
        for i,line in enumerate(f):
            r=json.loads(line)
            assert i==r['step'] and np.array_equal(r['ctrl'],refs[i]) and np.array_equal(r['qpos'][:8],actual8[i]) and np.array_equal(r['ctrl'],controls8[i])
            if i:assert np.array_equal(np.array(r['qpos'][:6])-refs[i,:6],e[i-1])
    assert i==22835
    bounds=jsonread(T/'candidate_trajectories/error_bounds.json')
    samples=bounds['representative_source_rows'];ss=np.array([r['step'] for r in samples]);assert len(ss)==25 and np.array_equal(e[ss-1],np.array([r['delta'][:6] for r in samples]))
    lo=e.min(0);hi=e.max(0);single=np.zeros((12,6))
    for j in range(6):single[2*j,j]=lo[j];single[2*j+1,j]=hi[j]
    corners=np.array(list(itertools.product(*zip(lo,hi))))
    np.savez_compressed(D/'error_sets/sets.npz',e6=e,local_step=step,source_step=z['source_step'][1:],time=z['sim_time'][1:],sampled_steps=ss,sampled=e[ss-1],single=single,corners=corners,lo=lo,hi=hi)
    hdr=['J%d_rad'%j for j in range(1,7)]
    csvwrite(D/'error_sets/historical_sync.csv',['formal_step','source_step','simulation_s']+hdr,zip_rows(step,z['source_step'][1:],z['sim_time'][1:],e))
    csvwrite(D/'error_sets/registered_25.csv',['formal_step']+hdr,[[i,*e[i-1]] for i in ss])
    csvwrite(D/'error_sets/axis_bounds.csv',['axis','signed_min_rad','signed_max_rad','min_formal_step','max_formal_step','positive_samples','negative_samples'],[[j+1,lo[j],hi[j],1+np.argmin(e[:,j]),1+np.argmax(e[:,j]),np.sum(e[:,j]>0),np.sum(e[:,j]<0)] for j in range(6)])
    csvwrite(D/'error_sets/corners.csv',['vertex']+hdr,[[i,*r] for i,r in enumerate(corners)])
    csvwrite(D/'raw/input_sha256.csv',['role','path','bytes','sha256'],records.values())
    csvwrite(D/'models/frozen_model_sources.csv',['role','path','bytes','sha256'],[r for r in records.values() if r[0] in ('model','mesh','urdf','srdf','binding') or 'camera_registration' in r[1]])
    dump(D/'error_sets/definitions.json',dict(physical_sources=1,formal_steps=22835,first_boundary_excluded=True,e6='actual minus applied reference in same source step, radians',chronological=True,fingers_fixed_m=[-.025,.025],lo=lo.tolist(),hi=hi.tolist(),single_order='J1 low,J1 high,...,J6 high; all other axes zero',corners='64 Cartesian products of observed signed endpoints; also test entire continuous box, nominal, and isolated one-axis biases separately',frozen_subset_25=ss.tolist(),historical_joint2_positive=int(np.sum(e[:,1]>0)),historical_joint3_positive=int(np.sum(e[:,2]>0)),zero_outside_box_axes=[int(j+1) for j in range(6) if hi[j]<0 or lo[j]>0],unmeasured='Errors on hold_A, move_B and hold_B and robustness of independent sources are unknown.'))
    print(len(records),'source identities;',len(e),'synchronous errors;',len(corners),'vertices;',len(ss),'archived representatives')
def zip_rows(k,s,t,e):return ([i,j,ts,*row] for i,j,ts,row in zip(k,s,t,e))
if __name__=='__main__':main()
