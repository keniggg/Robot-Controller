"""Reference-matched historical feedback for context. No current physics or eligibility claims."""
import csv,hashlib,json
from pathlib import Path
import numpy as np
R=Path(__file__).resolve().parents[1]
P=R.parent/'SIM-VT-ROBUST-05_20261123T073404Z_744712'
ref=np.array(json.loads((R/'audit/frozen_identity.json').read_bytes())['reference_q8'])
idx={s.split('  ',1)[1]:s.split('  ',1)[0] for s in (P/'SHA256SUMS').read_text().splitlines()}
def h(p):return hashlib.sha256(p.read_bytes()).hexdigest()
rows=[];stats=[]
for name in ('M3_INDEP_SETTLE','M3_REAPPEAR_SETTLE','OBSPOSE03_SETTLE'):
    stem='raw_index/'+name
    data=P/(stem+'.npz');meta=P/(stem+'.json')
    assert all(h(p)==idx[str(p.relative_to(P))] for p in (data,meta))
    m=json.loads(meta.read_bytes())
    with np.load(data,allow_pickle=False) as a:
        pos=a['q_actual'];ctrl=a['ctrl'];v=a['v_actual']
        same=bool(np.array_equal(ctrl,np.broadcast_to(ref,ctrl.shape)))
        # Retain the source even when it has a different reference.
        stats.append(dict(series=name,group=m['group'],trial=m['trial'],initialization=m['init'],source_model=m['source_model'],
                 samples=len(ctrl),times_s=[a['sim_time_s'][0],a['sim_time_s'][-1]],max_ref_difference=np.max(np.abs(ctrl-ref),axis=0).tolist(),
                 bitwise_ref_match=same,source_npz_sha256=h(data),source_index_sha256=h(meta),trajectory_digest=h(data)))
        for i in range(8):
            e=pos[:,i]-ctrl[:,i]
            rows.append(dict(series=name,source_group=m['group'],axis=i+1,unit='rad' if i<6 else 'm',
                 n=len(e),coincident_reference=same,first_error=float(e[0]),min_error=float(e.min()),max_error=float(e.max()),
                 last_error=float(e[-1]),peak_speed=float(max(abs(v[:,i]))),last_speed=float(v[-1,i])))
def put_csv(p,rows):
    with p.open('x',newline='',encoding='utf-8-sig') as f:
        w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(rows)
put_csv(R/'thesis_summary/历史静止参考八轴误差.csv',rows)
with (R/'thesis_summary/历史静止参考来源.json').open('x') as f:json.dump(stats,f,ensure_ascii=False,indent=2)
# Prior successes and negative results keep the published physical group identity and scope.
table=P/'thesis_summary/第一阶段实验台账.csv'
assert h(table)==idx[str(table.relative_to(P))]
with (R/'thesis_summary/父版本第一阶段实验台账.csv').open('xb') as f:f.write(table.read_bytes())
print([(s['series'],s['samples'],s['bitwise_ref_match']) for s in stats])
