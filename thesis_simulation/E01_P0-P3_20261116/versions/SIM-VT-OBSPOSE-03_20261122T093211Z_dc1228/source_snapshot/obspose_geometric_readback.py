"""Prospective conditional FK on the new independent physical settling data; zero integration."""
import json,hashlib,sys,csv
from pathlib import Path
D=Path(__file__).resolve().parents[1]
P=D.parent/'SIM-VT-OBSPOSE-02_20261122T090810Z_26f7d7'
sys.path.insert(0,str(P/'source_snapshot'))
from archive_recovery import geom_module,set_scene,sha
g=geom_module()
def read(p): return json.loads(p.read_bytes())
cfg=read(D/'configs/native_routes_frozen_AB.json')
src=D/'raw/independent_settled/trajectory.jsonl'
snap=read(D/'audit/init/independent_camera_settled/observed_start.json')
final=read(P/'geometry/finalists.json')
pair={'A':{'id':final['A_id'],'q_rad':final['A_q_rad']},'B':next({'id':r['candidate_id'],'q_rad':r['q_rad']} for r in final['candidates'] if r['candidate_id']=='B-OP-compromise-925-0')}
assert final['A_id']=='A-J10-J30-ROOT5' and cfg['positions']=={n:v['q_rad'] for n,v in pair.items()}
data=[json.loads(t) for t in src.read_bytes().splitlines()]
steady=[r for r in data if r['stable_sample']]
assert [r['step'] for r in steady]==list(range(28,129))
assert all(r['source_group_id']==snap['source_group_id'] for r in steady)
records=[]
for r in steady:
    set_scene(g,r)
    for tag,p in pair.items():
        info=g.physical(g.np.array(p['q_rad']))
        box=info['box_uvuv'];width,height=g.pr.k[-2:]
        unexpected=[c for c in info['static_geom_contacts'] if set(c[:2])!={'target_obb','carton_work_support_geom'}]
        records.append(dict(pose=tag,step=r['step'],fov=info['fov_ratio'],bottom_only=bool(box[0]>=-.5 and box[1]>=-.5 and box[2]<=width-.5 and box[3]>height-.5),
             unexpected_static_contacts=len(unexpected),range_m=info['range_m'],axial_m=info['axial_m']))
passed=all(not x['unexpected_static_contacts'] and ((.2<=x['fov']<=.24 and x['bottom_only']) if x['pose']=='A' else x['fov']>=.9) for x in records)
with (D/'results/formal_geometric_window.csv').open('x',newline='') as f:
    w=csv.DictWriter(f,records[0].keys());w.writeheader();w.writerows(records)
with (D/'results/formal_geometric_admission.json').open('x') as f:
    json.dump(dict(passed=passed,source_group_id=snap['source_group_id'],A=pair['A'],B=pair['B'],
        fov_ranges={p:[min(r['fov'] for r in records if r['pose']==p),max(r['fov'] for r in records if r['pose']==p)] for p in pair},
        source_trace_sha256=sha(src),model_sha256=snap['model_sha256'],checked_stable_samples=len(steady),actual_exposures=0,new_steps=0,
        scope='conditional fixed arm endpoints on measured settling window; not achieved exposure'),f,indent=2)
assert passed
