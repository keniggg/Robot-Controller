"""Review all finite joint endpoints on each recorded object state without advancing time."""
import json
from archive_recovery import D,read,geom_module,set_scene,table,save,sha
g=geom_module()
aa=read(D/'geometry/A_exploration_poses.json')
bb=read(D/'geometry/B_candidate_details.json')
extra=read(D/'geometry/refinement.json')
points={**aa,**{k:v['B'] for k,v in bb.items()},extra['candidate_id']:extra['B']}
src=D/'raw/independent_settled/trajectory.jsonl'
traj=[json.loads(x) for x in src.read_bytes().splitlines()]
series={k:[] for k in points}; rows=[]
for r in traj:
    set_scene(g,r)
    for key,b in points.items():
        p,R=[g.np.asarray(b[k]) for k in ('camera_world_m','rotation_world_from_optical_cv')]
        if r['step'] in (0,28,128):
            pf,rf=g.pose(g.np.array(b['q_rad']))
            assert max(g.np.max(abs(pf-p)),g.np.max(abs(rf-R)))<1e-12
        o=g.observation(p,R)
        f=o['fov_ratio']
        if r['step']==128:assert abs(f-b['fov_ratio'])<1e-9,key
        series[key].append(f);rows.append(dict(candidate_id=key,step=r['step'],sim_s=r['simulated_seconds'],
            stable=int(r['stable_sample']),ratio=f,center_u_px=o['target_center_uv_px'][0],center_v_px=o['target_center_uv_px'][1]))
table('geometry/all_candidate_window.csv',rows)
summary=[]
for k,values in series.items():
    steady=values[28:]
    summary.append(dict(candidate_id=k,role='A' if k in aa else 'B',nominal=values[0],transient_min=min(values[1:28]),
        transient_max=max(values[1:28]),stable_min=min(steady),stable_max=max(steady),terminal=values[-1],stable_n=len(steady),
        A20_24_count=sum(.2<=x<=.24 for x in steady),B90_count=sum(x>=.90 for x in steady)))
table('results/all_candidate_window_summary.csv',summary)
print('Endpoints:',len(points),'state-endpoint records:',len(rows))
