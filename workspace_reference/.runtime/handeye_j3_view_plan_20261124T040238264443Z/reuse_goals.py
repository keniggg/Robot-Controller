"""Reuse two frozen goals; no further solves and no device I/O."""
from pathlib import Path
import json,hashlib
import numpy as np
D=Path(__file__).resolve().parent
src=(D/'plan.py').read_text()
env={'__file__':str(D/'plan.py')}
exec(compile(src[:src.index('specs=[\n')],str(D/'plan.py'),'exec'),env)
read=lambda p:json.loads(p.read_bytes())
d=read(D/'j3_route_results.json')
start=env['qd'].copy();geom=env['geom'];step=env['step']
initial_edge=float(geom(start)[0].min())
options=[]
for j in range(6):
 for sg in [-1,1]:
  q=start.copy();q[j]+=sg*step
  if (q<env['lo']).any() or (q>env['hi']).any():continue
  g=[geom(start+t*(q-start)) for t in [0,.25,.5,.75,1]]
  edge=min(float(a[0].min()) for a in g);dep=min(a[1] for a in g);cl=min(a[2] for a in g)
  end=float(g[-1][0].min())
  if edge>=20 and dep>=120 and cl>=20:
   options.append(dict(joint=j+1,words=sg*22,nominal_q_deg=q.tolist(),minimum_sampled_edge_px=edge,endpoint_edge_px=end,minimum_sampled_depth_mm=dep,minimum_sampled_clearance_mm=cl))
# Pick a prefix on the keep-rotation goal's monotone side with >=55px endpoint.
goal=np.array(d['candidates'][1]['goal_q_deg'])
eligible=[o for o in options if o['endpoint_edge_px']>=55 and o['words']*(goal[o['joint']-1]-start[o['joint']-1])>0]
prefix=max(eligible,key=lambda r:r['endpoint_edge_px'])
rows=[]
for base in d['candidates']:
 env['qd']=np.array(prefix['nominal_q_deg'])
 seq,fail=env['route'](np.array(base['goal_q_deg']))
 result=dict(base)
 result.update(path=[prefix]+seq,nominal_path_completed=fail is None,nominal_step_count=1+len(seq),failure=fail,centering_prefix=prefix,initial_nominal_edge_px=initial_edge)
 here=np.array(result['path'][-1]['nominal_q_deg']);e,dep,cl,C,_=geom(here);s=env['start']
 R=env['metric'].from_matrix(s[:3,:3].T@C[:3,:3]).as_rotvec()
 result.update(nominal_step_goal_q_deg=here.tolist(),executed_rounding_endpoint_translation_mm=float(1000*np.linalg.norm(C[:3,3]-s[:3,3])),executed_rounding_endpoint_angle_deg=float(np.degrees(np.linalg.norm(R))),nominal_path_min_edge_px=min(v['minimum_sampled_edge_px'] for v in result['path']),nominal_path_min_depth_mm=min(v['minimum_sampled_depth_mm'] for v in result['path']),nominal_path_min_clearance_mm=min(v['minimum_sampled_clearance_mm'] for v in result['path']))
 rows.append(result)
report=dict(source_station=d['source_station'],source_geometry=d['source_geometry'],source_stamp_ns=d['source_stamp_ns'],source_sha256=d['source_sha256'],start_q_deg=d['start_q_deg'],solves_total=2,additional_solves=0,preference='Initial nominal edge is already below55px. One centering prefix must include this initial edge. Subsequent nominal segments enforce55px; original20px guard is unchanged.',initial_nominal_edge_px=initial_edge,centering_options=options,candidates=rows,scope=d['scope'])
with (D/'j3_route_centered_results.json').open('x') as f:json.dump(report,f,indent=2,allow_nan=False,default=lambda v:v.item() if isinstance(v,np.generic) else str(v))
for r in rows:print(r['name'],r['nominal_path_completed'],r['nominal_step_count'],r['executed_rounding_endpoint_translation_mm'],r['executed_rounding_endpoint_angle_deg'],r['nominal_path_min_edge_px'],r['failure'])
