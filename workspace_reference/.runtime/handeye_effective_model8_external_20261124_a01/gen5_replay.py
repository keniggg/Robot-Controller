"""Reconstruct same-frame FK before replaying effective offsets; parity required."""
import os,sys,json,hashlib,importlib.util,time
from pathlib import Path
os.environ['OPENBLAS_NUM_THREADS']='1';os.environ['OMP_NUM_THREADS']='1'
import numpy as np
import rosbag
def offline(event,args):
 if event in ('socket.connect','socket.bind','socket.sendto'):raise RuntimeError('offline only')
sys.addaudithook(offline)
P=Path(__file__).resolve().parent;R=P.parents[1];W=R/'.worktrees/protocol-v3-upgrade'
M=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance')
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
read=lambda p:json.loads(Path(p).read_text())
def save(p,d):
 with Path(p).open('x') as f:json.dump(d,f,indent=2,ensure_ascii=False,allow_nan=False)
f=M/'gen5_fixed_board_followthrough_chBsdaby/registration/plane_validation.json';d=read(f);bagfile=Path(d['record'])/'keyframes.bag'
metricfile=W/'.runtime/audit_joint_metric_identifiability.py';spec=importlib.util.spec_from_file_location('gen5_metric',metricfile);metric=importlib.util.module_from_spec(spec);spec.loader.exec_module(metric)
model=W/'.runtime/candidate_models/expanded_metric_20260929/alicia_expanded_metric_candidate.urdf';eye=model.parent/'d405_expanded_metric_candidate_eye_on_hand.yaml';fk=metric.MetricFk(model.read_text());X0=metric.handeye(eye)[0]
cfile=R/'.runtime/handeye_effective_model8_20261124_a01/result/candidate_frozen.json';assert sha(cfile)=='1af8082209e221409818ba6de9c44176b90a8b94cf26d448dcf54518f59b59af';c=read(cfile);Xe=np.array(c['X_tool_camera_link']);off=np.radians(c['effective_offsets_deg'])
topics=['/alicia_d/accepted_joint_states','/joint_states'];feedback={t:[] for t in topics}
with rosbag.Bag(str(bagfile)) as bag:
 for topic,msg,receipt in bag.read_messages(topics=topics):
  q=dict(zip(msg.name,msg.position))
  if all('Joint%d'%i in q for i in range(1,7)):feedback[topic].append(dict(stamp_ns=msg.header.stamp.to_nsec(),receipt_ns=receipt.to_nsec(),q=[q['Joint%d'%i] for i in range(1,7)]))
stamps=[d['anchor_ns']]+[r['source_ns'] for r in d['rows']];attempts=[];selected=None
for topic,values in feedback.items():
 if not values:continue
 rows=[]
 for ns in stamps:
  r=min(values,key=lambda r:abs(ns-r['stamp_ns']));near=[x for x in values if abs(x['stamp_ns']-ns)<=150000000]
  rows.append(dict(source_ns=ns,feedback_stamp_ns=r['stamp_ns'],q=r['q'],gap_ns=abs(r['stamp_ns']-ns),near_count=len(near),near_peak_to_peak_rad=np.ptp([x['q'] for x in near],axis=0).tolist() if near else None))
 q0=np.array(rows[0]['q']);errors=[]
 for r,raw in zip(rows[1:],d['rows']):
  H0=fk(q0)@X0;H1=fk(np.array(r['q']))@X0;O=np.eye(4);O[:3,:3]=[[0,0,1],[-1,0,0],[0,-1,0]]
  mat=np.linalg.solve(H1@O,H0@O);errors.append(float(np.max(abs(mat-np.array(raw['raw']['recorded_dst_from_src'])))))
 eligible=all(r['gap_ns']<=150000000 and r['near_peak_to_peak_rad'] is not None and max(r['near_peak_to_peak_rad'])<=1e-10 for r in rows) and max(errors)<=1e-8
 attempts.append(dict(topic=topic,rows=rows,recorded_transform_max_abs_error=errors,eligible=eligible))
 if eligible and selected is None:selected=attempts[-1]
out={'sources':{str(p):sha(p) for p in [f,bagfile,metricfile,model,eye,cfile,Path(__file__)]},'attempts':attempts,'physical_commands':0,'fit_calls':0}
if selected is None:
 out.update(status='not_evaluable',reason='Exact static feedback and recorded-transform parity not established; no nearest-frame substitution.')
else:
 out.update(status='evaluated',selected_topic=selected['topic']);scores={}
 O=np.eye(4);O[:3,:3]=[[0,0,1],[-1,0,0],[0,-1,0]]
 for name,X,o in [('deployed',X0,np.zeros(6)),('effective8',Xe,off)]:
  H0=fk(np.array(selected['rows'][0]['q'])+o)@X@O;vv=[]
  for qr,row in zip(selected['rows'][1:],d['rows']):
   H1=fk(np.array(qr['q'])+o)@X@O;rel=np.linalg.solve(H1,H0);raw=row['raw'];a=np.array(raw['plane_src_opt']);b=np.array(raw['plane_dst_opt']);v=rel.T@b
   if v[:3]@a[:3]<0:v=-v
   vv.append(float(np.max(abs(np.array(raw['witnesses_src_opt'])@(v-a)))*1000))
  if name=='deployed':np.testing.assert_allclose(vv,[r['actual_mm'] for r in d['rows']],atol=1e-6,rtol=0)
  scores[name]=dict(per_frame_mm=vv,passes_7mm=sum(v<=7 for v in vv),count=len(vv),max_mm=max(vv))
 out['scores']=scores
save(P/'gen5_replay.json',out)
print(json.dumps({'status':out['status'],'parity':[dict(topic=r['topic'],eligible=r['eligible'],max_error=max(r['recorded_transform_max_abs_error'])) for r in attempts],'scores':out.get('scores')}),flush=True)
