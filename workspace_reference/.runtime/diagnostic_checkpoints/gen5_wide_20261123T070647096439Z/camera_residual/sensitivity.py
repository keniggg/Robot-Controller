"""Post-hoc held-out 2/4 sensitivity. Apply the existing auto-only residual model, no global fitting."""
import os,time,sys,hashlib
from pathlib import Path
import json,cv2,numpy as np
cv2.setNumThreads(1);start=time.monotonic()
out=Path(__file__).parent;models=json.loads((out/'results.json').read_bytes())
model=models['held_out_results']['auto_to_manual']
assert len(model['source_names'])==42 and all(k.startswith('A') for k in model['source_names'])
path=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/gen36_offline_resume_20261121_a02/manual_pixel_center_recompute.json')
buf=path.read_bytes();assert hashlib.sha256(buf).hexdigest()==models['sources'][str(path)]
data=json.loads(buf);result={};stamp={}
for name,D in [('deployed',np.zeros(5)),('locked_auto_42_residual',np.array(model['params']))]:
 S=[]
 for s in data['stations']:
  if s['station'] not in (2,4):continue
  r=[];v=s['camera_model']['color_intrinsics'];K=np.array([[v['fx'],0,v['cx']],[0,v['fy'],v['cy']],[0,0,1]])
  stamp[str(s['station'])]=[x['source_stamp_ns'] for x in s['rows']]
  for a in s['rows']:
   ids=np.asarray(a['corner_ids']);p=np.column_stack([.015*(ids%11+1),.015*(ids//11+1),np.zeros(len(ids))]);uv=np.array(a['observed_corners_uv_corrected'],float);good,vec,t=cv2.solvePnP(p,uv,K,D,flags=cv2.SOLVEPNP_ITERATIVE);assert good and t[2,0]>0;r.append(cv2.Rodrigues(vec)[0])
  S.append(np.asarray(r))
 R=S[0][:,None,:,:]@S[1][None,:,:,:].swapaxes(2,3);z=np.degrees(np.arccos(np.clip((np.trace(R,axis1=2,axis2=3)-1)/2,-1,1)));result[name]=z
z=result['locked_auto_42_residual']-result['deployed']
o={k:{n:float(x) for n,x in zip(['min','median','max'],np.percentile(v,[0,50,100]))} for k,v in {**result,'paired_change_deg':z}.items()};o['stamps']=stamp;o['model_train']=model['source_names'];o['test_names']=['M02','M04'];o['n_pairs']=int(z.size);o['time_sec']=time.monotonic()-start
assert abs(o['deployed']['median']-34.6477066515)<.0002
with (out/'sensitivity.json').open('x') as f:json.dump(o,f,indent=2)
print({k:v for k,v in o.items() if isinstance(v,dict) and k!='stamps'})
