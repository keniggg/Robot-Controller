"""Fixed plan, archived pixel-only held-out analysis. No ROS, device or FK."""
from pathlib import Path
import sys,os,time,hashlib,json,csv,itertools
import numpy as np,cv2
cv2.setNumThreads(1)
start=time.monotonic(); cpu0=time.process_time()
def block(e,a):
 if e in ('socket.bind','socket.connect','socket.sendto','subprocess.Popen','os.system'):raise RuntimeError(e)
sys.addaudithook(block)
m=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/gen36_offline_resume_20261121_a02')
out=Path(__file__).parent; previous=Path('/tmp/gen5_intrinsics_evidence_2hvf9DvA/extended_inventory.json')
sha=lambda b:hashlib.sha256(b).hexdigest(); sources={};toby=lambda n:n.tolist()
def read(p,h=None):
 raw=Path(p).read_bytes(); value=sha(raw)
 if h is not None:assert value==h,(str(p),value,h)
 sources[str(p)]=value;return json.loads(raw)
plan_sha=sha((out/'FROZEN_PLAN.md').read_bytes());assert plan_sha=='48e33066e66be6e8e8d5caacdf68030bc7dd92fcd6f011b262d14d115d6d565e'
inv=read(previous); old=inv['files']; manual=read(m/'manual_pixel_center_recompute.json',old[str(m/'manual_pixel_center_recompute.json')])
ref=read(m/'canonical_refit_plan.json',old[str(m/'canonical_refit_plan.json')])
I=manual['stations'][0]['camera_model']['color_intrinsics'];assert I['width']==653 and I['height']==489 and not any(I['coeffs'])
K=np.array([[I['fx'],0,I['cx']],[0,I['fy'],I['cy']],[0,0,1.]])
B=np.eye(4);B[:3,:3]=[[0,-1,0],[0,0,-1],[1,0,0]]
C=np.array([.09,.0675,0,1.]); views={}
def pose(pts,uv,D):
 ok,r,t=cv2.solvePnP(pts,uv,K,D,flags=cv2.SOLVEPNP_ITERATIVE);assert ok and t[2,0]>0
 return r,t
def summarize(z):
 z=np.asarray(z)
 return {k:float(f) for k,f in zip(['min','p05','median','p95','max'],np.percentile(z,[0,5,50,95,100]))}
def add(group,name,stamp,ids,uv,T,rms0,fp,src):
 ids=np.asarray(ids);assert len(ids)==len(set(ids)) and min(ids)>=0 and max(ids)<88
 pts=np.column_stack([.015*(ids%11+1),.015*(ids//11+1),np.zeros(len(ids))])
 uv=np.array(uv,np.float64);T=np.asarray(T)
 r=cv2.Rodrigues(T[:3,:3])[0];t=T[:3,3,None];pred=cv2.projectPoints(pts,r,t,K,None)[0].reshape(-1,2)
 original=np.sqrt(np.mean(np.sum((uv-pred)**2,axis=1)))
 assert abs(original-rms0)<.0003
 mask=(ids//11+ids%11)%2==0; assert min(mask.sum(),(~mask).sum())>=12
 views[name]=dict(name=name,g=group,stamp=int(stamp),ids=ids,uv=uv,pts=pts,T=T,tilt=float(np.rad2deg(np.arccos(np.clip(abs(T[2,2]),0.,1.)))),mask=mask,fingerprint=fp,source=str(src),rms_original=float(original))
for s in manual['stations']:
 rows=sorted(s['rows'],key=lambda r:r['source_stamp_ns']);a=rows[len(rows)//2]
 assert s['camera_model']['color_intrinsics']==I and s['original_board']['square_m']==.015
 add('manual','M%02d'%s['station'],a['source_stamp_ns'],a['corner_ids'],a['observed_corners_uv_corrected'],a['T_optical_board_corrected'],a['corrected_rms_px'],s['geometry_fingerprint'],s['source'])
 read(s['source'],manual['sources_sha256'][s['source']])
for f in sorted((m/'canonical_c01_c35').glob('station_c*.json'))+sorted((m/'canonical_c37_c43').glob('station_c*.json')):
 d=read(f,ref['inputs'][str(f)]);assert d['status']=='qualified' and d['source_pixel_mapping']=='(scaled+0.5)/scale-0.5+crop_offset'
 geom=next(k for k in d['sources'] if k.endswith('_geometry.json'));runtime=read(geom,d['sources'][geom])['camera_parameters']['runtime_profile'];assert runtime['geometry_intrinsics']==I
 rows=sorted(d['rows'],key=lambda r:r['stamp_ns']);a=rows[len(rows)//2]
 add('auto','A%02d'%d['index'],a['stamp_ns'],a['corner_ids'],a['observed_corners_uv'], B@np.array(a['T_camera_board']),a['rms_px'],d['camera_model_fingerprint'],f)
def metrics(v,D,with_points=False):
 pts,uv,mask=v['pts'],v['uv'],v['mask'];res=np.zeros_like(uv);board=np.zeros_like(uv)
 for train in (mask,~mask):
  test=~train;r,t=pose(pts[train],uv[train],D);pred=cv2.projectPoints(pts[test],r,t,K,D)[0].reshape(-1,2)
  e=uv[test]-pred;res[test]=e
  if with_points:
   h=1.e-5
   j=np.stack([(cv2.projectPoints(pts[test]+np.eye(3)[i]*h,r,t,K,D)[0].reshape(-1,2)-pred)/h for i in (0,1)],axis=2)
   board[test]=np.linalg.solve(j,e[:,:,None])[:,:,0]*1000
 mag=np.linalg.norm(res,axis=1)
 return dict(rms=float(np.sqrt(np.mean(mag**2))),p95=float(np.percentile(mag,95))),res,board
def train(data):
 js=[];ys=[]
 for v in data:
  r,t=pose(v['pts'],v['uv'],None)
  xy,H=cv2.projectPoints(v['pts'],r,t,K,np.zeros(5));e=(v['uv']-xy.reshape(-1,2)).ravel();u=np.linalg.qr(H[:,:6],mode='reduced')[0]
  X=H[:,[10,12,13]];X=X-u@(u.T@X);y=e-u@(u.T@e)
  js.append(X/np.sqrt(len(e)));ys.append(y/np.sqrt(len(e)))
 X=np.concatenate(js); y=np.concatenate(ys); scale=np.linalg.norm(X,axis=0); A=X/scale; c=np.linalg.cond(A);rank=np.linalg.matrix_rank(A)
 if rank!=3 or c>1000:return None,float(c),int(rank)
 pars=np.linalg.lstsq(A,y,rcond=None)[0]/scale
 return [float(pars[0]),0.,float(pars[1]),float(pars[2]),0.],float(c),int(rank)
auto=[v for v in views.values() if v['g']=='auto']; man=[v for v in views.values() if v['g']=='manual'];assert(len(man),len(auto))==(5,42)
near=[]
for a,b in itertools.product(auto,man):
 d=np.linalg.norm((a['T']@C-b['T']@C)[:3])*1000; R=a['T'][:3,:3].T@b['T'][:3,:3];deg=np.linalg.norm(cv2.Rodrigues(R)[0])*180/np.pi
 if d<=10. and deg<=3.:near.append([a['name'],b['name'],float(d),float(deg)])
point_rows=[];stats={};results={};bins={};ids={}
def append(t,k,k2,a): t.setdefault(k,{}).setdefault(k2,[]).append(a)
for v in views.values():
 name,g=v['name'],v['g'];score,res,bxy=metrics(v,None,True);rad=v['uv']-K[:2,2];r=np.linalg.norm(rad,axis=1)
 er=(res*rad).sum(axis=1)/r; et=(res[:,1]*rad[:,0]-res[:,0]*rad[:,1])/r
 stats[name]=dict(name=name,group=g,stamp=v['stamp'],source=v['source'],geometry_fp=v['fingerprint'],n=len(res),tilt=v['tilt'],all_points_rms=v['rms_original'],**score)
 rb=np.searchsorted([50.,100.,150.],r,side='right');quad=np.floor((np.arctan2(rad[:,1],rad[:,0])%(2*np.pi))/(np.pi/2)).astype(int)
 for key in sorted(set(zip(rb,quad))):
  sel=(rb==key[0])&(quad==key[1]); append(bins,g,str(int(key[0]))+'_'+str(int(key[1])),[name,float(np.mean(er[sel])),float(np.mean(et[sel])),int(np.sum(sel))])
 for i,id_ in enumerate(v['ids']):
  append(ids,g,str(id_),[name,float(bxy[i,0]),float(bxy[i,1]),1])
  point_rows.append([name,g,v['stamp'],int(id_),*v['uv'][i],*res[i],er[i],et[i],*bxy[i]])
for label,tr,te in [('manual_to_auto',man,auto),('auto_to_manual',auto,man)]:
 restricted={v[1 if label=='manual_to_auto' else 0] for v in near}; tr=[v for v in tr if v['name'] not in restricted]
 if len(tr)<3:results[label]=dict(status='insufficient',train=len(tr));continue
 params,cond,rank=train(tr);o=dict(condition=cond,rank=rank,source_names=[v['name'] for v in tr],test_names=[v['name'] for v in te],params=params)
 if params is None:o['status']='insufficient';results[label]=o;continue
 delta=[];oldr=[];newr=[];points=[];oldpoint=[]
 for v in te:
  n=v['name'];q,res,_=metrics(v,np.array(params));stats[n]['heldout_low_order']=q;oldr.append(stats[n]['rms']);newr.append(q['rms']);delta.append(q['rms']-stats[n]['rms']);points.append(q['p95']);oldpoint.append(stats[n]['p95'])
 o.update(status='computed',rms_baseline_mean=float(np.mean(oldr)),rms_loworder_mean=float(np.mean(newr)),rms_baseline_stations=summarize(oldr),rms_loworder_stations=summarize(newr),change=summarize(delta),stations_improved=sum(x<0 for x in delta),n=len(delta),baseline_p95_within_station=summarize(oldpoint),candidate_p95_within_station=summarize(points))
 results[label]=o
def rank(a):return np.argsort(np.argsort(a)).astype(float)
def aggr(grid):
 d={}
 for k in sorted(set(grid['manual']).union(grid['auto'])):
  z={};ns=[]
  for g in ['manual','auto']:
   v=grid[g].get(k,[]);ns.append(len(v));z[g]=dict(n_stations=len(v),n_measurements=sum(s[3] for s in v),mean=(np.mean([a[1:3] for a in v],axis=0).tolist() if v else None))
  z['supported']=min(ns)>=3
  if min(ns)>0:
   a,b=[np.asarray(z[g]['mean']) for g in ('manual','auto')];z['vector_dot']=float(a@b);z['dot_positive']=bool(a@b>0)
  d[k]=z
 return d
sp=aggr(bins);board=aggr(ids);tilt={}
for g in ['manual','auto']:
 S=[s for s in stats.values() if s['group']==g];theta=[s['tilt'] for s in S];rm=[s['rms'] for s in S]
 tilt[g]=dict(tilt=summarize(theta),baseline_rms=summarize(rm),spearman_tilt_rms=float(np.corrcoef(rank(theta),rank(rm))[0,1]))
 q=np.mean([s['rms'] for s in S]);print(g,tilt[g])
print('near',near,'len',len(point_rows))
for k,v in results.items(): print(k,'status',v.get('status'),'train',len(v.get('source_names',[])),'rms',v.get('rms_baseline_mean'),v.get('rms_loworder_mean'),'improved',v.get('stations_improved'),v.get('n'),'pars',v.get('params'),'cond',v.get('condition'))
for label,grp in [('image',sp),('id',board)]:
 zz=[v for v in grp.values() if v['supported']];print(label,'supported',len(zz),'agree',sum(v['dot_positive'] for v in zz),'coordinate corr',[float(np.corrcoef([q['manual']['mean'][i] for q in zz],[q['auto']['mean'][i] for q in zz])[0,1]) for i in (0,1)])
with (out/'points.csv').open('x',newline='') as f:
 w=csv.writer(f);w.writerow(['station','group','stamp_ns','id','u_px','v_px','dx_px','dy_px','radial_px','tangent_px','board_dx_mm','board_dy_mm']);w.writerows(point_rows)
with (out/'results.json').open('x') as f:json.dump(dict(plan_sha256=plan_sha,sources=sources,stations=stats,held_out_results=results,tilt=tilt,near_repeat_cross_groups=near,sensor_bins=sp,board_ids=board,runtime_sec=time.monotonic()-start,cpu_sec=time.process_time()-cpu0,opencv=cv2.__version__),f,ensure_ascii=False,indent=2,allow_nan=False)
