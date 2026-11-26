"""Two-dimensional frozen-corner analysis only; no handeye or robot fitting."""
import os,sys,json,hashlib,math,io,time
from pathlib import Path
os.environ['OPENBLAS_NUM_THREADS']='1';os.environ['OMP_NUM_THREADS']='1'
def no_network(e,a):
    if e in ('socket.connect','socket.bind','socket.sendto'):raise RuntimeError('offline only')
sys.addaudithook(no_network)
import numpy as np
import rosbag
P=Path(__file__).resolve().parent
S=P.parent/'handeye_external_wide_rotation_20261124_a01'
M=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance')
PRE='handeye_wide_rotation_20261124T033226347992Z'
def read(p):return json.loads(Path(p).read_text())
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def save(n,v):
    with (P/n).open('x') as f:json.dump(v,f,indent=2,allow_nan=False)
def require(x,s):
    if not x:raise ValueError(s)
def stats(a):return dict(rms=float(np.sqrt(np.mean(np.square(a)))),max=float(np.max(a)))
def procrustes(p,q):
    pm=p.mean(axis=0);qm=q.mean(axis=0);a=p-pm;z=q-qm;u,s,vt=np.linalg.svd(a.T@z);D=np.diag([1.,np.linalg.det(u@vt)]);Rrow=u@D@vt;scale=float(np.trace(np.diag(s)@D)/np.sum(a*a));R=Rrow.T;fit=scale*a@Rrow+qm;err=np.linalg.norm(fit-q,axis=1)
    return dict(angle_signed_uv_deg=float(np.degrees(np.arctan2(R[1,0],R[0,0]))),isotropic_scale=scale,source_centroid=pm.tolist(),destination_centroid=qm.tolist(),residual_px=stats(err))
def normalize(x):
    c=x.mean(axis=0);s=np.sqrt(2)/np.sqrt(np.mean(np.sum((x-c)**2,axis=1)));T=np.array([[s,0,-s*c[0]],[0,s,-s*c[1]],[0,0,1.]])
    return (x-c)*s,T
def homography(p,q):
    a,Tp=normalize(p);z,Tq=normalize(q);A=[]
    for (x,y),(u,v) in zip(a,z):A.extend([[-x,-y,-1,0,0,0,u*x,u*y,u],[0,0,0,-x,-y,-1,v*x,v*y,v]])
    _,ss,vt=np.linalg.svd(np.asarray(A),full_matrices=False);H=np.linalg.inv(Tq)@vt[-1].reshape(3,3)@Tp;H/=H[2,2];out=np.c_[p,np.ones(len(p))]@H.T;out=out[:,:2]/out[:,2,None]
    return H,dict(residual_px=stats(np.linalg.norm(out-q,axis=1)),dlt_singular_values=ss.tolist())
def local_angle(H,xy):
    x,y=xy;w=H[2,0]*x+H[2,1]*y+H[2,2];u=(H[0]@[x,y,1])/w;v=(H[1]@[x,y,1])/w;J=np.array([[H[0,0]-u*H[2,0],H[0,1]-u*H[2,1]],[H[1,0]-v*H[2,0],H[1,1]-v*H[2,1]]])/w;require(np.linalg.det(J)>0,'homography orientation reversal');U,s,Vt=np.linalg.svd(J);R=U@Vt
    return dict(angle_signed_uv_deg=float(np.degrees(np.arctan2(R[1,0],R[0,0]))),jacobian=J.tolist(),singular_values=s.tolist(),anisotropy_ratio=float(s[0]/s[-1]))
def sdk_before(d,ns):
    entries=[]
    with rosbag.Bag(str(d/'evidence.bag')) as bag:
        for _,msg,_ in bag.read_messages(topics=['/alicia_d/sdk_command']):
            stamp=msg.header.stamp.to_nsec()
            if stamp<=ns:
                require(msg.header.frame_id=='sdk_transmitted','wrong SDK provenance');z=dict(zip(msg.name,msg.position));buf=io.BytesIO();msg.serialize(buf);entries.append(dict(stamp_ns=stamp,q_rad=[z['Joint%d'%k] for k in range(1,7)],frame_id=msg.header.frame_id,serialized_sha256=hashlib.sha256(buf.getvalue()).hexdigest()))
    require(entries,'no SDK write record before target stamp');return max(entries,key=lambda x:x['stamp_ns'])

def main():
    baseline=read(S/'batch_initial_baseline.json');last=read(S/'station_10.json');final=read(S/'FINAL_EXTERNAL_RESULT.json');a={i:p for i,p in zip(baseline['corner_ids'],baseline['source_uv'])};z={i:p for i,p in zip(last['corner_ids'],last['source_uv'])};ids=sorted(set(a)&set(z));require(len(ids)>=35 and min(ids)>=0 and max(ids)<88,'corner ID contract');xyz={i:((i%11+1)*.015,(i//11+1)*.015) for i in ids}
    groups={'full_board':ids,'center_middle_half':[i for i in ids if .045-1e-12<=xyz[i][0]<=.135+1e-12 and .03375<=xyz[i][1]<=.10125]}
    for sx in (0,1):
        for sy in (0,1):groups['board_x%s_y%s'%('low' if sx==0 else 'high','low' if sy==0 else 'high')]=[i for i in ids if (xyz[i][0]<=.09+1e-12)==(sx==0) and (xyz[i][1]<.0675)==(sy==0)]
    fk=final['rows'][-1]['relative_to_batch_initial_baseline']['deployed']['fk_camera_rotation_deg'];pnp=final['rows'][-1]['rgb_board_derived_camera_rotation_deg']
    save('FROZEN_ANALYSIS_PLAN.json',dict(source_files={str(p):sha(p) for p in (S/'batch_initial_baseline.json',S/'station_10.json',S/'FINAL_EXTERNAL_RESULT.json',Path(__file__))},shared_ids=ids,regions=groups,method='All common corner IDs, no outlier removal. 2D similarity Procrustes and normalized DLT homography, polar rotation of Jacobian at each region mean. Image coordinates u right/v down; positive angle is image clockwise. Compare magnitude to FK, not assert 2D equals 3D.',board_coordinate_rule='ID row-major 11 columns, x=(ID%11+1)*.015m, y=(ID//11+1)*.015m; 12x9 square Charuco geometry unchanged',fit_calls_handeye=0,device_commands=0))
    A=np.asarray([a[i] for i in ids]);B=np.asarray([z[i] for i in ids]);Hfull,_=homography(A,B);results={}
    for name,ind in groups.items():
        require(len(ind)>=8,'insufficient region corners');p=np.asarray([a[i] for i in ind]);q=np.asarray([z[i] for i in ind]);pr=procrustes(p,q);H,hd=homography(p,q);lr=local_angle(H,p.mean(axis=0));gr=local_angle(Hfull,p.mean(axis=0));results[name]=dict(n=len(ind),ids=ind,procrustes=pr,local_homography=dict(hd,H=H.tolist(),**lr),full_homography_at_region=gr)
        for method in ('procrustes','local_homography','full_homography_at_region'):
            results[name][method]['abs_angle_minus_FK_deg']=abs(results[name][method]['angle_signed_uv_deg'])-fk
            results[name][method]['abs_angle_minus_PnP_deg']=abs(results[name][method]['angle_signed_uv_deg'])-pnp
    first_dir=M/(PRE+'_s01_j6');last_dir=M/(PRE+'_s10_j6');s0=sdk_before(first_dir,baseline['accepted_stamp_ns']);s1=sdk_before(last_dir,last['accepted_stamp_ns']);sdk=np.degrees(np.asarray(s1['q_rad'])-s0['q_rad']);accepted=np.degrees(np.asarray(last['q_rad'])-baseline['q_rad']);event_targets=[]
    for n in range(1,11):
        f=M/(PRE+'_s%02d_j6'%n)/'events.jsonl';commands=[json.loads(l) for l in f.read_text().splitlines() if json.loads(l)['event']=='command'];require(len(commands)==1,'command identity');e=commands[0];event_targets.append(dict(step=n,command_stamp_ns=e['command_stamp_ns'],target_rad=e['target_rad'][:6],expected_wire_words=e['expected_wire_words'],events_sha256=sha(f)))
    driver=ROOT=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/src/real-arm/alicia_d_driver/src/alicia_d_driver_node.cpp')
    result=dict(regions=results,comparison=dict(fk_rotation_deg=fk,pnp_rotation_deg=pnp,pnp_minus_fk_deg=pnp-fk),sdk_observations=dict(initial=s0,final=s1,sdk_committed_target_delta_deg=sdk.tolist(),accepted_feedback_delta_deg=accepted.tolist(),target_delta_minus_feedback_delta_deg=(sdk-accepted).tolist(),final_target_minus_feedback_deg=np.degrees(np.asarray(s1['q_rad'])-last['q_rad']).tolist(),event_targets=event_targets,driver_source=str(driver),driver_source_sha256=sha(driver),driver_code_evidence='Current source2399-2433: publish sdk_command with sdk_transmitted after write_raw_frame true; archive topic is write provenance, not motor-arrival proof. Current source was only read, not relaunched or reconstructed.',last_sdk_stamp_age_to_passive_ns=last['accepted_stamp_ns']-s1['stamp_ns']),limitations=['2D similarity angle conflates perspective, camera tilt, anisotropic scale and residual lens/image geometry.','Local homography Jacobian polar angle is plane-local image rotation, not exact 3D camera angle.','Quadrant/local estimates have fewer corners and correlated detection errors; ranges are not confidence intervals.','SDK command targets are successful software-write provenance, not measured motor/camera motion.','No handeye, joint zero, URDF or PID fit or parameter modification.'],fit_calls_handeye=0)
    save('RESULTS.json',result)
    for name,r in results.items():print(name,r['n'],[(k,round(r[k]['angle_signed_uv_deg'],6),round(r[k]['abs_angle_minus_FK_deg'],6)) for k in ('procrustes','local_homography','full_homography_at_region')])
    print('SDK_DELTA',sdk.tolist(),'ACCEPTED',accepted.tolist())
if __name__=='__main__':main()
