"""Independent check of cumulative relative angles and range using archived photos only."""
import json,hashlib
from pathlib import Path
import numpy as np
out=Path(__file__).parent
prior=json.loads(Path('/tmp/gen5_after_recenter_latest_vs_origin.json').read_bytes())
point=np.array([.09,.0675,0,1])
def rows(s):
    p=Path(prior[s])/'station_frames.json'; raw=p.read_bytes(); digest=hashlib.sha256(raw).hexdigest()
    assert digest==prior['sources_sha256'][s+'_frames']
    data=json.loads(raw);return data,str(p),digest
def angle(r):
    vec=np.stack([r[...,2,1]-r[...,1,2],r[...,0,2]-r[...,2,0],r[...,1,0]-r[...,0,1]],-1)
    return np.rad2deg(np.arctan2(np.linalg.norm(vec,axis=-1),np.trace(r,axis1=-2,axis2=-1)-1))
def stats(x):return dict(zip(('min','p05','median','p95','max'),[float(k) for k in np.percentile(x,[0,5,50,95,100])]))
A,fa,ha=rows('first');B,fb,hb=rows('second')
rr=[np.array([x['T_camera_board'] for x in a])[:,:3,:3] for a in (A,B)];cc=[np.array([x['T_base_camera'] for x in a])[:,:3,:3] for a in (A,B)]
q=[np.array([x['q_rad'][:6] for x in a]) for a in (A,B)];assert max(np.ptp(u,axis=0).max() for u in q)==0
c=[np.array([np.array(x['T_base_board'])@point for x in a])[:,:3] for a in (A,B)]
n=np.array([np.array(x['T_base_board'])[:3,2] for x in A])
d=c[1][None,:,:]-c[0][:,None,:]
vis=rr[0][:,None,:,:]@rr[1][None,:,:,:].swapaxes(-2,-1); fk=cc[0][:,None,:,:].swapaxes(-2,-1)@cc[1][None,:,:,:]
V,F=angle(vis),angle(fk)
sup=dict(rgb=stats(V),fk=stats(F),rgb_minus_fk=stats(V-F),center=stats(np.linalg.norm(d,axis=2)*1000),normal=stats(np.abs(np.einsum('ijk,ik->ij',d,n))*1000),station_angular_spreads=[stats(angle(v[:,None,:,:]@v[None,:,:,:].swapaxes(-2,-1))) for v in rr],sources_sha256={fa:ha,fb:hb},ranges_ns=[[z[0]['stamp_ns'],z[-1]['stamp_ns']] for z in (A,B)],q_delta_degrees=np.rad2deg(q[1][0]-q[0][0]).tolist())
grid=np.array([[x,y,0,1] for x in (0,.09,.18) for y in (0,.0675,.135)])
grid_base=[np.array([(np.array(r['T_base_board'])@grid.T).T[:,:3] for r in st]) for st in (A,B)]
grid_delta=grid_base[1][None,:,:,:]-grid_base[0][:,None,:,:]
sup['nine_point_normal']=stats(np.abs(np.einsum('ijmk,ik->ijm',grid_delta,n)).max(axis=2)*1000)
assert abs(sup['center']['median']-prior['results']['deployed']['center_shift_mm']['median'])<1e-5
assert abs(sup['nine_point_normal']['median']-prior['results']['deployed']['normal_displacement_mm']['median'])<1e-5
assert abs(sup['rgb']['median']-prior['results']['deployed']['rgb_motion_rotation_deg']['median'])<1e-5
with (out/'cumulative.json').open('x') as f:json.dump(sup,f,indent=2)
print(sup)
