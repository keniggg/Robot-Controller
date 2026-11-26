"""Independent dense readback and finite-difference checks against analytic rate bounds."""
import csv
from pathlib import Path
import json
import numpy as np
from design_core import D,BASE,data,read,sha,save
def main():
    old,phase,t,E,st,A,B=data();reg=read(D/'candidate_paths/legs.json')['candidates'];hi=36091;lo=31681;dt=.002;summary={}
    caps=np.array(read(BASE/'receipt.json')['joint_velocity_limit_rad_s']);acs=np.array(read(BASE/'receipt.json')['joint_acceleration_limit_rad_s2'])
    with (D/'results/design_analytic_limits.csv').open() as f:rate=list(csv.DictReader(f))
    with (D/'results/design_segment_indices.csv').open() as f:segs=list(csv.DictReader(f))
    for k,r in reg.items():
        path=D/r['trajectory_path'];assert sha(path)==r['trajectory_sha256']
        z=np.load(path);q=z['ref'];v=z['v_ref'];a=z['a_ref'];j=z['jerk_ref'];r0=r['start_index'];r1=r['end_index']
        assert np.isfinite(np.concatenate((q,v,a,j))).all() and q[:lo].tobytes()==old[:lo].tobytes() and q[r1:].tobytes()==old[hi:].tobytes()
        assert np.all(q[:,6:]==[-.025,.025]) and np.all(v[:,6:]==0) and np.all(a[:,6:]==0) and np.all(j[:,6:]==0)
        assert np.array_equal(z['t_s'],np.arange(len(q))*dt)
        seg=[s for s in segs if s['candidate']==k];mr=[x for x in rate if x['candidate']==k and int(x['begin_index'])>=lo]
        mx=lambda col:max(float(x[col]) for x in mr)
        errv4=0.;erra4=0.;errj4=0.;num=0;jerkjumps=[]
        for s in seg:
            il=int(s['start']);ir=int(s['end_including_shared_knot']);ids=np.arange(il+2,ir-1)
            # Symmetric five-point differentiation is exact for quartic polynomials:
            # v via q has only the known quintic truncation term dt^4*q(5)/30.
            dv=(-q[ids+2]+8*q[ids+1]-8*q[ids-1]+q[ids-2])/(12*dt)
            da=(-v[ids+2]+8*v[ids+1]-8*v[ids-1]+v[ids-2])/(12*dt)
            dj=(-a[ids+2]+8*a[ids+1]-8*a[ids-1]+a[ids-2])/(12*dt)
            delta=q[ir]-q[il];T=(ir-il)*dt; fifth=720*delta/T**5
            assert np.max(abs((dv-v[ids])+dt**4*fifth/30))<1.0e-11
            assert np.max(abs(da-a[ids]))<1.e-10 and np.max(abs(dj-j[ids]))<1.e-9
            num+=len(ids);errv4=max(errv4,float(np.max(abs(dv-v[ids]))));erra4=max(erra4,float(np.max(abs(da-a[ids]))));errj4=max(errj4,float(np.max(abs(dj-j[ids]))))
            assert np.all(a[il]==0) and np.all(v[il]==0) and np.all(a[ir]==0) and np.all(v[ir]==0)
            jerkjumps.append(dict(end_row=ir,left_jerk_rad_s3=(60*delta[:6]/T**3).tolist(),right_jerk_rad_s3=j[ir,:6].tolist(),max_component_jump_rad_s3=float(np.max(abs(60*delta/T**3-j[ir])))))
        assert np.max(np.abs(np.diff(q[:,:6],axis=0)/dt)-caps)<=1e-9
        assert np.max(np.abs(np.diff(q[:,:6],n=2,axis=0)/dt**2)-acs)<=1e-6
        summary[k]=dict(dense_readback_rows=len(q),changed_rows=r1-r0,whole_duration_s=z['t_s'][-1],transfer_duration_s=r['path_time_s'],transfer_length_rad=r['transfer_arc_length_rad'],whole_length_rad=r['whole_arc_length_rad'],whole_max_v=float(np.max(abs(v))),whole_max_a=float(np.max(abs(a))),whole_max_jerk=float(np.max(abs(j))),transfer_max_v=mx('vmax_rad_s'),transfer_max_a=mx('amax_rad_s2'),transfer_max_jerk=mx('jerkmax_rad_s3'),independent_stencil_rows=num,stencil_v_error_max=errv4,stencil_a_error_max=erra4,stencil_jerk_error_max=errj4,verified_C2_at_every_knot=True,one_sided_jerks=jerkjumps)
        if k=='C':
            u=np.arange(hi-lo)/(hi-lo);T=(hi-lo)*dt;delta=B-A
            for key,scale,fac in [('v_ref',2,30*u**2*(1-u)**2/T),('a_ref',4,60*u*(1-u)*(1-2*u)/T**2),('jerk_ref',8,(60-360*u+360*u**2)/T**3)]:
                assert np.max(abs(z[key][lo:r1:2,:6]*scale-fac[:,None]*delta))<1e-13
            assert r['shared_geometric_witness_new_row']==36223 and np.array_equal(q[36223],old[33952])
            summary[k].update(exact_spatial_witness_row=36223,parent_row=33952,rate_ratios=[.5,.25,.125],original_parent_samples_recovered_exactly=hi-lo)
    save(D/'results/design_validation.json',summary)
if __name__=='__main__':main()