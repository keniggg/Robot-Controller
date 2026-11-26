"""Compute a sufficient whole-path tracking budget at the original clearance requirement; no changes to the primary envelope."""
import numpy as np
from recover import D,T,csvwrite,dump,jsonread,sha
def main():
    name='SMALL_CORRECTION';path=D/'collision_analysis'/('path_robust_'+name);grid=D/'collision_analysis'/('path_grid2_'+name)
    z=np.load(D/'error_sets/sets.npz'); E=z['e6'];r=np.array(jsonread(T/'candidate_trajectories/error_bounds.json')['radii'][:6])
    s=jsonread(path/'summary.json'); path_r=np.array(s['joint_radius_m']); assert np.all(path_r>=r); r=path_r
    with np.load(path/'coverage_map.npz') as c:h=c['halfstep_original_curve_m'];ts=c['nominal_time_s'];phase=c['phase']
    with np.load(grid/'nominal_each_2ms.npz') as v: nominal=v['distance_m'][:,:2]
    rounding=1e-8
    b=np.minimum(nominal[:,0]-h-rounding,(nominal[:,1]-2*h-rounding)/2)
    idx=int(np.argmin(b));worst=float(b[idx]);rho=abs(E)@r;mx=np.maximum(abs(z['lo']),abs(z['hi']));rbox=mx@r
    assert worst>0 and rbox>worst
    alpha=worst/rbox
    # Strict inequality for positive geometric separation. Actual direct FCL checks may pass outside it.
    # Include zero when defining the homothetic envelope, so it represents bounds valid in either direction of shrinkage.
    a=np.minimum(0,z['lo'])*alpha;bmax=np.maximum(0,z['hi'])*alpha
    in_small=np.all((E>a-1e-15)&(E<bmax+1e-15),axis=1)&(rho<worst)
    csvwrite(D/'error_sets/sufficient_path_budget.csv',['joint','motion_radius_m_per_rad','original_signed_min_rad','original_signed_max_rad','sufficient_lower_limit_rad','sufficient_upper_limit_rad'],[[j+1,r[j],z['lo'][j],z['hi'][j],a[j],bmax[j]] for j in range(6)])
    dump(D/'results/tracking_budget.json',dict(candidate=name,kind='sufficient geometric inequality only; does not replace historical sets or give motion permission',weighted_absolute_sum='sum_i R_i * abs(e_i) < budget_m; robot/environment and self clearance use factors 1 and 2',radii_m=r.tolist(),worst_reference_index=idx,elapsed_s=float(ts[idx]),phase=str(phase[idx]),budget_m=worst,uniform_joint_box_zero_inclusive_scale_strictly_less_than=float(alpha),box_displacement_upper_m=float(rbox),historical_rho_max_m=float(rho.max()),observed_rows_meeting_scalar_sufficient_condition=int((rho<worst).sum()),observed_rows_meeting_scaled_coordinate_bounds_and_strict_weighted_condition=int(in_small.sum()),historical_total=len(E),roundoff_m=rounding,sources=[{'path':str(p.relative_to(D)),'sha256':sha(p)} for p in (grid/'nominal_each_2ms.npz',path/'coverage_map.npz',D/'error_sets/sets.npz')],actual_worst_error_state_unknown_on_revised_trajectory=True))
    print(worst,alpha,int((rho<worst).sum()),int(in_small.sum()))
if __name__=='__main__':main()
