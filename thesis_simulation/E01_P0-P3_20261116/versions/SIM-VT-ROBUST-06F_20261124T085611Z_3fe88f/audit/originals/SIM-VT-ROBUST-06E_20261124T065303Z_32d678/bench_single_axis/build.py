"""Recreate the original J1 quintic and qualify its scope on all archived stop paths."""
from pathlib import Path
import sys,importlib.util, shutil
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'controller_integration'))
from source06e import *
def main():
    orig=read(source(A,'bench_trajectory/bench_path_manifest.json'))
    eq=read(source(C,'equilibrium/bound_candidate.json'));bound=read(source(C,'geometry_binding/binding.json'))
    dom=read(source(C,'geometry_binding/local_safe_domain.json'));lim=read(source(P,'configs/planning_limit_provenance.json'))
    path=C/'equilibrium_search/bench_path.npz';assert digest(source(C,'equilibrium_search/bench_path.npz'))==bound['path_hash']
    q=np.array(eq['reference_q8']);qactual=np.array(eq['q8'])
    spec=importlib.util.spec_from_file_location('frozen_j1',source(A,'bench_trajectory/path_design.py'))
    design=importlib.util.module_from_spec(spec);spec.loader.exec_module(design)
    cols=lambda key:np.array([r[key] for r in lim['axes'][:6]])
    amplitude=np.zeros(8);amplitude[0]=orig['amplitude_rad']
    v,a,j=map(cols,['planning_v_max','planning_a_max','research_jerk_limit'])
    recalc,nlegs=design.interpolate(q,amplitude,v,a,j,orig['hold_ticks_at_each_end'])
    normal,refs,states,boxes,normbox=graph()
    with np.load(path) as z:
        times=z['t_s'];assert recalc.tobytes()==z['ref'].tobytes()==refs.tobytes()
    assert times.tobytes()==(np.arange(247)*.002).tobytes()
    # Preserve the original trajectory hash. New CSV adds measured-from-graph feedback and reference stage.
    candidate=ROOT/'bench_single_axis/bench_path.npz'
    with path.open('rb') as src,candidate.open('xb') as dst:shutil.copyfileobj(src,dst)
    assert digest(candidate)==bound['path_hash']
    initial=source(C,'equilibrium/new_initial_108.npy')
    with initial.open('rb') as src,(ROOT/'bench_single_axis/new_initial_108.npy').open('xb') as dst:shutil.copyfileobj(src,dst)
    iv=np.load(initial)
    assert iv.size==108 and hashlib.sha256(iv.tobytes()).hexdigest()==bound['source_state_hash']
    assert (refs[:,1:]==refs[0,1:]).all() and np.array_equal(refs[0],refs[-1])
    assert np.all((refs>=np.array(eq['reference_range'])[:,0])&(refs<=np.array(eq['reference_range'])[:,1]))
    assert (normbox[...,0]>=dom['lower']).all() and (normbox[...,1]<=dom['upper']).all()
    assert (boxes[...,0]>=dom['lower']).all() and (boxes[...,1]<=dom['upper']).all()
    assert len(nlegs)==3
    d=[1]+list(1+np.cumsum(nlegs));derivatives=[]
    for i in range(3):
        diff=abs(refs[d[i+1],0]-refs[d[i],0]);t=(d[i+1]-d[i])*.002
        peak=[1.875*diff/t,(10/np.sqrt(3))*diff/(t*t),60*diff/(t**3)]
        assert all(n<=threshold for n,threshold in zip(peak,[v[0],a[0],j[0]]))
        derivatives.append(dict(first=int(d[i]),last=int(d[i+1]),peaks_frozen_v_a_jerk=peak,limits=[v[0],a[0],j[0]]))
    baseline=states[0,:247]
    # Physical interpretation is conditional on the frozen native single initialization.
    # Both streams share initial state and seven constant command channels, differing only in J1 input.
    assert np.array_equal(normal[0],baseline[0]) and np.all(refs[:,1:]==refs[0,1:])
    labels=['initial_hold' if i<=1 else 'positive' if i<=d[1] else 'reverse' if i<=d[2] else 'return' if i<=d[3] else 'final_hold' for i in range(247)]
    traj=[]
    for i,stage in enumerate(labels):
        r=dict(index=i,t_s=times[i],stage=stage,j1_reference_relative_rad=refs[i,0]-q[0],j1_feedback_relative_rad=normal[i,0]-qactual[0])
        r.update({f'reference_{axis+1}':value for axis,value in enumerate(refs[i])})
        r.update({f'feedback_{axis+1}':value for axis,value in enumerate(normal[i,:8])})
        r.update({f'feedback_velocity_{axis+1}':value for axis,value in enumerate(normal[i,8:16])})
        r.update(arm_speed_max_rad_s=max(abs(normal[i,8:14])),coupling_residual_m=normal[i,6]+normal[i,7],
           left_displacement_vs_constant_j1_m=normal[i,6]-baseline[i,6],right_displacement_vs_constant_j1_m=normal[i,7]-baseline[i,7])
        traj.append(r)
    csvtable('bench_single_axis/single_axis_trajectory.csv',traj)
    stop=[]
    for i in range(247):
        full=states[i];q0=full[0,:8];frozen=refs[i]
        stop.append(dict(index=i,source_sim_s=times[i],j1_cmd_delta_rad=frozen[0]-q[0],max_checked_hold_boundaries=447,
           j1_min_relative_rad=float(boxes[i,:,0,0].min()-qactual[0]),j1_max_relative_rad=float(boxes[i,:,0,1].max()-qactual[0]),
           j1_max_abs_extra_after_freeze_rad=float(abs(full[:,0]-q0[0]).max()),
           last_arm_max_abs_speed_rad_s=float(abs(full[-1,8:14]).max()),
           max_left_drift_after_freeze_m=float(abs(full[:,6]-q0[6]).max()),max_right_drift_after_freeze_m=float(abs(full[:,7]-q0[7]).max()),
           max_linkage_residual_m=float(abs(full[:,6]+full[:,7]).max()),max_common_speed_m_s=float(abs((full[:,14]+full[:,15])*.5).max()),
           max_differential_speed_m_s=float(abs((full[:,15]-full[:,14])*.5).max()),certified_domain_clearance_m=bound['continuous_lower_m']))
    csvtable('bench_single_axis/stop_envelope_by_reference.csv',stop)
    stamp('bench_single_axis/trajectory_design.json',dict(model=bound['model_hash'],scene=bound['scene_hash'],path=bound['path_hash'],
       state=bound['source_state_hash'],equilibrium=bound['equilibrium_hash'],reference=refs[0].tolist(),
       actual_initial_q=normal[0,:8].tolist(),source_limits_sha256=digest(source(P,'configs/planning_limit_provenance.json')),
       reconstructed_quintic_and_time_bitwise_equal=True,full_reference_rows=247,varying_reference_axis='J1 only',original_finger_reference_m=q[6:].tolist(),
       range_origin='re-derived source path reproduced bitwise, full finite stop graph incl 447 held edges each, admissibility independently requires terminal scope',
       j1_reference_relative_rad=[float((refs[:,0]-q[0]).min()),float((refs[:,0]-q[0]).max())],sampled_hold_count=[2,2],leg_bounds=derivatives,
       normal_joint_q_range=np.array([normal[:,:8].min(axis=0),normal[:,:8].max(axis=0)]).T.tolist(),
       normal_fixed_j1_counterfactual_q_max_abs_delta=(abs(normal[:,:8]-baseline[:,:8]).max(axis=0)).tolist(),
       normal_fixed_j1_counterfactual_v_max_abs_delta=(abs(normal[:,8:16]-baseline[:,8:16]).max(axis=0)).tolist(),
       peak_finger_joint_speed_m_s=abs(normal[:,14:16]).max(axis=0).tolist(),
       worst_freeze_finger_drift_m=[max(r[key] for r in stop) for key in ['max_left_drift_after_freeze_m','max_right_drift_after_freeze_m']],
       all_native_graph_states_in_domain=True,all_continuous_geometry_pairs=85,certified_domain_clearance_m=bound['continuous_lower_m'],
       physically_executed_rows=0,native_steps=0,control_dispatch=0,independent_trials=0))
    print('247 source references bitwise reconstructed; 247x447 stop limits checked')
if __name__=='__main__':main()
