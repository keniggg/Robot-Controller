"""Cross-check every nominal command and its physical box against point evaluations."""
import itertools,json
import numpy as np
import analyze as a
import one_axis as r

import sys
source=a.here/(sys.argv[1] if len(sys.argv)>1 else 'closest_robust_candidate.json')
route=json.loads(source.read_bytes())
last=a.q0.copy();vertices=np.array(list(itertools.product([0.,1.],repeat=6)))
rng=np.random.RandomState(9674)
M=np.vstack([vertices,rng.random_sample((128,6)),np.full((1,6),.5)])
slack=np.full(3,np.inf);actual=np.full(3,np.inf);nearinitial=np.inf
reported=np.full(3,np.inf);limits=True
for k,d in enumerate(route['steps']):
    nxt=np.radians(d['q_deg']);j=d['joint']-1;inc=d['delta']
    expected=last.copy();expected[j]+=inc*r.unit
    assert np.allclose(nxt,expected,rtol=0,atol=1e-13)
    assert 2<=abs(inc)<=22
    lo=last-np.radians(.4);hi=last+np.radians(.4)
    lo[j]=last[j]-np.radians(.5 if inc>0 else 4.8)
    hi[j]=last[j]+np.radians(4.8 if inc>0 else .5)
    assert min((lo-r.lo).min(),(r.hi-hi).min())>=0
    checked=a.values(lo+M*(hi-lo)).min(axis=0)
    claimed=np.array(d['lower_px_mm_mm'])
    assert np.allclose(claimed,r.step_bounds(last,j,np.sign(inc)),rtol=0,atol=1e-7)
    assert np.min(checked-claimed)>=-1e-7 and np.min(claimed-[20.,120.,20.])>=0
    slack=np.minimum(slack,checked-claimed);actual=np.minimum(actual,checked);reported=np.minimum(reported,claimed)
    nearinitial=min(nearinitial,float(np.max(abs(np.degrees(nxt-a.qa)))))
    last=nxt
limits=np.array([20.,120.,20.])
assert np.allclose(np.degrees(last),(route['terminal']['q_deg'] if 'terminal' in route else route['q_deg']),rtol=0,atol=1e-12)
assert np.allclose(reported,route['lower_px_mm_mm'],rtol=0,atol=1e-7)
# Independent witness: four-corner images at all 64 held-axis cube vertices.
held=a.qb+np.radians(.4)*(2*vertices-1)
v=a.values(held);idx=np.argmin(v[:,0]);n=np.linalg.norm
def optical_pose(q):return a.fk(q)@a.X
C=optical_pose(last); ref=optical_pose(a.qb)
relative=np.linalg.inv(ref)@C
toolcam_error=dict(position_mm=1000*n(relative[:3,3]),orientation_deg=np.degrees(np.arccos(np.clip((np.trace(relative[:3,:3])-1)/2,-1,1))))
archive_replay_error=max(np.max(abs(a.fk(row['q_rad'][:6])@a.mount-np.array(row['T_base_camera']))) for row in a.board['rows'])
out=dict(start_station=str(a.archive),stored_board_poses=len(a.br),source_sha256=a.sha(a.archive.read_bytes()),candidate_sha256=a.sha(source.read_bytes()),steps=len(route['steps']),validation_joint_samples=int(len(route['steps'])*len(M)),sampled_pointwise_overall_min_px_mm_mm=actual.tolist(),conservative_box_min_px_mm_mm=reported.tolist(),per_step_min_verification_slack_px_mm_mm=slack.tolist(),nominal_trajectory_nearest_measurement_initial_pose_max_abs_deg=nearinitial,terminal_camera_difference_from_failure=toolcam_error,exact_endpoint_held_box_witness=dict(delta_deg=np.degrees(held[idx]-a.qb).tolist(),pointwise_edge_px_depth_mm_clearance_mm=v[idx].tolist()),base_camera_matrix_max_diff_from_saved_raw=archive_replay_error)
a.save('verification.json' if source.stem=='closest_robust_candidate' else 'verification_'+source.stem+'.json',out)
print(json.dumps(out,indent=2))
