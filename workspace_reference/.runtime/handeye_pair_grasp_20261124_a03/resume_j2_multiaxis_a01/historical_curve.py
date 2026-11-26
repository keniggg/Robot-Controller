"""Evaluate bagged splines against today's board. No ROS initialization or device IO."""
import sys,io,json,hashlib,numpy as np
import analyze as a
import rosbag
from alicia_flexible_grasp.robot.observation_path_guard import segment_coefficients,_derivative_bound
p=a.geometry_file.parent.parent.parent/'grasp_records/20261124T070837.039727Z_84bbbd4570ae41a4a78f76cc45b73162/keyframes.bag'
topic='/alicia_controller/follow_joint_trajectory/goal'
with rosbag.Bag(str(p)) as bag:
    rows=list(bag.read_messages(topics=[topic]))
assert len(rows)==1
msg=rows[0][1];traj=msg.goal.trajectory
assert traj.joint_names==['Joint%d'%i for i in range(1,7)]
minv=np.full(3,np.inf);pointmin=np.full(3,np.inf);worst={};N=0
for i,(p0,p1) in enumerate(zip(traj.points,traj.points[1:])):
    dt=p1.time_from_start.to_sec()-p0.time_from_start.to_sec()
    c=segment_coefficients(p0,p1,dt,6);der=_derivative_bound(c,0.,1.)
    n=max(1,int(np.ceil(np.degrees(sum(der))/.025)));N+=n;half=der/(2*n)
    for j in range(0,n,160):
        s=(np.arange(j,min(j+160,n))+.5)/n
        q=s[:,None]**np.arange(6)@c.T
        bound=a.values(q,half);sample=a.values(q)
        for k,name in enumerate(['edge','depth','clearance']):
            idx=sample[:,k].argmin()
            if sample[idx,k]<pointmin[k]:
                pointmin[k]=sample[idx,k]
                worst[name]=dict(segment=i,t_from_historical_start=p0.time_from_start.to_sec()+dt*s[idx],q_deg=np.degrees(q[idx]).tolist(),pointwise_px_mm_mm=sample[idx].tolist())
        minv=np.minimum(minv,bound.min(axis=0))
buf=io.BytesIO();msg.serialize(buf)
out=dict(bag=str(p),topic=topic,serialized_action_goal_sha256=hashlib.sha256(buf.getvalue()).hexdigest(),id=msg.goal_id.id,historical_received_at=rows[0][2].to_nsec(),waypoints=len(traj.points),source_time_from_start_interval_sec=[traj.points[0].time_from_start.to_sec(),traj.points[-1].time_from_start.to_sec()],historical_initial_v_current_mm_rad=None,source_q_differences_to_current_deg=np.degrees(np.array(traj.points[0].positions)-a.q0).tolist(),actual_published_goal_path_tolerances=[dict(name=t.name,position=t.position) for t in msg.goal.path_tolerance],full_commanded_spline_intervals=N,continuous_lower_px_depth_mm_cad_mm=minv.tolist(),evaluated_minima_px_mm_mm=pointmin.tolist(),pointwise_witnesses=worst,scope='Archived commanded spline projected into current 3D board, excludes motion bridging from current setup and excludes any real execution')
a.save('historical_commanded_geometry.json',out);print(json.dumps(out,indent=2))
