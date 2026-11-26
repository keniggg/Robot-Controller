import numpy as np,json,rosbag,yaml
import analyze as a
from alicia_flexible_grasp.robot.observation_path_guard import ObservationSupportBox,observation_tracking_error_bounds
from alicia_flexible_grasp.grasp.gripper_geometry import GripperGeometry
pfile=a.geometry_file.parent/'evidence.bag'
sdk=None
with rosbag.Bag(str(pfile)) as bag:
    names=list(bag.get_type_and_topic_info().topics)
    for _,m,_ in bag.read_messages(topics=['/alicia_d/control_reference']):
        if m.header.frame_id=='sdk_manual':sdk=m
assert sdk is not None
ref=np.array(sdk.position);n=a.normals[0]
g=GripperGeometry(.05,.002,np.array([.0434,.0286,.06]),np.array([.1175,.155,.0774]),.020)
box=ObservationSupportBox(a.fk,g,ref[6],n,-n@a.br[0,:3,3])
cfg=yaml.safe_load((a.wt/'src/real-arm/alicia_d_driver/config/controllers.yaml').read_text())
band=observation_tracking_error_bounds(next(v['constraints'] for v in cfg.values() if isinstance(v,dict) and 'constraints'in v),['Joint%d'%n for n in range(1,7)])
out=dict(archive=str(pfile),sdk_stamp_ns=sdk.header.stamp.to_nsec(),frame_id=sdk.header.frame_id,sdk_q_deg=np.degrees(ref[:6]).tolist(),sdk_minus_measured_deg=np.degrees(ref[:6]-a.q0).tolist(),sdk_opening_m=ref[6],contains_controller_desired='/alicia_controller/state' in names,formal_band_cad_check_if_centered_at_saved_sdk=box.check(ref[:6]-band,ref[:6]+band),goal_msg_band_009_cad_check_if_centered_at_measured=ObservationSupportBox(a.fk,g,a.g['accepted_positions_rad'][6],n,-n@a.br[0,:3,3]).check(a.q0-.09,a.q0+.09))
from itertools import product
eps=np.array(list(product([-1.,1.], repeat=6))) * band
cs=np.clip(ref[None,:6]+eps,a.fk.limits[:,0],a.fk.limits[:,1])
ev=a.values(cs);i=np.argmin(ev[:,0])
out['plane_clearance_and_fov_use_separate_criteria']=True
out['sdk_centered_frame_witness']=dict(joint_error_deg=np.degrees(cs[i]-ref[:6]).tolist(),minimum_edge_px=float(ev[i,0]),min_board_depth_mm=float(ev[i,1]))
a.save('sdk_and_measured_origin.json',out);print(out['sdk_centered_frame_witness'])
