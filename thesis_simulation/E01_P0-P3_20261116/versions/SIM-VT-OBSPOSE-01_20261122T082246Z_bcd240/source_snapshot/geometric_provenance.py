"""Verify static optics chain, source identities, and native endpoint representation."""
from geometric_pair import ROOT,PARENT,XML,PROTOCOL,VISION,d,m,np,pr,pose,qlate,vertices,tar,physical,dump
from pathlib import Path
import json
import hashlib
from scipy.spatial.transform import Rotation
def read(p):return json.loads(Path(p).read_text())
def ident(p):
    f=Path(p)
    h=hashlib.sha256()
    with f.open("rb") as src:
        for b in iter(lambda:src.read(1024*1024),b""):h.update(b)
    return dict(path=str(f),sha256=h.hexdigest(),bytes=f.stat().st_size)
s=PROTOCOL["sources"]
camera=read(s["handeye"])
actual_m=np.array(camera["T_tool_camera_link"])
proof=Path(s["paired_candidate_report"]).parent
src=[XML,s["projection"],s["handeye"],camera["calibration"]["path"],camera["paired_urdf"]["path"],
     s["paired_candidate_report"],proof/"acceptance_summary.json",s["original_acceptance"],
     s["native_planner"],s["archive_N1"],PARENT/"plans/approach/C01_to_grasp_request.json",PARENT/"plans/approach/C01_to_grasp_result.json",
     PARENT/"raw/contact_attempt_001/trajectory.jsonl",PARENT/"evidence/historical_nominal_carton_pose.json",
     PARENT/"configs/observation_vision.json",ROOT/"configs/geometric_match_protocol.json",ROOT/"configs/geometric_extended_search.json"]
assert ident(camera["calibration"]["path"])["sha256"]==camera["calibration"]["sha256"]
assert ident(camera["paired_urdf"]["path"])["sha256"]==camera["paired_urdf"]["sha256"]
cid=pr.camera
mpos=m.cam_pos[cid]; rwxyz=m.cam_quat[cid]; rot=Rotation.from_quat(rwxyz[[1,2,3,0]]).as_dcm()
chain=np.array(camera["T_palm_camera_gl"]); delta=max(float(abs(rot-chain[:3,:3]).max()),float(abs(mpos-chain[:3,3]).max()))
req=read(src[10]); rec=read(src[11]);end=np.array(rec["points"][-1]["positions"],float)
arm_end_err=float(max(abs(np.array(req["goal"])-end)))
p,r=pose(qlate,True)
stored=None
with (PARENT/"raw/contact_attempt_001/trajectory.jsonl").open() as stream:
    for line in stream:
        if '"source_step":46495,' in line:
            stored=json.loads(line);break
assert stored and np.max(abs(np.array(stored["robot_qpos"][:6])-qlate))<1e-15
assert delta<1e-12 and arm_end_err<1e-11
dump(ROOT/"results/geometric_source_evidence.json",dict(files=[ident(x) for x in src],same_palm_mount_max_abs=delta,
    candidate_pose_T_tool_camera_link=actual_m.tolist(),calibrated_T_palm_camera_gl=chain.tolist(),validated_20260927_is_a_different_matrix=True,
    nominal_carton_position_m=tar.tolist(),initial_fingers_m=[-.025,.025],input_ARM_only_from_f1391_step=stored["source_step"],
    historical_target_z_m=stored["target_pos_m"][2],model_nominal_target_z_m=tar[2],native_planned_arm_end_residual_rad=arm_end_err,
    frozen_planner_endpoint_acceptance_joint_space=1e-9,reference_N1_actual_max_tracking_rad=.01145006269695048,
    K_fx_fy_cx_cy_width_height=pr.k,depth_clip_m=list(pr.depth_range),A_camera_world_pos_m=p.tolist(),
    A_world_from_optical=r.tolist(),A_camera_xyz_vertices_m=((vertices-p)@r).tolist(),A_center_camera_xyz_m=((tar-p)@r).tolist(),
    calibration_note="same extrinsic and paired URDF as simulated mount; fixed-archive heldout statistics apply to calibration domain, not absolute arm workspace precision",
    physics_steps=0,renders=0,inferences=0))
