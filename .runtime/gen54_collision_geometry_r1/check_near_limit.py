#!/usr/bin/python3
"""Pure geometric audit of the legacy near-opening-limit regression."""
from pathlib import Path
import hashlib,json,math,os,runpy,sys,time
import numpy as np

W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
OUT=Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/verification/gen54_collision_geometry_r1')
root=W/'.runtime'/sys.argv[1]
assert os.path.ismount('/media/zhuyupei/SanStand')
sys.path[:0]=[str(root/'src/alicia_flexible_grasp_supervisor/src'),'/opt/ros/noetic/lib/python3/dist-packages']
env=runpy.run_path(str(root/'src/alicia_flexible_grasp_supervisor/tests/test_gripper_geometry.py'))
gg=env['gripper_geometry'];make=env['candidate_fixture']

def serial(x):
    if isinstance(x,np.ndarray):return x.tolist()
    if isinstance(x,np.generic):return x.item()
    raise TypeError(type(x).__name__)

rows=[]
for width in [.049,.0481]:
    args=make(obb_size_xyz_m=np.array([.04,width,.06]),approach_center_base=np.array([-.05,0.,.08]),opening_fit_clearance_each_side_m=.0005)
    result=gg.evaluate_candidate(**args)
    T=args['grasp_T_base_tool'];r=T[:3,:3];g=args['gripper'];opening=.05
    pair=T[:3,3]+r@gg.ANALYTICAL_FINGER_PAIR_CENTER_TOOL_XYZ_M
    center=args['obb_center_base'];rr=args['R_base_obb'];size=args['obb_size_xyz_m']
    bodies=[]
    for name,c,sz in gg._stage_boxes(T,g,opening,'y','z'):
        if 'finger' not in name:continue
        raw=sz-gg.ANALYTICAL_FINGER_BOX_PADDING_XYZ_M
        axes=list(r.T)+list(rr.T)
        axes.extend(a/np.linalg.norm(a)for a in (np.cross(x,y)for x in r.T for y in rr.T)if np.linalg.norm(a)>1e-9)
        def overlaps(s):
            return [float(s@np.abs(r.T@a)/2+size@np.abs(rr.T@a)/2-abs((center-c)@a))for a in axes]
        bodies.append(dict(body=name,center_base_m=c,padded_size_m=sz,
            padded_sat_minimum_overlap_m=min(overlaps(sz)),raw_sat_minimum_overlap_m=min(overlaps(raw)),
            padded_overlap=gg._obb_overlap(c,r,sz,center,rr,size),raw_overlap=gg._obb_overlap(c,r,raw,center,rr,size)))
    checks={}
    for allow in [False,True]:
        checks[str(allow)]=gg._check_boxes(T,g,opening,'y','z',args['support_normal_base'],args['support_offset_m'],center,rr,size,allow,.0005)
    rows.append(dict(target_width_m=width,opening_fit_clearance_each_side_m=.0005,opening_m=opening,
        pair_center_jaw_offset_m=float((pair-center)@r[:,1]),
        full_target_jaw_projection_m=float(size@np.abs(rr.T@r[:,1])),
        result=result.__dict__,bodies=bodies,endpoint_checks_by_allow_contact=checks))
report=dict(kind='GEN54_legacy_near_limit_exact_geometry',source=str(root),diagnostic_only=True,execution_authorized=False,
    source_gripper_sha256=hashlib.sha256(Path(gg.__file__).read_bytes()).hexdigest(),rows=rows)
p=OUT/(sys.argv[1]+'_near_limit.json');p.write_text(json.dumps(report,indent=2,default=serial)+'\n')
print(p)
for row in rows:print(json.dumps(row,default=serial))
