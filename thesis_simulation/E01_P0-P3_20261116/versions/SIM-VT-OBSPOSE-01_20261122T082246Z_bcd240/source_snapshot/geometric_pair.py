"""Bounded original-model FK and optical matching, without rendering, controls or integration."""
import argparse
import hashlib
import itertools
import json
import math
import os
import site
import sys
from pathlib import Path

import numpy as np
from scipy.optimize import brentq, least_squares
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
PARENT = ROOT.parent / "SIM-VT-M3-REAPPEAR-01_20261122T055733Z_d27877"
XML = PARENT / "models/frozen_scene/model.xml"
PROTOCOL = json.loads((ROOT / "configs/geometric_match_protocol.json").read_text())
VISION = json.loads((PARENT / "configs/observation_vision.json").read_text())
os.environ["MUJOCO_GL"] = "disable"
sys.path.insert(0, VISION["mujoco_path"])
site.addsitedir(VISION["python_user_site"])
sys.path.insert(0, str(PARENT / "source_snapshot/native"))
import mujoco as mj
from reappear_geometry import Projector, area, crop, outline

def unit(x):
    return x / np.linalg.norm(x)

def ang(x,y):
    return float(np.degrees(np.arctan2(np.linalg.norm(np.cross(x,y)),x@y)))

def dump(path, data):
    path.write_text(json.dumps(data,ensure_ascii=False,indent=2,allow_nan=False)+"\n")

assert mj.__version__=="3.2.3"
assert hashlib.sha256(XML.read_bytes()).hexdigest()==VISION["model_sha256"]
m = mj.MjModel.from_xml_path(str(XML))
d = mj.MjData(m)
scene = json.loads((PARENT / "evidence/historical_nominal_carton_pose.json").read_text())
tar=np.array(scene["private_object_position_m"])
q0=np.array(scene["initial_arm_joint_positions_rad"])
qlate=np.array([-1.8620476160152943,-0.7316968510956436,1.149646004213198,0.0052395520586876335,-1.0814582570640632,1.0112842983012489])
qlo,qhi=np.array([m.joint("Joint%d"%i).range for i in range(1,7)]).T
d.qpos[6:8]=[-.025,.025]
d.qpos[8:]=np.r_[tar,scene["private_object_quaternion_wxyz"]]
d.qpos[:6]=q0
mj.mj_forward(m,d)
pr=Projector(mj,np,m,XML)
camera=pr.camera
fx,fy,cx,cy,w,h=pr.k
vertices=np.vstack((pr.box@d.geom_xmat[pr.geom].reshape(3,3).T + d.geom_xpos[pr.geom],
                    pr.skin@d.xmat[pr.body].reshape(3,3).T + d.xpos[pr.body]))
glcv=np.diag([1.,-1.,-1.])
def pose(q,full=False):
    d.qpos[:6]=q
    if full:
        mj.mj_forward(m,d)
    else:
        mj.mj_kinematics(m,d)
        mj.mj_camlight(m,d)
    return d.cam_xpos[camera].copy(), d.cam_xmat[camera].reshape(3,3).copy()@glcv

def observation(pos,rot):
    xyz=(vertices-pos)@rot
    if min(xyz[:,2])<=pr.depth_range[0] or max(xyz[:,2])>=pr.depth_range[1]:
        return None
    uv=xyz[:,:2]/xyz[:,2:]*[fx,fy]+[cx,cy]
    poly=outline(uv.tolist())
    full=area(poly)
    if full<1e-8:
        return None
    inframe=area(crop(poly,w,h))
    center=(tar-pos)@rot
    center_uv=center[:2]/center[2]*[fx,fy]+[cx,cy]
    low=uv.min(0);high=uv.max(0)
    return dict(camera_world_m=pos.tolist(), rotation_world_from_optical_cv=rot.tolist(),
                full_projection_polygon_px=poly,box_uvuv=[*low.tolist(),*high.tolist()],
                full_area_px2=full,in_frame_area_px2=inframe,fov_ratio=inframe/full,
                width_px=float(high[0]-low[0]),height_px=float(high[1]-low[1]),
                range_m=float(np.linalg.norm(center)),axial_m=float(center[2]),
                target_optical_xyz_m=center.tolist(),target_center_uv_px=center_uv.tolist(),
                target_to_camera_unit_world=unit(pos-tar).tolist())
def match(a,b):
    if not a or not b:
        return dict(geometric_pass=False)
    ra,rb=[np.array(x["rotation_world_from_optical_cv"]) for x in [a,b]]
    ka,kb=[np.array(x["target_optical_xyz_m"]) for x in [a,b]]
    rot=Rotation.from_dcm(ra.T@rb)
    zmin=min(a["axial_m"],b["axial_m"])
    lin=abs(.5*math.log(b["full_area_px2"]/a["full_area_px2"]))
    linmax=math.log(zmin/(zmin-.003))+math.log1p(1/math.sqrt(min(a["full_area_px2"],b["full_area_px2"])))
    pa,pb=np.array(a["camera_world_m"]),np.array(b["camera_world_m"])
    u=abs(a["target_center_uv_px"][0]-b["target_center_uv_px"][0])
    box=a["box_uvuv"]
    measures=dict(range_delta_mm=abs(a["range_m"]-b["range_m"])*1000,
                  axial_delta_mm=abs(a["axial_m"]-b["axial_m"])*1000,
                  orientation_deg=float(np.degrees(np.linalg.norm(rot.as_rotvec()))),
                  relative_rotvec_optical_deg=np.degrees(rot.as_rotvec()).tolist(),
                  target_view_deg=ang(pa-tar,pb-tar),
                  optical_center_ray_deg=ang(ka,kb),camera_delta_Aoptical_mm=((pb-pa)@ra*1000).tolist(),
                  equivalent_linear_scale_ratio=math.sqrt(b["full_area_px2"]/a["full_area_px2"]),
                  width_ratio=b["width_px"]/a["width_px"],height_ratio=b["height_px"]/a["height_px"],
                  abs_log_scale=lin,log_scale_limit=linmax,delta_center_u_px=u,horizontal_limit_px=1+fx*.003/zmin,
                  delta_center_v_px=b["target_center_uv_px"][1]-a["target_center_uv_px"][1])
    checks=dict(A=.20<=a["fov_ratio"]<=.24 and box[0]>=-.5 and box[1]>=-.5 and box[2]<=w-.5 and box[3]>h-.5,
                B=b["fov_ratio"]>=.90,range=measures["range_delta_mm"]<=3,z=measures["axial_delta_mm"]<=3,
                rotation=measures["orientation_deg"]<=1,target_view=measures["target_view_deg"]<=1,
                scale=lin<=linmax,horizontal=u<=measures["horizontal_limit_px"])
    return dict(**measures,checks=checks,geometric_pass=all(checks.values()))
def physical(q):
    p,r=pose(q,True); o=observation(p,r)
    if not o: return None
    native=pr.sample(d)
    assert abs(o["fov_ratio"]-native["fov_ratio"])<1e-10
    pairs=[]
    for ci in range(d.ncon):
        c=d.contact[ci]; a,b=(int(c.geom1),int(c.geom2))
        pairs.append([m.geom(a).name,m.geom(b).name,float(c.dist)])
    o.update(q_rad=q.tolist(),joint_limits_ok=bool(np.all(q>=qlo)&np.all(q<=qhi)),static_geom_contacts=pairs)
    return o
def turn(theta):
    return Rotation.from_rotvec([theta,0.,0.]).as_dcm()
def run_ik(p,r,q):
    def resid(x):
        pp,rr=pose(x)
        # Scaling improves numerical conditioning and does not relax the final FK test.
        return np.r_[10*(pp-p),Rotation.from_dcm(rr.T@r).as_rotvec()]
    out=least_squares(resid,np.clip(q,qlo+1e-8,qhi-1e-8),bounds=(qlo,qhi),
                      max_nfev=70,xtol=1e-10,ftol=1e-10,gtol=1e-10)
    pp,rr=pose(out.x)
    return out.x, float(np.linalg.norm(pp-p)),float(np.degrees(np.linalg.norm(Rotation.from_dcm(rr.T@r).as_rotvec())))
def known(p,r,frac):
    return brentq(lambda x:observation(p,r@turn(x))["fov_ratio"]-frac,-.05,1.1,xtol=1e-10)
def adjustable(a,delta_ray_deg,delta_rot_deg,delta_range_m):
    p=np.array(a["camera_world_m"]);r=np.array(a["rotation_world_from_optical_cv"])
    v=unit(tar-p)
    axis=r[:,0]-v*(v@r[:,0]);axis=unit(axis)
    newv=Rotation.from_rotvec(axis*math.radians(delta_ray_deg)).apply(v)
    return tar-(a["range_m"]+delta_range_m)*newv, r@turn(-math.radians(delta_rot_deg))
def local():
    a=physical(qlate);r=np.array(a["rotation_world_from_optical_cv"]);p=np.array(a["camera_world_m"])
    dir0=unit(tar-p)
    rows=[]
    for kind in ["sensor_plane_y","spherical_constant_range","camera_pitch"]:
        def get(x):
            if kind=="sensor_plane_y":return p+x*r[:,1],r
            if kind=="spherical_constant_range":return adjustable(a,math.degrees(x),0,0)
            return p,r@turn(-x)
        top=.08 if kind=="sensor_plane_y" else .48
        try: value=brentq(lambda x:observation(*get(x))["fov_ratio"]-.9,0,top)
        except (ValueError,TypeError):continue
        pp,rr=get(value);q,ep,er=run_ik(pp,rr,qlate); b=physical(q)
        rows.append(dict(mode=kind,delta_requested=value,B=b,match=match(a,b),ik_residual_m=ep,ik_residual_deg=er))
    # Tested favorable extreme angular changes with several allowable radial offsets.
    for dr in [-.003,-.0015,0.,.0015,.003]:
        pp,rr=adjustable(a,.999,.999,dr);q,ep,er=run_ik(pp,rr,qlate);b=physical(q)
        rows.append(dict(mode="angular_caps",radial_offset_m=dr,B=b,match=match(a,b),ik_residual_m=ep,ik_residual_deg=er))
    return a,rows
def enumerate_poses():
    # Camera position lattice above original support; center ray and horizontal axis
    # determine roll. Project the physical long side on the normal plane so the
    # narrow image dimension can become vertical; its opposite roll is included.
    long_axis=d.geom_xmat[pr.geom].reshape(3,3)[:,0].copy()
    for dist,elev,az,rollflip in itertools.product([.16,.20,.24,.28,.32,.38,.44,.50,.56], [8.,16.,25.,35.,50.,65.],np.arange(0,360,15),[1,-1]):
        phi,theta=np.radians([az,elev]);dr=np.array([math.cos(phi)*math.cos(theta),math.sin(phi)*math.cos(theta),math.sin(theta)])
        p=tar+dist*dr
        view=-dr
        u=long_axis-view*(view@long_axis)
        if np.linalg.norm(u)<.25:continue
        u=rollflip*unit(u); base=np.column_stack([u,np.cross(view,u),view])
        try:t=known(p,base,.221)
        except (ValueError,TypeError):continue
        r=base@turn(t);a=observation(p,r)
        # Both target direction change and rotation permit a small vertical image shift.
        for delta in [(0.98,0.98,-.0029),(.90,.95,-.002),(.65,.80,-.0015)]:
            pp,rr=adjustable(a,*delta); b=observation(pp,rr);check=match(a,b)
            if not check["geometric_pass"]:continue
            yield dict(id=[dist,elev,int(az),int(rollflip)],p=p,r=r,pp=pp,rr=rr,a=a,b=b,check=check)
            break
def main():
    a,localrows=local()
    dump(ROOT/"results/geometric_local.json",dict(A=a,variants=localrows,simulation_steps=0))
    print("local",a["fov_ratio"],[(r["mode"],round(r["B"]["fov_ratio"],4)) for r in localrows],flush=True)
    poses=list(enumerate_poses())
    # Nearer wrist pose to original nominal start wins; no inference or RGB input.
    p0,r0=pose(q0);pa,ra=pose(qlate)
    def cost(z):
        s=[np.linalg.norm(z["p"]-p)*4+np.linalg.norm(Rotation.from_dcm(r.T@z["r"]).as_rotvec()) for p,r in [(p0,r0),(pa,ra)]]
        return min(s)
    poses.sort(key=cost)
    print("ideal pairs",len(poses),flush=True)
    meta=dict(total_grid=9*6*24*2,ideal_pass=len(poses),grid_distances_m=[.16,.20,.24,.28,.32,.38,.44,.50,.56],grid_elevations_deg=[8,16,25,35,50,65],azimuth_step_deg=15,roll_signs=[1,-1])
    dump(ROOT/"results/geometric_search_summary.json",meta)
    attempts=[]; usable=[]
    for z in poses[:96]:
        front=sorted([q0,qlate],key=lambda q:np.linalg.norm(pose(q)[0]-z["p"])*4+np.linalg.norm(Rotation.from_dcm(pose(q)[1].T@z["r"]).as_rotvec()))
        best=None
        for seed in front:
            q,e,t=run_ik(z["p"],z["r"],seed)
            if best is None or e+t*.01<best[1]+best[2]*.01: best=(q,e,t)
            if e<1e-5 and t<.005:break
        qa,e,t=best
        item=dict(grid=z["id"],ik_A_residual_m=e,ik_A_residual_deg=t,A_q=qa.tolist())
        attempts.append(item)
        if e>1e-5 or t>.005:continue
        qb,eb,tb=run_ik(z["pp"],z["rr"],qa)
        A=physical(qa);B=physical(qb);check=match(A,B)
        item.update(ik_B_residual_m=eb,ik_B_residual_deg=tb,realized_fk=check["geometric_pass"])
        if not check["geometric_pass"]:continue
        # filter static robot/scene contacts; target support remains native and unmodified.
        bad=[pair for x in [A,B] for pair in x["static_geom_contacts"] if set(pair[:2])!={"target_obb","carton_work_support"}]
        item["static_geom_contacts"]=bad
        if bad:continue
        pair=dict(A=A,B=B,match=check,grid=z["id"],geometry_only=True,native_admission="PENDING")
        usable.append(pair)
        if len(usable)==1:
            dump(ROOT/"plans/geometric_selected_pair.json",pair)
            print("FOUND",z["id"],flush=True)
            break
    dump(ROOT/"results/geometric_ik_attempts.json",attempts)
    meta.update(attempted_A=len(attempts),FK_and_static_pass=len(usable))
    dump(ROOT/"results/geometric_search_summary.json",meta)
    print(meta,flush=True)
if __name__=="__main__":main()
