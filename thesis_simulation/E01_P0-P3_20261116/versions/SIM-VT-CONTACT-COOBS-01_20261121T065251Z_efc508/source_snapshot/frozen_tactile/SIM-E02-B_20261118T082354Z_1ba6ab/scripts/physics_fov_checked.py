#!/usr/bin/env python3
"""Independent frozen-model CARTON_REAL_001 MuJoCo mechanism study."""
import argparse
from datetime import datetime, timezone
import hashlib
from itertools import product
import json
import math
import os
from pathlib import Path
import shutil
import signal
import sys
import time
import xml.etree.ElementTree as ET

import numpy as np

BASE = Path("/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116")
P3R = BASE / "versions/P3-R_20261117_161035Z_f0056b"
C01 = BASE / "versions/CARTON-01_20261118T012933Z_fba230"
C02 = BASE / "versions/CARTON-02_20261118T022156Z_a42072"
REFERENCE = BASE / "project/simulation/reference_scene"
SOURCE_MODEL_SHA = "2f7b9f6f3d5226adaa7f3b6eb83c9042592a870ecafd141da13bc647f7a808ea"
SOURCE_CONTROLS_SHA = "d5ab62d0bc5d38a0d41a3d8715f8e921a3da51f582b365658f3164b7ae6f5293"
K = dict(width=653,height=489,fx=395.7682800292969,fy=395.6027526855469,
         cx=324.9961242675781,cy=250.833984375,depth_unit="m")
DIMS = np.array([.0784,.02571,.0125])
DT = .002
FPS = 15
MODEL_PATH = Path("models/SIM_E01/carton_nominal")
ARM_NAMES = [f"Joint{i}" for i in range(1,7)]+["left_finger","right_finger"]
CANCELLED = False

def cancel(_signum, _frame):
    global CANCELLED
    CANCELLED = True

def now():
    return datetime.now(timezone.utc).isoformat()

def save(path, obj):
    with path.open("x",encoding="utf-8") as output:
        json.dump(obj,output,indent=2,ensure_ascii=False,allow_nan=False)
        output.write("\n")

def line(output, value):
    output.write(json.dumps(value,ensure_ascii=False,allow_nan=False,separators=(",",":"))+"\n")

def read(path):
    return json.loads(path.read_text())

def sha(path):
    digest=hashlib.sha256()
    with path.open("rb") as stream:
        for part in iter(lambda:stream.read(1024*1024),b""):
            digest.update(part)
    return digest.hexdigest()

def numbers(values):
    return " ".join(f"{float(v):.17g}" for v in np.asarray(values).ravel())

def enforce_bound_scene(root):
    if root.parent != BASE/"versions" or not root.name.startswith("SIM-E01-01_"):
        raise ValueError(f"expected versioned SSD study root, got {root}")
    for path in (root/"models",root/"datasets",root/"logs"):
        if path.exists() and path.resolve().parent != root:
            raise ValueError(f"output path must remain inside study: {path}")
    if shutil.disk_usage(root).free < 2*1024**3:
        raise RuntimeError("less than two GiB free on study SSD")

def historical_inputs():
    source=P3R/"inputs/dynamic_controls/actuator_inputs.npz"
    metadata=read(source.with_name("input_manifest.json"))
    if sha(source)!=SOURCE_CONTROLS_SHA or metadata["inputs_sha256"]!=SOURCE_CONTROLS_SHA:
        raise ValueError("frozen control-bank hash mismatch")
    with np.load(source,allow_pickle=False) as bank:
        return {k:bank[k].copy() for k in bank.files},metadata

def construct_trajectory(bank):
    ctrl,phases=bank["ctrl"],bank["source_phases"]
    preclose=int(np.flatnonzero(phases=="COMPLIANT_CLOSE")[0])
    hold=int(np.flatnonzero(phases=="HOLDING")[0])
    if (preclose,hold)!=(8880,9322) or len(ctrl)!=9324:
        raise ValueError("unexpected frozen P3-R phase transitions")
    if not np.allclose(ctrl[preclose:,:6],ctrl[preclose,:6],rtol=0.,atol=1e-12):
        raise ValueError("P3-R arm not stationary for closure")
    previous_gap=float(ctrl[-1,7]-ctrl[-1,6])
    final_gap=previous_gap-(.030-DIMS[1])
    speed=.030
    n=int(math.ceil((previous_gap-final_gap)/speed/DT))
    extension=np.repeat(ctrl[-1:],n,axis=0)
    gap=np.linspace(previous_gap,final_gap,n+1)[1:]
    extension[:,6],extension[:,7]=-.5*gap,.5*gap
    segments=[
        ("observe",np.repeat(ctrl[:1],150,axis=0),np.full(150,-1)),
        ("approach",ctrl[:preclose],np.arange(preclose)),
        ("pregrasp_dwell",np.repeat(ctrl[preclose-1:preclose],200,axis=0),np.full(200,-1)),
        ("close",ctrl[preclose:],np.arange(preclose,len(ctrl))),
        ("close_extension",extension,np.full(n,-1)),
        ("hold",np.repeat(extension[-1:],500,axis=0),np.full(500,-1)),
    ]
    commands=np.concatenate([a for _,a,_ in segments])
    modes=np.concatenate([np.full(len(a),name,dtype="U18") for name,a,_ in segments])
    source=np.concatenate([s for _,_,s in segments])
    detail=dict(historical_probe_width_m=.030,historical_final_command_gap_m=previous_gap,
        frozen_final_command_gap_m=final_gap,extension_speed_m_s=speed,extension_steps=n,
        segments=[{"name":name,"steps":len(a),"duration_s":len(a)*DT} for name,a,_ in segments])
    return commands,modes,source,detail

def build_model(root,mj,previous_data):
    dst=root/MODEL_PATH
    dst.mkdir(parents=True,exist_ok=False)
    tex=C01/"models/carton"
    manifest=read(C01/"carton_model_manifest.json")
    visual_assets=("visible_surface.obj","source_rgb_texture.png","surface_evidence.npz","provenance.json","static_reference_scene.xml")
    for name in visual_assets:
        src=tex/name
        if sha(src)!=manifest["asset_files"][f"models/carton/{name}"]:
            raise ValueError(f"CARTON-01 asset hash mismatch {name}")
        shutil.copyfile(src,dst/name)
    ref_manifest=read(REFERENCE/"manifest.json")
    if sha(REFERENCE/"model.xml")!=SOURCE_MODEL_SHA:
        raise ValueError("unrecognized A parent model")
    for name,digest in ref_manifest["files"].items():
        if sha(REFERENCE/name)!=digest:
            raise ValueError(f"reference dependency changed {name}")
    shutil.copytree(REFERENCE/"assets",dst/"assets")
    xml=ET.parse(REFERENCE/"model.xml")
    target=xml.find(".//body[@name='diagnostic_target']")
    collision=target.find("geom[@name='target_obb']")
    density=float(collision.get("density"))
    friction=list(map(float,collision.get("friction").split()))
    mass=float(density*np.prod(DIMS))
    x,y,z=map(float,DIMS)
    inertia=mass/12*np.array([y*y+z*z,x*x+z*z,x*x+y*y])
    nominal_pos=np.array(previous_data.body("diagnostic_target").xpos)
    nominal_pos[2]=z/2
    nominal_quat=previous_data.body("diagnostic_target").xquat.copy()
    target.set("pos",numbers(nominal_pos))
    target.set("quat",numbers(nominal_quat))
    collision.set("size",numbers(DIMS*.5))
    collision.set("group","5")
    collision.set("rgba","0 0 0 0")
    target.find("inertial").set("mass",repr(mass))
    target.find("inertial").set("diaginertia",numbers(inertia))
    ET.SubElement(target,"geom",dict(name="carton_side_proxy",type="box",
        size=numbers(DIMS*.5-[0,0,.000075]),rgba=".14 .38 .19 1",group="4",
        mass="0",contype="0",conaffinity="0"))
    with np.load(dst/"surface_evidence.npz",allow_pickle=False) as geom:
        xyz=geom["vertices_base_m"].copy()
        uv=geom["uv_texture"].copy()
    if xyz.shape!=(4,3) or uv.shape!=(4,2):
        raise ValueError("unexpected observed face data")
    u=(xyz[1]-xyz[0])+(xyz[2]-xyz[3])
    u/=np.linalg.norm(u)
    v=(xyz[3]-xyz[0])+(xyz[2]-xyz[1])
    v-=u*np.dot(v,u)
    v/=np.linalg.norm(v)
    if np.cross(u,v)[2]<0:
        v=-v
    basis=np.column_stack([u,v,np.cross(u,v)])
    verts=(xyz-xyz.mean(axis=0))@basis
    verts[:,2]+=z/2+.00015
    if not np.allclose(np.linalg.norm(xyz[:,None]-xyz[None,:],axis=-1),
                       np.linalg.norm(verts[:,None]-verts[None,:],axis=-1),atol=1e-12,rtol=0):
        raise ValueError("observed face has non-rigid change")
    assets=xml.find("asset")
    ET.SubElement(assets,"texture",dict(name="carton_observed_texture",type="2d",file="source_rgb_texture.png"))
    ET.SubElement(assets,"material",dict(name="carton_surface_material",rgba="1 1 1 1",specular="0",
        shininess="0",reflectance="0",texture="carton_observed_texture",texuniform="false",texrepeat="1 1"))
    skin=ET.SubElement(assets,"skin",dict(name="carton_top_skin",material="carton_surface_material",
        vertex=numbers(verts),texcoord=numbers(uv),face="0 2 1 0 3 2",group="3"))
    ET.SubElement(skin,"bone",dict(body="diagnostic_target",bindpos="0 0 0",bindquat="1 0 0 0",
                                 vertid="0 1 2 3",vertweight="1 1 1 1"))
    xml.write(dst/"model.xml",encoding="unicode")
    model=mj.MjModel.from_xml_path(str(dst/"model.xml"))
    public=dict(model_path=str((dst/"model.xml").relative_to(root)),model_sha256=sha(dst/"model.xml"),
        source_a_model_path=str(REFERENCE/"model.xml"),source_a_model_sha256=SOURCE_MODEL_SHA,
        source_carton01_model=str(tex),texture_sha256=sha(dst/"source_rgb_texture.png"),
        visual_model_grade="G0",geometry_scale_grade="G1_conditional",physics_proxy_grade="assumed",
        real_dynamic_validation=False,object_id="CARTON_REAL_001",
        contact_box=dict(name="target_obb",full_dimensions_m=DIMS.tolist(),mass_kg=mass,
            density_assumed_kg_m3=density,friction_assumed=friction,inertia_assumed_kg_m2=inertia.tolist(),
            inertia_method="uniform nominal cuboid"),
        dimensions_evidence=dict(length_m="CARTON-02 conditional visual top length",
            width_m="CARTON-02 aligned contour extrapolation; no independent calipers",
            thickness_m="P3-R assumed synthetic box thickness preserved for vertical clearance",
            mass_friction_basis="preserve earlier synthetic proxy density and friction; not calibrated carton"),
        appearance=dict(observed_top="carton_top_skin group3; original texture and four 3D vertices as rigid local face",
            observed_top_local_m=verts.tolist(),observed_top_height_offset_m=.00015,source_uv=uv.tolist(),
            noncolliding_side="carton_side_proxy group4; uniform green, assumed",
            body="diagnostic_target",collision_visual_group_hidden=5),
        initialization=dict(position_m=nominal_pos.tolist(),quaternion_wxyz=nominal_quat.tolist(),
            source="P3-R synthetic box settled XY/yaw, exact nominal plane contact and zero carton velocity",
            not_a_measured_pose=True),
        provenance_paths=dict(scale=str(C02/"reports/CARTON-02_重投影残差专项分析.md"),
            carton_visual_asset_sha256={name:sha(dst/name) for name in visual_assets},
            source_reference_manifest_sha256=sha(REFERENCE/"manifest.json")))
    return model,public

def compare_model(before,after):
    for key in ("nq","nv","nu","na","nmocap","njnt","nbody","neq","ntendon","ncam"):
        if getattr(before,key)!=getattr(after,key):
            raise ValueError(f"A model layout changed {key}")
    if after.ngeom!=before.ngeom+1:
        raise ValueError("unexpected number of derived geoms")
    body_keep=np.arange(before.nbody)!=before.body("diagnostic_target").id
    extra=after.geom("carton_side_proxy").id
    after_geoms=[i for i in range(after.ngeom) if i!=extra]
    target=before.geom("target_obb").id
    changed_allowed={"geom_size","geom_rgba","geom_group"}
    checked=[]
    fields=("body_pos","body_quat","body_mass","body_ipos","body_iquat","body_inertia","geom_bodyid",
            "geom_type","geom_pos","geom_quat","geom_size","geom_friction","geom_solref","geom_solimp",
            "geom_contype","geom_conaffinity","geom_rgba","geom_group","jnt_range","jnt_axis","jnt_pos",
            "jnt_stiffness","dof_damping","dof_armature","dof_frictionloss","actuator_ctrlrange",
            "actuator_forcerange","actuator_gainprm","actuator_biasprm","actuator_trnid","eq_data",
            "exclude_signature","cam_pos","cam_quat","cam_intrinsic","cam_sensorsize","cam_resolution")
    for attr in fields:
        a,b=getattr(before,attr),getattr(after,attr)
        if attr.startswith("body_"):
            a,b=a[body_keep],b[body_keep]
        elif attr.startswith("geom_"):
            selected=[i for i in range(before.ngeom) if i!=target or attr not in changed_allowed]
            a,b=a[selected],b[[after_geoms[i] for i in selected]]
        if not np.array_equal(a,b):
            raise ValueError("A model protected field changed: "+attr)
        checked.append(attr)
    for key in dir(before.opt):
        a=getattr(before.opt,key)
        if not key.startswith("_") and isinstance(a,(int,float,np.ndarray)) and not np.array_equal(a,getattr(after.opt,key)):
            raise ValueError("A model protected option changed: "+key)
    if after.geom_contype[extra] or after.geom_conaffinity[extra] or after.opt.timestep!=DT:
        raise ValueError("visual proxy collision or timestep contract failure")
    return dict(preserved_numeric_fields=checked,all_numeric_physics_options_preserved=True,
                new_object_only_physical_changes=True,all_camera_fields_preserved=True)

def static_preflight(mj,model,d,initial,commands,modes):
    q0,q1=model.jnt_range[:8].T
    low,high=model.actuator_ctrlrange.T
    if not np.isfinite(commands).all() or np.any(commands<low-1e-10) or np.any(commands>high+1e-10):
        raise ValueError("frozen controls exceed original actuator limits")
    if not (np.array_equal(model.actuator_trnid[:8,0],np.arange(8)) and
            np.allclose(commands[:,6],-commands[:,7],rtol=0,atol=1e-12)):
        raise ValueError("actuator/mimic joint mapping changed")
    if np.max(commands[:,7]-commands[:,6])>.050000001:
        raise ValueError("frozen commands exceed 50mm max opening")
    names=("Link7","Link8","diagnostic_target","detected_support")
    named={k:model.body(k).id for k in names}
    forbidden,contacts_preclose=[],[]
    rows,indices=np.unique(commands,axis=0,return_index=True)
    for row,i in zip(rows,indices):
        if np.any(row<q0) or np.any(row>q1):
            raise ValueError("kinematic control exceeds joint limits")
        d.qpos[:]=initial["qpos"]
        d.qpos[:8]=row
        d.qvel[:]=0
        d.mocap_pos[:]=initial["mocap_pos"]
        d.mocap_quat[:]=initial["mocap_quat"]
        mj.mj_forward(model,d)
        for c in d.contact:
            pair={int(model.geom_bodyid[c.geom1]),int(model.geom_bodyid[c.geom2])}
            if c.dist>=-1e-7 or pair=={named["diagnostic_target"],named["detected_support"]}:
                continue
            if named["diagnostic_target"] in pair and any(named[k] in pair for k in ("Link7","Link8")):
                if modes[i] in ("observe","approach","pregrasp_dwell"):
                    contacts_preclose.append([int(i),float(c.dist)])
            else:
                forbidden.append([int(i),float(c.dist),sorted(pair)])
    set_initial(mj,model,d,initial)
    cam=d.camera("unknown_rgbd")
    center=d.body("diagnostic_target").xpos
    optical_from_world=np.diag([1.,-1.,-1.])@cam.xmat.reshape(3,3).T
    point=optical_from_world@(center-cam.xpos)
    xy=[K["fx"]*point[0]/point[2]+K["cx"],K["fy"]*point[1]/point[2]+K["cy"]]
    local_box=np.array(list(product((-1.,1.),repeat=3)))*DIMS/2
    world_box=local_box@d.body("diagnostic_target").xmat.reshape(3,3).T+center
    optical_box=(world_box-cam.xpos)@optical_from_world.T
    if (optical_box[:,2]<=0).any():
        raise ValueError("nominal initial box intersects the optical plane")
    projected=optical_box[:,:2]/optical_box[:,2,None]*[K["fx"],K["fy"]]+[K["cx"],K["cy"]]
    lo,hi=np.min(projected,axis=0),np.max(projected,axis=0)
    extent_in_canvas=bool(np.all(hi>=0) and np.all(lo<[K["width"],K["height"]]))
    if not extent_in_canvas:
        raise ValueError(f"initial nominal 3D box projection completely outside calibrated pinhole {(lo,hi)}")
    sep=[]
    for left,right in [(-.025,.025),(-.01,.01),(0,0)]:
        d.qpos[:]=initial["qpos"]
        d.qpos[6:8]=[left,right]
        mj.mj_forward(model,d)
        sep.append(float(np.linalg.norm(d.body("Link7").xpos-d.body("Link8").xpos)))
    if not sep[0]>sep[1]>sep[2]:
        raise ValueError("finger separation changes in wrong physical direction")
    return dict(static_forward_checks=len(rows),forbidden_contacts=forbidden,
        finger_target_preclose_overlaps=contacts_preclose,initial_center_projection_xy_px=xy,
        initial_center_optical_z_m=float(point[2]),initial_center_distance_m=float(np.linalg.norm(point)),
        initial_center_in_image=bool(np.all(np.asarray(xy)>=0) and np.all(np.asarray(xy)<[K["width"],K["height"]])),
        initial_nominal_box_proj_bounds_xyxy_px=[*lo.tolist(),*hi.tolist()],
        initial_projected_extent_may_intersect_image=extent_in_canvas,
        initial_cropping_requires_pixel_render_confirmation=True,
        verified_group3_skin_id=mj.mj_name2id(model,mj.mjtObj.mjOBJ_SKIN,"carton_top_skin"),
        fingers_body_separation_m_at_command_50_20_0_mm=sep,
        fingers_opening_definition="q_right-q_left (opening command gauge; mesh gap differs)",
        gripper_joint_ranges=model.jnt_range[6:8].tolist(),
        gripper_ctrl_ranges=model.actuator_ctrlrange[6:8].tolist(),
        reference_exact_wrist_A=True,calibrated_real_handeye_claimed=False,
        mj_step_calls=0,passed=not forbidden and not contacts_preclose)

def set_initial(mj,model,d,initial):
    d.time=float(initial["time"])
    for k in ("qpos","qvel","ctrl","act","mocap_pos","mocap_quat"):
        getattr(d,k)[:]=initial[k]
    mj.mj_forward(model,d)
    d.qacc_warmstart[:]=initial["qacc_warmstart"]

def freeze(root,mj):
    bank,metadata=historical_inputs()
    before=mj.MjModel.from_xml_path(str(REFERENCE/"model.xml"))
    historical=mj.MjData(before)
    mj.mj_setState(before,historical,bank["initial_state"],int(metadata["state_spec"]))
    mj.mj_forward(before,historical)
    model,vis=build_model(root,mj,historical)
    dst=root/MODEL_PATH
    initial={k:getattr(historical,k).copy() for k in ("qpos","qvel","ctrl","act","mocap_pos","mocap_quat")}
    initial.update(time=np.array(0.),qacc_warmstart=np.zeros_like(historical.qacc_warmstart))
    initial["qpos"][8:11]=vis["initialization"]["position_m"]
    initial["qpos"][11:]=vis["initialization"]["quaternion_wxyz"]
    initial["qvel"][8:]=0
    commands,modes,source,traj=construct_trajectory(bank)
    initial["ctrl"]=commands[0].copy()
    np.savez_compressed(dst/"static_initial.npz",**initial)
    np.savez_compressed(dst/"frozen_controls.npz",ctrl=commands,segments=modes,source_index=source)
    shutil.copyfile(P3R/"inputs/dynamic_controls/input_manifest.json",dst/"source_control_bank_manifest.json")
    config=dict(schema=1,frozen_utc=now(),model=vis,model_preservation=compare_model(before,model),
        trajectory=traj,dt_s=DT,fps=FPS,seed=17,stochastic_inputs=False,camera_intrinsics=K,
        source_actuator_sha256=SOURCE_CONTROLS_SHA,
        trajectory_scope="historical A joint position commands with inserted S0, S2, closure extension and S4; no online control feedback",
        initialized_once=True,hidden_gt_only_experimental_initialization=True,
        control_path=str((dst/"frozen_controls.npz").relative_to(root)),
        expected_order=["S0","S1","S2","S3","S4"],
        engineering_guards=dict(normal_force_positive_n=1e-6,persistent_bilateral_min_s=.70,
            opening_max_m=.0501,joint_limit_numeric_tolerance=1e-6,reject_unexpected_penetration_m=0.,
            pregrasp_joint_speed_max_rad_s=.01,pregrasp_joint_position_error_max_rad=.018,
            object_translation_budget_m=.025,object_tilt_budget_deg=25.),
        new_physics_steps_before_freeze=0)
    config["asset_sha256"]={str(p.relative_to(root)):sha(p) for p in dst.rglob("*") if p.is_file()}
    save(dst/"physics_config.json",config)
    audit=static_preflight(mj,model,mj.MjData(model),initial,commands,modes)
    save(dst/"static_preflight.json",audit)
    print(json.dumps(dict(frozen_model=config["model"]["model_path"],static_preflight=audit,commands=len(commands)),ensure_ascii=False))
    if not audit["passed"]:
        raise RuntimeError("Static safety check failed; assets and diagnostics preserved")


def preflight_existing(root,mj):
    """Add corrected raster-aware P2 preflight receipt without altering frozen artifacts."""
    dst=root/MODEL_PATH
    config=read(dst/"physics_config.json")
    for filename,digest in config["asset_sha256"].items():
        if sha(root/filename)!=digest:
            raise ValueError(f"frozen asset changed: {filename}")
    model=mj.MjModel.from_xml_path(str(dst/"model.xml"))
    before=mj.MjModel.from_xml_path(str(REFERENCE/"model.xml"))
    if compare_model(before,model)!=config["model_preservation"]:
        raise ValueError("model preservation differs from first freeze")
    with np.load(dst/"static_initial.npz",allow_pickle=False) as z:
        initial={k:z[k].copy() for k in z.files}
    with np.load(dst/"frozen_controls.npz",allow_pickle=False) as z:
        commands,modes=[z[k].copy() for k in ("ctrl","segments")]
    audit=static_preflight(mj,model,mj.MjData(model),initial,commands,modes)
    audit.update(model_physics_controls_unchanged_from_first_freeze=True,
                 prior_static_checker_failure="initial center below image; center gate too strict for target footprint",
                 cause_and_correction="Use 8-corner nominal box footprint intersection as static guard; measured mask/crop checked with independent render",
                 physics_config_sha256=sha(dst/"physics_config.json"))
    save(dst/"static_preflight.json",audit)
    print(json.dumps(audit,ensure_ascii=False))
    if not audit["passed"]:
        raise RuntimeError("static preflight failed; artifacts preserved")

def pose(body):
    return {"position_m":body.xpos.tolist(),"quaternion_wxyz":body.xquat.tolist()}

class Contacts:
    """Report unmodified MuJoCo solver contacts, grouped by target and two finger bodies."""
    def __init__(self,mj,model,tolerance):
        self.mj,self.model,self.tol=mj,model,tolerance
        self.names=("Link7","Link8","diagnostic_target","detected_support")
        self.left,self.right,self.target,self.support=[model.body(n).id for n in self.names]
        self.force=np.empty(6)

    def compute(self,d):
        left,right,table,unexpected=[],[],[],[]
        for i,c in enumerate(d.contact):
            g1,g2=int(c.geom1),int(c.geom2)
            b1,b2=int(self.model.geom_bodyid[g1]),int(self.model.geom_bodyid[g2])
            bodies={b1,b2}
            self.mj.mj_contactForce(self.model,d,i,self.force)
            force=float(max(0,self.force[0]))
            record=dict(geom1=self.model.geom(g1).name or g1,geom2=self.model.geom(g2).name or g2,
                        body1=self.model.body(b1).name,body2=self.model.body(b2).name,
                        distance_m=float(c.dist),normal_force_n=force,
                        position_world_m=c.pos.tolist(),normal_world_from_geom1_to_geom2=c.frame[:3].tolist(),
                        force_torque_contact_frame=self.force.tolist())
            if bodies=={self.target,self.left}:
                left.append(record)
            elif bodies=={self.target,self.right}:
                right.append(record)
            elif bodies=={self.target,self.support}:
                table.append(record)
            elif float(c.dist)<0:
                unexpected.append(record)
        f=lambda contacts:sum(c["normal_force_n"] for c in contacts if c["distance_m"]<=0 and c["normal_force_n"]>self.tol)
        fl,fr=f(left),f(right)
        l,r=fl>self.tol,fr>self.tol
        label="bilateral" if l and r else "left_only" if l else "right_only" if r else "none"
        return dict(contact_state_gt=label,left_contact_gt=l,right_contact_gt=r,
                    left_contact_force_gt=fl,right_contact_force_gt=fr,
                    contact_position_gt={"left":left,"right":right},
                    target_support_contact_truth=table,unexpected_contacts=unexpected,
                    contact_threshold_n=self.tol,contact_force_scope="MuJoCo numerical contact force")

class Phase:
    def __init__(self,hold_min):
        self.name="S0"
        self.events=dict(S0=dict(step=0,timestamp_sim=0.))
        self.first={}
        self.pregrasp_qualified=False
        self.required_hold=round(hold_min/DT)
        self.bilateral_steps=0
        self.max_bilateral_steps=0
        self.prev_segment="observe"

    def update(self,step,t,segment,contact):
        signals=[]
        def mark(name,**extra):
            if name in self.events:
                return
            self.events[name]=dict(step=step,timestamp_sim=t,**extra)
            signals.append(name)
        if segment=="approach" and self.prev_segment=="observe":
            mark("S1")
            self.name="S1"
        if segment=="pregrasp_dwell" and self.prev_segment=="approach":
            mark("S2")
            self.name="S2"
        if segment=="close" and self.prev_segment=="pregrasp_dwell":
            mark("closure_start")
        for side in ("left","right"):
            key=side+"_first_contact"
            if contact[side+"_contact_gt"] and side not in self.first:
                self.first[side]=step
                mark(key,normal_force_n=contact[side+"_contact_force_gt"])
        if contact["contact_state_gt"]!="none" and self.pregrasp_qualified and "S3" not in self.events:
            mark("S3",first_contact_state=contact["contact_state_gt"],
                 simultaneous_contact=contact["contact_state_gt"]=="bilateral")
            self.name="S3"
        if segment=="hold" and contact["contact_state_gt"]=="bilateral" and self.pregrasp_qualified:
            self.bilateral_steps+=1
            self.max_bilateral_steps=max(self.max_bilateral_steps,self.bilateral_steps)
            mark("S4",confirmed=False,entry_scope="hold control with bilateral physical contact")
            self.name="S4"
            if self.bilateral_steps>=self.required_hold:
                mark("S4_confirmed",continuous_bilateral_s=self.bilateral_steps*DT)
        elif segment=="hold":
            self.bilateral_steps=0
            if self.name=="S4":
                self.name="S3"
        self.prev_segment=segment
        return signals

def guard(d,m,config,initial_position,initial_z_direction,contact,segment,warning_counts):
    g=config["engineering_guards"]
    target=d.body("diagnostic_target")
    if not all(np.isfinite(x).all() for x in (d.qpos,d.qvel)):
        return dict(type="nonfinite_physics")
    warning_delta=[int(w.number)-old for w,old in zip(d.warning,warning_counts)]
    if any(warning_delta):
        return dict(type="mujoco_warning",delta=warning_delta)
    q=d.qpos[:8]
    a,b=m.jnt_range[:8].T
    tolerance=g["joint_limit_numeric_tolerance"]
    if np.any(q<a-tolerance) or np.any(q>b+tolerance):
        return dict(type="joint_limit_violation",qpos=q.tolist())
    opening=float(q[7]-q[6])
    if opening > g["opening_max_m"] or opening < -tolerance:
        return dict(type="opening_outside_working_range",opening_m=opening)
    if contact["unexpected_contacts"]:
        return dict(type="unexpected_collision",contacts=contact["unexpected_contacts"])
    if segment in ("observe","approach","pregrasp_dwell") and contact["contact_state_gt"]!="none":
        return dict(type="finger_contact_before_frozen_closure",contact_state=contact["contact_state_gt"])
    displacement=float(np.linalg.norm(target.xpos-initial_position))
    tilt=float(np.degrees(np.arccos(np.clip(target.xmat.reshape(3,3)[:,2]@initial_z_direction,-1.,1.))))
    if displacement>g["object_translation_budget_m"] or tilt>g["object_tilt_budget_deg"]:
        return dict(type="object_motion_beyond_diagnostic_budget",displacement_m=displacement,tilt_deg=tilt)
    return None

STATE_ARRAYS=("qpos","qvel","ctrl","act","mocap_pos","mocap_quat","qacc_warmstart")

def physics_truth(mj,m,d,step,phase,segment,src,contact,run_id,trial_id):
    target=d.body("diagnostic_target")
    wrist=d.body("Link6")
    cam=d.camera("unknown_rgbd")
    rot=wrist.xmat.reshape(3,3)
    grasp_center=wrist.xpos+rot@np.array([-.0002,-.0003,.13118])
    gl_R=cam.xmat.reshape(3,3)
    cv_R=gl_R@np.diag([1.,-1.,-1.])
    qcam=np.empty(4)
    mj.mju_mat2Quat(qcam,cv_R.ravel().copy())
    velocity=np.empty(6)
    mj.mj_objectVelocity(m,d,mj.mjtObj.mjOBJ_BODY,target.id,velocity,0)
    return dict(step=step,timestamp_sim=float(d.time),phase=phase,simulation_phase=phase,control_segment=segment,
                run_id=run_id,trial_id=trial_id,object_id="CARTON_REAL_001",camera_id="unknown_rgbd",
                source_control_index=None if src<0 else int(src),
                robot_joint_state={name:float(q) for name,q in zip(ARM_NAMES,d.qpos[:8])},
                robot_ee_pose=dict(**pose(wrist),frame="Link6",grasp_reference_position_m=grasp_center.tolist()),
                camera_pose=dict(position_m=cam.xpos.tolist(),quaternion_wxyz=qcam.tolist(),
                                 R_world_from_optical=cv_R.tolist(),optical_axes="x right y down z forward"),
                gripper_opening_m=float(d.qpos[7]-d.qpos[6]),gripper_command=d.ctrl[6:8].tolist(),
                object_pose_gt=pose(target),object_velocity_gt=dict(angular_world_rad_s=velocity[:3].tolist(),
                    linear_world_m_s=velocity[3:].tolist()),
                object_position_in_grasp_reference_gt_m=(rot.T@(target.xpos-grasp_center)).tolist(),
                slip_state_gt="unknown",slip_label_validity=False,
                qpos=d.qpos.tolist(),qvel=d.qvel.tolist(),ctrl=d.ctrl.tolist(),**contact)

def run(root,mj,trial_id,run_id):
    dst=root/MODEL_PATH
    config,audit=read(dst/"physics_config.json"),read(dst/"static_preflight.json")
    if not audit["passed"] or audit["mj_step_calls"]:
        raise ValueError("missing successful static preflight")
    for filename,digest in config["asset_sha256"].items():
        if sha(root/filename)!=digest:
            raise ValueError(f"frozen asset changed: {filename}")
    with np.load(dst/"static_initial.npz",allow_pickle=False) as z:
        initial={k:z[k].copy() for k in z.files}
    with np.load(dst/"frozen_controls.npz",allow_pickle=False) as z:
        commands,modes,source=[z[k].copy() for k in ("ctrl","segments","source_index")]
    if not 0<len(commands)<12000:
        raise ValueError("physical trial outside frozen bounded step count")
    model=mj.MjModel.from_xml_path(str(dst/"model.xml"))
    d=mj.MjData(model)
    set_initial(mj,model,d,initial)
    track=Phase(config["engineering_guards"]["persistent_bilateral_min_s"])
    monitor=Contacts(mj,model,config["engineering_guards"]["normal_force_positive_n"])
    initial_position=d.body("diagnostic_target").xpos.copy()
    initial_z=d.body("diagnostic_target").xmat.reshape(3,3)[:,2].copy()
    warning_counts=[int(w.number) for w in d.warning]
    path=root/"datasets/SIM_E01/physics_truth"/trial_id
    path.mkdir(parents=True,exist_ok=False)
    save(path/"trial_config.json",dict(trial_id=trial_id,run_id=run_id,
        model_path=config["model"]["model_path"],model_sha256=sha(dst/"model.xml"),
        physics_config_sha256=sha(dst/"physics_config.json"),static_preflight_sha256=sha(dst/"static_preflight.json"),
        controller="A position actuators from frozen offline sequence",dt_s=DT,nominal_camera_fps=FPS,
        initial_state_count=1,expected_state_writes_during_run=0,physical_cadence_defined_from_steps=True))
    samples={k:[] for k in ("time",*STATE_ARRAYS)}
    failure=None
    steps=0
    next_regular_index=0
    last_sample_step=-1
    current_mode="observe"
    start=time.monotonic()
    with (path/"steps.jsonl").open("x",encoding="utf-8") as dense, (path/"sampled_steps.jsonl").open("x",encoding="utf-8") as frames:
        def sample(truth,events,regular):
            nonlocal last_sample_step
            frame_id=len(samples["time"])
            row={**truth,"frame_id":frame_id,"timestamp_wall":now(),
                 "regular_sample":regular,"events":events}
            line(frames,row)
            samples["time"].append(float(d.time))
            for k in STATE_ARRAYS:
                samples[k].append(getattr(d,k).copy())
            last_sample_step=truth["step"]

        c=monitor.compute(d)
        truth=physics_truth(mj,model,d,0,track.name,current_mode,-1,c,run_id,trial_id)
        sample(truth,["S0"],True)
        line(dense,truth)
        next_regular_index=1
        for i,ctrl in enumerate(commands):
            if CANCELLED:
                failure=dict(type="cooperatively_paused",step=steps)
                break
            current_mode=str(modes[i])
            d.ctrl[:]=ctrl
            mj.mj_step(model,d)
            steps+=1
            warm=d.qacc_warmstart.copy()
            mj.mj_forward(model,d)
            d.qacc_warmstart[:]=warm
            c=monitor.compute(d)
            failure=guard(d,model,config,initial_position,initial_z,c,current_mode,warning_counts)
            events=track.update(steps,float(d.time),current_mode,c)
            if not failure and current_mode=="pregrasp_dwell" and modes[i+1]=="close":
                speed=float(np.max(np.abs(d.qvel[:6])))
                error=float(np.max(np.abs(d.qpos[:6]-ctrl[:6])))
                g=config["engineering_guards"]
                if speed<=g["pregrasp_joint_speed_max_rad_s"] and error<=g["pregrasp_joint_position_error_max_rad"]:
                    track.pregrasp_qualified=True
                    track.events["S2_confirmed"]=dict(step=steps,timestamp_sim=float(d.time),
                        max_joint_speed_rad_s=speed,max_tracking_error_rad=error)
                    events.append("S2_confirmed")
                else:
                    failure=dict(type="pregrasp_not_settled",max_joint_speed_rad_s=speed,max_tracking_error_rad=error)
            if failure:
                failure["step"]=steps
                events.append("failure")
            truth=physics_truth(mj,model,d,steps,track.name,current_mode,source[i],c,run_id,trial_id)
            line(dense,truth)
            regular=steps*FPS>=next_regular_index/DT - 1e-7
            if regular:
                next_regular_index+=1
            if regular or events:
                sample(truth,events,regular)
            if failure:
                break
        if last_sample_step!=steps:
            sample(truth,["final"],False)
    np.savez_compressed(path/"sample_states.npz",**{k:np.asarray(v) for k,v in samples.items()})
    completed=dict(S0=True,S1="S1" in track.events,S2=track.pregrasp_qualified,S3="S3" in track.events,
                   S4=track.bilateral_steps>=track.required_hold and "S4_confirmed" in track.events and failure is None)
    summary=dict(run_id=run_id,trial_id=trial_id,status="complete_S0_S4" if all(completed.values()) and not failure else "recorded_incomplete_or_failure",
        failure=failure,phase_pass=completed,events=track.events,actual_mj_step_count=steps,
        expected_mj_step_count=len(commands),sampling_frames=len(samples["time"]),
        regular_sampling_frames=next_regular_index,dense_full_truth_rows=steps+1,
        final_bilateral_hold_s=track.bilateral_steps*DT,maximum_bilateral_hold_s=track.max_bilateral_steps*DT,
        first_left_contact_step=track.first.get("left"),first_right_contact_step=track.first.get("right"),
        dt_s=DT,camera_fps=FPS,wall_seconds=time.monotonic()-start,physics_initialized_from_state_once=True,
        qpos_qvel_time_prescribed_during_physics=False,forward_only_recomputes_derived_data=True,
        model_xml_sha256=sha(dst/"model.xml"),physics_proxy_params_changed_after_freeze=False,
        files={name:sha(path/name) for name in ("sampled_steps.jsonl","sample_states.npz","steps.jsonl","trial_config.json")})
    save(path/"summary.json",summary)
    print(json.dumps(summary,ensure_ascii=False))

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--study-root",type=Path,required=True)
    commands=parser.add_subparsers(dest="command",required=True)
    commands.add_parser("freeze")
    commands.add_parser("preflight-existing")
    run_cmd=commands.add_parser("run")
    run_cmd.add_argument("--trial-id",required=True)
    run_cmd.add_argument("--run-id",required=True)
    args=parser.parse_args()
    root=args.study_root.resolve(strict=True)
    enforce_bound_scene(root)
    for k in ("trial_id","run_id"):
        if hasattr(args,k):
            name=getattr(args,k)
            if not name or any(c not in "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789-_" for c in name):
                raise ValueError("invalid experiment identifier")
    log=root/"logs/SIM_E01/physics"/(getattr(args,"trial_id",None) or args.command)
    log.mkdir(parents=True,exist_ok=False)
    os.chdir(log)
    os.environ["MUJOCO_GL"]="disable"
    sys.path[:0]=[str(BASE/"project/vendor/pyopengl_3_1_7"),str(BASE/"project/vendor/mujoco-3.2.3")]
    import mujoco as mj
    if mj.__version__!="3.2.3":
        raise ValueError("pinned MuJoCo 3.2.3 required")
    signal.signal(signal.SIGTERM,cancel)
    signal.signal(signal.SIGINT,cancel)
    if args.command=="freeze":
        freeze(root,mj)
    elif args.command=="preflight-existing":
        preflight_existing(root,mj)
    else:
        run(root,mj,args.trial_id,args.run_id)

if __name__=="__main__":
    main()
