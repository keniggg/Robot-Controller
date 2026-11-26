"""Read the sealed finger sources and real trajectory without loading MuJoCo."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

VERSIONS = Path("/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116/versions")
SETTLE = "SIM-VT-SETTLE-03_20261119T161332Z_970a5b"
FIXTURE = "SIM-VT-FIXTURE-02_20261119T095348Z_f41a80"
BIND = "SIM-VT-CARTON-BIND-01_20261119T083830Z_b870d6"
REUSE = "SIM-REUSE-01_20261119T012026Z_3b8ebc"
REUSE_SRC = "source_snapshot/.worktrees/protocol-v3-upgrade/"


def read(path):
    return json.loads(path.read_bytes())


def sha(path):
    digest = hashlib.sha256()
    with path.open("rb") as f:
        for b in iter(lambda:f.read(1024 * 1024), b""):
            digest.update(b)
    return digest.hexdigest()


def seals(base):
    return dict((p, h) for h, p in (line.split("  ",1) for line in (base/"SHA256SUMS").read_text().splitlines()))


def plain_save(path, value):
    path.write_text(json.dumps(value,ensure_ascii=False,indent=2,allow_nan=False)+"\n",encoding="utf-8")


def parse_vec(v):
    return [float(x) for x in v.split()]


def axis_from_x_quat(values, signed_z):
    w,x,y,z = values
    assert y == z == 0.
    theta = 2*math.atan2(x,w)
    return [0.,-signed_z*math.sin(theta),signed_z*math.cos(theta)],theta


def main(out):
    for sub in ("audit","evaluation"):
        (out/sub).mkdir(parents=True,exist_ok=True)
    a, b, d, e = [VERSIONS/v for v in (SETTLE,FIXTURE,BIND,REUSE)]
    frozen = {x:seals(x) for x in (a,b,d,e)}
    old_provenance = read(a/"runs/native_rejection/native/provenance.json")
    spec = [
        ("mjcf",a,"characterization/physical/scene/model.xml", "actual restored model"),
        ("mjcf_asset_left",a,"characterization/physical/scene/assets/Link7.STL","left collision STL"),
        ("mjcf_asset_right",a,"characterization/physical/scene/assets/Link8.STL","right collision STL"),
        ("physical_state",a,"characterization/physical/physically_settled_initial_state.json","actual 128-step full state"),
        ("trajectory",a,"characterization/physical/trajectory.jsonl","actual read-only historical trajectory"),
        ("settling_receipt",a,"characterization/physical/settling_result.json","historical dynamics receipt"),
        ("post_settle",a,"characterization/restore/post_settle_revalidation.json","historical independent restore"),
        ("native_reply",a,"runs/native_rejection/native_measured_state_rejection.json","actual native input guard reply"),
        ("native_query_raw",a,"runs/native_rejection/native/queries.jsonl","raw native request/reply"),
        ("native_provenance",a,"runs/native_rejection/native/provenance.json","exact URDF and SRDF used"),
        ("native_config",a,"runs/native_rejection/native/native_configuration.json","position overrides absent; native planning limits transport"),
        ("native_ready",a,"runs/native_rejection/native/startup_readiness.json","neutral readiness; not measured collision"),
        ("original_mjcf_model_audit",a,"characterization/physical/model_audit.json","compiled original control and joint limit evidence"),
        ("fixture_contract",b,"configs/fixed_fixture_contract.json","synthetic fixed installation contract"),
        ("fixture_nominal_scene",b,"configs/scene.json","old world transforms, nominal only"),
        ("fixture_core",b,"source/moveit_native_core_fixture.cpp","C++ guard order"),
        ("fixture_core_build",b,"source/native_build/results.json","original native binary identity"),
        ("original_native",e,REUSE_SRC+"simulation_validation/moveit_native_core.cpp","original source hard request cap"),
        ("native_urdf",e,Path(old_provenance["robot"]["path"]).relative_to(e).as_posix(),"original explicit source; axis, offset and hard model limits"),
        ("native_srdf",e,Path(old_provenance["srdf"]["path"]).relative_to(e).as_posix(),"original planning group and ACM"),
        ("native_moveit",e,REUSE_SRC+"simulation_validation/native_moveit.py","native pipe transport; position bounds not rewritten"),
        ("native_commander",e,REUSE_SRC+"simulation_validation/native_commander.py","driver full-command aperture conversion gap/2"),
        ("servo_owner",e,REUSE_SRC+"tools/mujoco_digital_twin_server.py","persistent ctrl write and source PD"),
        ("dynamic_model",e,REUSE_SRC+"simulation_validation/a_dynamic_model.py","same-model actuator control cap and signed targets"),
        ("aperture",e,REUSE_SRC+"simulation_validation/cad_aperture.py","CAD vertex projection, not coordinate subtraction"),
        ("a_model_semantics",e,REUSE_SRC+"simulation_validation/a_model_semantics.py","soft equality and adjacent ACM semantics"),
        ("virtual_execution",e,REUSE_SRC+"simulation_validation/virtual_execution.py","SDK command and feedback interfaces"),
        ("settle_worker",a,"source/worktree/simulation_validation/a_physics_worker.py","actual uses CAD gap and measured feedback"),
        ("settle_guards",a,"source/worktree/simulation_validation/research_carton_settling.py","actual joint/control/CAD bounds audited independently"),
        ("gripper_commander",e,REUSE_SRC+"src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/robot/gripper_commander.py","public aperture target [0,0.05]"),
    ]
    sources = {}
    for label, base, rel, purpose in spec:
        path = base / rel
        digest = sha(path)
        assert digest == frozen[base][rel], label
        sources[label] = dict(path=str(path), sha256=digest, purpose=purpose, verified_against=str(base/"SHA256SUMS"))
    for label, p in (("native_urdf","robot"),("native_srdf","srdf")):
        assert old_provenance[p]["sha256"]==sources[label]["sha256"]
    for label,name in (("native_moveit","native_moveit.py"),("dynamic_model","a_dynamic_model.py"),
                       ("aperture","cad_aperture.py"),("virtual_execution","virtual_execution.py"),
                       ("a_model_semantics","a_model_semantics.py")):
        path=a/"source/worktree/simulation_validation"/name
        assert sha(path)==sources[label]["sha256"],label
        sources[label]["frozen_settle03_alias"]=str(path)
    plain_save(out/"audit/gripper_source_inventory.json",sources)
    mj = ET.parse(sources["mjcf"]["path"]).getroot()
    urdf = ET.parse(sources["native_urdf"]["path"]).getroot()
    srdf = ET.parse(sources["native_srdf"]["path"]).getroot()
    physical = read(Path(sources["post_settle"]["path"]))
    archived_snapshot = read(Path(sources["physical_state"]["path"]))
    real = physical["recomputed"]
    manifest = read(Path(sources["fixture_contract"]["path"]))
    assert sha(Path(sources["mjcf"]["path"])) == archived_snapshot["model_sha256"] == physical["model_sha256"]
    assert len(archived_snapshot["qpos"]) == 15 and len(archived_snapshot["qvel"]) == 14
    result = []
    for col, (link,name) in enumerate((("Link7","left_finger"),("Link8","right_finger")),6):
        X=mj.find(".//body[@name='%s']"%link)
        M=X.find("joint[@name='%s']"%name)
        U=urdf.find("joint[@name='%s']"%name)
        R=U.find("origin")
        joint=U.find("limit")
        actuator=mj.find("./actuator/position[@joint='%s']"%name)
        assert M.get("type")=="slide" and U.get("type")=="prismatic"
        ma,ua=[parse_vec(k) for k in (M.get("axis"), U.find("axis").get("xyz"))]
        assert ma==ua
        mj_axis, theta=axis_from_x_quat(parse_vec(X.get("quat")),ma[2])
        ux=parse_vec(R.get("rpy"))[0]
        urdf_axis=[0.,-ua[2]*math.sin(ux),ua[2]*math.cos(ux)]
        q,v,ref,f=tuple(real[k][col] for k in ("robot_qpos","robot_qvel","actuator_position_reference","actuator_force"))
        assert q==archived_snapshot["qpos"][col] and v==archived_snapshot["qvel"][col] and ref==archived_snapshot["ctrl"][col]
        mj_range=parse_vec(M.get("range"));u_range=[float(joint.get(k)) for k in ("lower","upper")]
        assert mj_range==u_range and mj_range[0]<=q<=mj_range[1]
        assert U.find("parent").get("link")=="Grasp_base"
        ctrl=parse_vec(actuator.get("ctrlrange"))
        assert ctrl[0]<=ref<=ctrl[1]
        kp=float(actuator.get("kp"));kv=float(actuator.get("kv"))
        calculated=kp*(ref-q)-kv*v
        assert math.isclose(f,calculated,abs_tol=1e-14,rel_tol=0)
        result.append(dict(side=name.split("_")[0],joint=name,link=link,mj_local_axis=ma,urdf_local_axis=ua,
                 mj_palm_axis=mj_axis,urdf_palm_axis=urdf_axis,mj_origin_m=parse_vec(X.get("pos")),
                 urdf_origin_m=parse_vec(R.get("xyz")),mj_origin_quaternion_wxyz=parse_vec(X.get("quat")),
                 urdf_origin_rpy_rad=parse_vec(R.get("rpy")),mj_origin_x_angle_rad=theta,
                 transform_rounding_xyz_difference_m=[x-y for x,y in zip(parse_vec(X.get("pos")),parse_vec(R.get("xyz")))],
                 joint_range_m=mj_range,urdf_joint_range_m=u_range,actuator_control_range_m=ctrl,
                 source_archive_robot_vector_index=col,source_archive_qpos_m=q,source_archive_qvel_m_s=v,
                 ctrl_m=ref,servo_tracking_error_m=q-ref,source_actuator_force_n=f,calculated_pd_force_n=calculated))
    assert srdf.find("group[@name='hand']/joint").get("name")=="right_finger"
    assert srdf.find("group_state[@name='open']/joint").get("value")=="0.05"
    qL,qR=[a["source_archive_qpos_m"] for a in result]
    over=qR-.025
    assert over>0 and physical["native_projection"]["mismatch_to_urdf_mimic_m"]==qL+qR
    old_error=read(Path(sources["native_reply"]["path"]))["raw_native_response"]
    assert old_error==dict(error="50mm aperture exceeded",solved=False)
    rt=[json.loads(line) for line in Path(sources["trajectory"]["path"]).read_text().splitlines()]
    assert [x["step"] for x in rt]==list(range(129))
    both=[]
    for row in rt:
        l,r=row["robot_qpos"][6:];c1,c2=row["actuator_position_reference"][6:]
        assert (c1,c2)==(-.025,.025)
        both.append(dict(scope="frozen_simulated_actuator_measurement",source_step=row["step"],source_simulated_s=row["simulated_seconds"],
                    q_left_m=l,q_right_m=r,ctrl_left_m=c1,ctrl_right_m=c2,q_left_minus_ctrl_m=l-c1,
                    q_right_minus_ctrl_m=r-c2,exact_mimic_residual_m=l+r,coordinate_stroke_m=r-l,
                    CAD_projected_aperture_m=row["opening_m"],right_beyond_native_request_limit=r>.025))
    for label, records in (("gripper_source_mapping",result),("sealed_finger_feedback",both)):
        with (out/"evaluation"/(label+".csv")).open("w",newline="",encoding="utf-8") as f:
            w=csv.DictWriter(f,fieldnames=list(records[0]));w.writeheader()
            w.writerows({k:json.dumps(v,separators=(",",":")) if isinstance(v,list) else v for k,v in x.items()} for x in records)
    plain_save(out/"evaluation/gripper_semantics_audit.json",dict(
        scope="Frozen simulation-only. No new dynamics, planning, or FCL.",
        model_sha256=sources["mjcf"]["sha256"],source_group_id=archived_snapshot["source_group_id"],
        source_step=physical["source_step"],source_simulated_s=physical["source_simulated_seconds"],
        exact_measured_q_inside_both_models=True, original_native_request_right_cap_m=.025,
        original_native_request_right_cap_violation_m=over, exact_mimic_residual_m=qL+qR,
        symmetric_nominal_command_opening_m=.05, difference_of_joint_coordinates_m=qR-qL,
        cad_projected_aperture_m=real["opening_m"],first_right_over_step=next(t["source_step"] for t in both if t["right_beyond_native_request_limit"]),
        max_right_tracking=max(both,key=lambda t:t["q_right_minus_ctrl_m"]),native_result_archived=old_error,
        fixture_expiry_utc=manifest["expires_utc"], no_execution_authority=True,
        type_A="No sign/index/unit fault for actual right qpos. Native single-variable protocol loses the independent left measurement.",
        type_B="No MJCF/URDF mechanical range difference. The different native request/actuator control range limits a different quantity.",
        type_C="Right qpos outside original native per-side request range; still inside both frozen mechanical model ranges.",
        source_records="audit/gripper_source_inventory.json",joints=result))
    print("Gripper mapping: verified %d archived source files; %d feedback rows."%(len(sources),len(both)))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--output",type=Path,required=True)
    main(p.parse_args().output)
