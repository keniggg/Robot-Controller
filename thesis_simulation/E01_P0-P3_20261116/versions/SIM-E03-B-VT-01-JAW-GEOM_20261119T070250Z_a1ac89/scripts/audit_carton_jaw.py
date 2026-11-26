"""Verify and cite authored jaw geometry without loading a simulator."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import struct
import subprocess
import xml.etree.ElementTree as ET

ROOT = Path("/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116")
VERSIONS = ROOT/"versions"
E02 = VERSIONS/"SIM-E02-B_20261118T082354Z_1ba6ab"
SOURCE = Path("models/SIM_E02_B/carton_proxy")
CFG = ROOT/"source_snapshot/active_worktree"
ROBOT = CFG/"src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp"
PRIOR = VERSIONS/"SIM-E03-B-VT-01-PRIOR_20261119T042925Z_5343bf"


def need(condition, reason):
    if not condition:
        raise RuntimeError(reason)


def sha(path):
    digest=hashlib.sha256()
    with path.open("rb") as f:
        for block in iter(lambda:f.read(1<<20),b""):
            digest.update(block)
    return digest.hexdigest()


def load(path):
    return json.loads(path.read_text(encoding="utf-8"))


def dump(path, obj):
    with path.open("x",encoding="utf-8") as f:
        json.dump(obj,f,indent=2,ensure_ascii=False,allow_nan=False)
        f.write("\n")


def archived_inventory(folder):
    return dict(l.split("  ",1)[::-1] for l in (folder/"SHA256SUMS").read_text().splitlines())


def stl_metadata(path):
    raw=path.read_bytes()
    count,=struct.unpack_from("<I",raw,80)
    need(len(raw)==84+50*count,"Unexpected binary STL length")
    attrs=sum(struct.unpack_from("<H",raw,84+50*i+48)[0]!=0 for i in range(count))
    return {"binary_bytes":len(raw),"triangle_records":count,"header_nonzero_bytes":sum(bool(x) for x in raw[:80]),
            "nonzero_triangle_attribute_words":attrs,"length_unit_encoded":False}


def vector(elem, name):
    return [float(x) for x in elem.attrib[name].split()]


def mount(output):
    need(output.parent==VERSIONS and output.name.startswith("SIM-E03-B-VT-01-JAW-GEOM_"),
         "Expected isolated SSD audit directory")
    raw=subprocess.check_output(["findmnt","-J","-T",str(VERSIONS),"-o","TARGET,SOURCE,FSTYPE,UUID,OPTIONS"])
    dev,=json.loads(raw)["filesystems"]
    need(dev["target"]=="/home/zhuyupei/ssd_data" and dev["uuid"]=="32eb02e3-31f1-42c4-9b1a-6af81f5751e3" and
         dev["fstype"]=="ext4" and "rw" in dev["options"].split(","),"Expected writable verified SSD")
    return dev


def compute():
    inv=archived_inventory(E02)
    prior_inv=archived_inventory(PRIOR)
    inputs={}
    def bind(path, scope, folder=None, sealed=None):
        digest=sha(path)
        if sealed is not None:
            need(sealed[path.relative_to(folder).as_posix()]==digest,"Frozen source mismatch: "+str(path))
        inputs[str(path)]={"sha256":digest,"scope":scope,"matched_frozen_sums":sealed is not None}
        return digest

    def e02(rel, scope):
        return bind(E02/rel,scope,E02,inv)

    model_path=E02/SOURCE/"model.xml"
    model_sha=e02(SOURCE/"model.xml","authored carton proxy MJCF")
    e02(SOURCE/"physics_config.json","source, preserved authored model, and target collision definition")
    cfg=load(E02/SOURCE/"physics_config.json")
    needed=cfg["model"]["source_a_model_sha256"]
    ref=ROOT/"project/simulation/reference_scene/model.xml"
    need(ref==Path(cfg["model"]["source_a_model_path"]) and bind(ref,"matching A ancestor base scene")==needed,
         "Source A model identity changed")
    need(cfg["model"]["model_sha256"]==model_sha,"Config binding differs from frozen carton model")
    archive_preflight=SOURCE/"static_preflight.json"
    e02(archive_preflight,"legacy opening semantics, examined in place")
    preflight=load(E02/archive_preflight)
    e02("scripts/physics_fov_checked.py","contact logging, gripper gauge and fixed marker semantics")
    prior_record=PRIOR/"results/prior_coverage_summary.json"
    bind(prior_record,"status carry-over only",PRIOR,prior_inv)
    prior=load(prior_record)
    need(prior["original_gate_status"]=="BLOCKED_AT_GATE_1","Unexpected baseline gate status")

    xml=ET.parse(model_path).getroot()
    palm=xml.find(".//body[@name='Link6']")
    marker,=[g for g in palm.findall("geom") if g.attrib.get("pos")=="-0.0002 -0.0003 0.13118"]
    need(marker.attrib.get("contype")==marker.attrib.get("conaffinity")=="0","Marker became contact geometry")
    collider=xml.find(".//body[@name='diagnostic_target']/geom[@name='target_obb']")
    e02_geom=[]
    for side,body_name,axis_ref in (("left","Link7",[0,0,-1]),("right","Link8",[0,0,1])):
        mesh=xml.find(f"./asset/mesh[@name='{body_name}']")
        body=palm.find(f"./body[@name='{body_name}']")
        joint=body.find(f"./joint[@name='{side}_finger']")
        actuator=xml.find(f"./actuator/position[@joint='{side}_finger']")
        visual,collision=body.findall("geom")
        alphabet={"scale","refpos","refquat"}
        need(not alphabet.intersection(mesh.attrib) and
             all(not {"pos","quat","euler","axisangle","xyaxes","zaxis"}.intersection(g.attrib)
                 and g.attrib["mesh"]==body_name for g in (visual,collision)), "Authored transform changed")
        need(visual.attrib.get("contype")==visual.attrib.get("conaffinity")=="0" and
             visual.attrib.get("group")=="1" and collision.attrib.get("contype","1")=="1" and
             collision.attrib.get("conaffinity","1")=="1" and xml.find("default") is None,
             "Collision roles no longer match")
        mesh_file=mesh.attrib["file"]
        original=E02/SOURCE/"assets"/mesh_file
        mesh_hash=e02(SOURCE/"assets"/mesh_file,"frozen authored finger mesh")
        peers=(ref.parent/"assets"/mesh_file,
               CFG/"src/arm-mujoco/synriard/meshes/Alicia_D_v5_5"/mesh_file,
               CFG/"src/real-arm/alicia_d_descriptions/meshes"/mesh_file)
        for match in peers:
            need(bind(match,"byte-identical independent identity copy only")==mesh_hash,"A STL provenance differs")
        other=CFG/"src/arm-mujoco/synriard/meshes/Alicia_D_v5_6/gripper_50mm"/mesh_file
        wrong_hash=bind(other,"v5.6 50mm pad source, identity excluded")
        need(wrong_hash!=mesh_hash,"Unexpected equality with v5.6 hypothesis")
        metadata=stl_metadata(original)
        need(metadata["header_nonzero_bytes"]==metadata["nonzero_triangle_attribute_words"]==0,
             "STL payload contains possible extra tag metadata")
        need(vector(joint,"axis")==axis_ref and joint.attrib["type"]=="slide","Finger kinematic source changed")
        e02_geom.append({"side":side,"body":body_name,"parent":"Link6","mesh_filename":mesh_file,"mesh_sha256":mesh_hash,
            "mesh_metadata":metadata,"authored_mesh_to_body":{"translation_m":[0,0,0],"quaternion_wxyz":[1,0,0,0],
                                                               "implicit_coordinate_scale":[1,1,1]},
            "body_origin_at_zero_in_Link6_m":vector(body,"pos"),"body_rotation_at_zero_in_Link6_wxyz_authored":vector(body,"quat"),
            "joint_origin_in_body_m":vector(joint,"pos"),"joint_axis_in_body":vector(joint,"axis"),"joint_name":joint.attrib["name"],
            "joint_position_interval_m":vector(joint,"range"),"actuator_command_interval_m":vector(actuator,"ctrlrange"),
            "display_mesh_collision_disabled":dict(visual.attrib),
            "collidable_mesh":dict(collision.attrib),"matched_stl_files":[str(p) for p in peers],
            "excluded_v5_6_mesh_sha256":wrong_hash,"working_face_region":None,"working_center_body_m":None})

    src_sha=bind(ROBOT/"robot/finger_cad_separation.py","exact hash binding is active whole-mesh separation, not pad classification")
    bind(ROBOT/"grasp/gripper_geometry.py","authoritative local comparator for v5.6 pad only; carton local match verified separately")
    bind(CFG/"docs/verification/2026-09-29-lift-pad-cad-narrow-phase-scope.md","binds alternative pad to v5.6 50mm mesh hashes")
    bind(CFG/"simulation_validation/cad_aperture.py","native whole-mesh axial support distance scope; no sectional pad definition")
    bind(CFG/"src/real-arm/alicia_d_moveit/config/gazebo_alicia_D_v5_5.urdf","v5.5 registered STL placements and tool0 identity")
    contact_rel=Path("datasets/SIM_E02_B/physics_truth/view_contact_01/steps.jsonl")
    e02(contact_rel,"existing solver contacts, no new state or joint calculation")
    selected={(4961,"right"):20,(5308,"left"):18}
    found=[]
    with (E02/contact_rel).open(encoding="utf-8") as f:
        for line in f:
            r=json.loads(line)
            if r["step"] not in (4961,5308):
                continue
            for (step,side),geom_id in selected.items():
                if r["step"]==step:
                    c,=[v for v in r["contact_position_gt"][side] if v["geom1"]=="target_obb" and v["geom2"]==geom_id]
                    need(c["normal_force_n"]>0 and math.isfinite(c["distance_m"]),"Missing original force-qualified contact")
                    found.append({"step":step,"side":side,"existing_contact":c,
                                  "work_face_identifier_in_contact_record":False})
    need(len(found)==2,"Missing selected original contact records")
    return {
        "conclusion":"仍缺依据","geometry_binding_complete":False,
        "source_model_sha256":model_sha,"unit":"m in authored MJCF, raw STL contains no unit metadata",
        "transform_scope":"authored mesh-to-body mapping only; no engine compile or reconstruction",
        "fingers":e02_geom,
        "tool_marker":{"Link6_body_offset_m":vector(marker,"pos"),"purpose":"fixed visual reference; not an identified paired work-center midpoint"},
        "joint_coordinate_checks":{"state_evaluations_run":0,"source":"model.xml and legacy physics_fov_checked.py",
          "reported_joint_position_difference":"q_right-q_left [m], opening gauge",
          "nominal_opening_direction":"left joint more negative, right joint more positive",
          "nominal_left_to_right_motion_axis_in_Link6_approx":[0,-1,0],
          "scope":"nominal kinematic orientation only; not the verified line joining functional work centers",
          "reference_aperture_note":preflight["fingers_opening_definition"]},
        "existing_contact_receipts":{"file":str(E02/contact_rel),"target_collider":dict(collider.attrib),"events":found},
        "matching_active_mesh_contract":{"file":str(ROBOT/"robot/finger_cad_separation.py"),"sha256":src_sha,
          "interpretation":"byte-identified full mesh support and separation; does not label a region or center"},
        "required_bindings":[
            {"entry":"left and right working faces","status":"局部几何对应可复算，协议用途待绑定",
             "local_face_comparison":"pad_subpatch_correspondence.json",
             "evidence_needed":"bind the verified historical pad subpatch to the protocol in this specific carton proxy model; confirm facing functional regions and edge treatment"},
            {"entry":"left and right working centers","status":"待绑定",
             "evidence_needed":"named points or documented deterministic center convention in each finger body, tied to the two work-face regions"},
            {"entry":"grasp section and signed closing line","status":"待绑定",
             "evidence_needed":"frozen origin, section normal, left-to-right sign and whether the two working centers agree with the nominal slide direction"},
            {"entry":"working-center spacing and surface net gap","status":"未计算",
             "evidence_needed":"the identified facing pairs and section; freeze shared support, measurement location or range rule if nonparallel, stepped or no unique gap"},
        ],
        "local_pad_shape_comparison_separately_recorded":"pad_subpatch_correspondence.json",
        "grasp_section":None,"working_center_spacing_m":None,"working_face_axial_gap_m":None,
        "original_gate":"BLOCKED_AT_GATE_1","carton_dynamic_admission":"NOT_ENTERED","formal_m0_m6":"HOLD",
        "new_mj_steps":0,"new_dynamic_trials":0,"new_inference_calls":0,"new_rendered_frames":0,
        "new_model_compiles":0,"read_only_inputs_with_sha256":inputs}


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root",type=Path,help="Optional isolated SSD release. Without this prints the audit to stdout.")
    opt=p.parse_args()
    result=compute()
    if opt.root is None:
        print(json.dumps(result,ensure_ascii=False,indent=2))
    else:
        dev=mount(opt.root)
        opt.root.mkdir(exist_ok=False)
        dump(opt.root/"carton_jaw_geometry_audit.json",{"ssd_mount":dev,**result})
        print(opt.root)
