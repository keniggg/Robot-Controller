"""Prepare a sealed evidence-only scene. There is deliberately no token or query path."""
import argparse
from collections import Counter
from datetime import datetime, timezone
import hashlib
import itertools
import json
from pathlib import Path
import struct
import xml.etree.ElementTree as ET

PARENT = Path("/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116/versions") / "SIM-VT-STATE-BRIDGE-01_20261120T015318Z_72ccf9"
SOURCES = {
    "model": ("models/frozen_scene/model.xml", "f2dc05fafac156151564496982ebadad54f828720a2fc76e673458cd1a8fae57"),
    "restore_inputs": ("configs/restore_inputs_v3.json", "ccad83666f896752883dc6ca0a4d9d79adf20730a62efdc74a47b6b0fa890dcf"),
    "p0_restore": ("runs/restore_v3/restore_identity.json", "f61a1752937fb71651da8b536e14f76636de6a586edf3c9315242c12716cdbfe"),
    "snapshot": ("evidence/parent/settled_snapshot.json", "842f4a92b8be32bf86d3b13a89c1d37fd0b4742e0a0ba429d48b5a97977a090f"),
    "support_restore": ("evidence/parent/post_settle_revalidation.json", "2e2e642e1fe5832dbf600dfe07b668fa7eb9405864c11601579802a5fc7c95ac"),
    "old_contract": ("evidence/parent/fixed_fixture_contract.json", "fdbcce44300b443f5b23293dc5218bf2914850c80388d558842f826b4752c9eb"),
    "old_scene": ("evidence/parent/fixture_scene.json", "71ba37dce03b4dc57d86ef98e5728574159c7225a005e98a7ec3efabecd7636d"),
    "urdf": ("evidence/mapping_inputs/native_model.urdf", "7812d6b69e854ed9f37b4e3cbd813ecd53dab3504065b2d04d287abc6fd852e0"),
    "srdf": ("evidence/source_excerpt/native_srdf__alicia_d_descriptions.srdf", "ac14d9a4de083d30444b3c8e762bc166a61382ec334ac455a93ac792ae6a42c2"),
}
ALLOWED_PAIR = ["base_link", "observed_support"]
JOINTS = [f"Joint{i}" for i in range(1, 7)] + ["left_finger", "right_finger"]
LINKS = ["base_link"] + [f"Link{i}" for i in range(1, 9)] + ["Grasp_base"]
SOURCE_RUN = "SIM-VT-SETTLE-03_20261119T161332Z_970a5b_physical"
SOURCE_TIME = 0.25600000000000017


def need(condition, reason):
    if not condition:
        raise ValueError(reason)


def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def json_at(p):
    return json.loads(p.read_bytes())


def write(p, payload):
    p.parent.mkdir(parents=True, exist_ok=True)
    with p.open("x", encoding="utf-8") as stream:
        stream.write(json.dumps(payload, ensure_ascii=False, indent=2, allow_nan=False) + "\n")


def ref(root, rel):
    p = root / rel
    return {"path": str(p), "sha256": sha(p)}


def pose(xyz):
    return [1., 0., 0., xyz[0], 0., 1., 0., xyz[1], 0., 0., 1., xyz[2], 0., 0., 0., 1.]


def numbers(xml, field, default=None):
    return list(map(float, xml.get(field, default).split()))


def stl(path):
    raw = path.read_bytes()
    n = struct.unpack_from("<I", raw, 80)[0]
    need(len(raw) == 84 + n * 50, "Expected a binary STL")
    triangles = Counter()
    for idx in range(n):
        row = struct.unpack_from("<12fH", raw, 84 + idx * 50)
        triangles[tuple(sorted((row[3:6], row[6:9], row[9:12])))]+=1
    v = [p for face in triangles for p in face]
    return (triangles, dict(sha256=sha(path), triangles=n,
                raw_local_min_m=[min(x[i] for x in v) for i in range(3)],
                raw_local_max_m=[max(x[i] for x in v) for i in range(3)]))


def locate(parent, sources):
    for key, (rel, expected) in SOURCES.items():
        p = parent / rel
        need(sha(p) == expected, key + " source changed")
        sources[key] = {"from_parent": rel, "path": str(p), "sha256": expected}
    return {k: parent / v[0] for k,v in SOURCES.items()}


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--parent", type=Path, default=PARENT)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--as-of-utc", required=True, help="Archived preparation timestamp; not an expiry extension")
    args=parser.parse_args()
    now=datetime.fromisoformat(args.as_of_utc.replace("Z", "+00:00"))
    need(now.tzinfo is not None, "Time zone is required")
    sources={}
    p=locate(args.parent.resolve(strict=True), sources)
    initial=json_at(p["old_scene"])
    old=json_at(p["old_contract"])
    r=json_at(p["p0_restore"])
    s=json_at(p["snapshot"])
    a=json_at(p["support_restore"])
    need(old["allowed_pair"]==ALLOWED_PAIR and old["scope"]=="synthetic_simulation_only"
         and old["expires_utc"]=="2026-11-20T00:00:00Z"
         and now.astimezone(timezone.utc)>=datetime.fromisoformat(old["expires_utc"].replace("Z","+00:00"))
         and not old["real_installation_calibrated"], "Historical contract identity/time differs")
    need(r["source_run_id"]==s["source_run_id"]==a["source_run_id"]==SOURCE_RUN
         and r["source_step"]==s["source_step"]==a["source_step"]==128
         and r["simulation_time_s"]==s["source_simulated_seconds"]==a["source_time_preserved"]==SOURCE_TIME,
         "Not frozen SETTLE-03 step/time")
    need(r["status"]=="STATE_RESTORE_IDENTITY_PASS" and a["passed"]
         and r["exact_full_vector_after_forward"] and not r["physics_integrations"] and not r["execution_authority"],
         "Source restoration is not an exact audit")
    need(r["model_sha256"]==s["model_sha256"]==old["model"]["sha256"]==sources["model"]["sha256"]
         and r["scene_sha256"]==s["scene"]["sha256"]==old["scene"]["sha256"]==sources["old_scene"]["sha256"]
         and r["fixture_sha256"]==s["fixture"]["sha256"]==sources["old_contract"]["sha256"]
         and old["native_robot_urdf"]["sha256"]==sources["urdf"]["sha256"], "Parent hashes inconsistent")
    need(r["readback_integrated_state"]==s["state"]
         and r["persistent_state"]["qpos"]==s["qpos"], "Inconsistent source qpos")
    q={name:r["robot_joints"][name]["qpos"] for name in JOINTS}
    need(all(q[name]==s["qpos"][r["robot_joints"][name]["qpos_address"]] for name in JOINTS),
         "Named positions do not match archived qpos")
    srdf=ET.parse(p["srdf"]).getroot()
    enabled=[x.attrib for x in srdf.findall("enable_collisions")]
    disabled=[x.attrib for x in srdf.findall("disable_collisions")]
    need(not any(sorted((x["link1"], x["link2"])) == sorted(ALLOWED_PAIR) for x in disabled+enabled),
         "Historical fixture pair unexpectedly already in SRDF")
    mjcf=ET.parse(p["model"]).getroot()
    urdf=ET.parse(p["urdf"]).getroot()
    world=mjcf.find("worldbody")
    xml_assets={mesh.get("name"):mesh for mesh in mjcf.findall("./asset/mesh")}
    all_asset_inputs=json_at(p["restore_inputs"])["assets"]
    parent=args.parent.resolve(strict=True)
    asset_map={}
    for x in all_asset_inputs:
        local=x["local_path"]
        need(sha(parent/local)==x["sha256"],"Asset changed: "+local)
        asset_map[Path(local).name]=ref(parent,local)
    need(old["base_link"]["fixed_world"]==pose([0.,0.,0.])
         and asset_map["base_link.STL"]["sha256"]==old["base_link"]["stl_sha256"], "Base is not identical and fixed")
    need(any(g.get("mesh")=="base_link" and g.get("contype","1")=="1" for g in world.findall("geom")),
         "Base collision geometry missing")
    mesh_comparison=[]
    for name in LINKS:
        body=world if name=="base_link" else (world.find(".//body[@name='Link6']") if name=="Grasp_base" else
                                                world.find(".//body[@name='%s']" % name))
        collidable=[g for g in body.findall("geom") if g.get("mesh")==name and g.get("contype","1")=="1"]
        l=urdf.find("./link[@name='%s']"%name)
        native=l.findall("collision")
        need(len(collidable)==len(native)==1, "corresponding geometry cardinality changed: "+name)
        mesh=native[0].find("./geometry/mesh")
        mj_file=xml_assets[name].get("file")
        ur_file=Path(mesh.get("filename")).name
        need(xml_assets[name].get("scale","1 1 1")=="1 1 1" and mesh.get("scale","1 1 1")=="1 1 1",
             "mesh scale changed: "+name)
        mesh_comparison.append(dict(link=name, mjcf_collidable=asset_map[mj_file],
                urdf_contracted_mesh_basename=ur_file, urdf_source_copy=asset_map[ur_file],
                source_bytes_equal=asset_map[mj_file]["sha256"]==asset_map[ur_file]["sha256"]))
    different=[m for m in mesh_comparison if not m["source_bytes_equal"]]
    need([m["link"] for m in different]==["Grasp_base"],"Unexpected collision mesh comparison result")
    old_tris, old_bounds=stl(parent/"models/frozen_scene/assets/Grasp_base.STL")
    new_tris, new_bounds=stl(parent/"models/frozen_scene/assets/Grasp_base_measured_camera.STL")
    mesh_surface=dict(urdf=old_bounds,mjcf=new_bounds,
                      facets_only_in_urdf=sum((old_tris-new_tris).values()),
                      facets_only_in_mjcf=sum((new_tris-old_tris).values()),
                      rationale="Exact unordered binary32 triangle vertex multisets, excluding STL headers/normals and triangle order")
    need(mesh_surface["facets_only_in_urdf"]>0 and mesh_surface["facets_only_in_mjcf"]>0 and
         old_bounds["raw_local_min_m"]!=new_bounds["raw_local_min_m"],"Mismatch not demonstrated by actual triangles")
    archived={x["id"]: x for x in initial["objects"]}
    measured={x["id"]: x for x in r["world_objects"]}
    need(set(archived)=={"observed_support","carton_work_support","diagnostic_target"} and
         set(measured)=={"observed_support","carton_work_support"},"Environmental geometry set differs")
    for ID, bodyname, geomname in [("observed_support","fixed_base_mount","fixed_base_mount_geom"),
                                  ("carton_work_support","detected_support","carton_work_support_geom")]:
        b=world.find("./body[@name='%s']"%bodyname)
        g=b.find("./geom[@name='%s']"%geomname)
        need(g.get("type")=="box" and b.get("pos","0 0 0")=="0 0 0"
             and [2*x for x in numbers(g,"size")]==measured[ID]["size_m"]
             and measured[ID]["transform"]==pose(numbers(g,"pos"))
             and not b.findall("joint") and
             archived[ID]==old[ID]["geometry"]==dict(id=ID,type="box",size=measured[ID]["size_m"],transform=measured[ID]["transform"]),
             ID+" fixed geometry changed")
    target=r["carton_free_joint"]["current_world_geom"]
    need(target==a["native_projection"]["diagnostic_target"]
         and target["id"]=="diagnostic_target" and target["type"]=="box"
         and target["size"]==archived["diagnostic_target"]["size"]==
             [2*x for x in numbers(world.find(".//geom[@name='target_obb']"),"size")]
         and target["transform"][11]==0.00588577111949851 and target["transform"][11]!=archived["diagnostic_target"]["transform"][11],
         "Target source differs from actual restored pose")
    # Axis-aligned frozen support; compare all box vertices without altering measured pose.
    hx,hy,hz=(x/2 for x in target["size"])
    vertices=[[sum(target["transform"][k*4+j]*v[j] for j in range(3))+target["transform"][k*4+3]
               for k in range(3)] for v in itertools.product((-hx,hx),(-hy,hy),(-hz,hz))]
    xmin,ymin,zmin=(min(v[i] for v in vertices) for i in range(3))
    xmax,ymax,zmax=(max(v[i] for v in vertices) for i in range(3))
    work=archived["carton_work_support"]
    ex,ey,z=work["transform"][3],work["transform"][7],work["transform"][11]
    sx,sy,sz=(x/2 for x in work["size"])
    margin=min(xmin-ex+sx,ex+sx-xmax,ymin-ey+sy,ey+sy-ymax)
    need(margin>0,"Restored world is inconsistent with finite worktop")
    bound={
        "model_hash":r["model_sha256"], "source_run_id":SOURCE_RUN,"source_step":128,
        "simulation_time":SOURCE_TIME,
    }
    scene={"kind":"measured_static_scene_candidate_no_authority", **bound,
           "objects":[target,archived["observed_support"],archived["carton_work_support"]],
           "planning_frame":"base_link","world_object_source":"independent readback of frozen SETTLE-03 step 128",
           "execution_authority":False,"fcl_query_authority":False}
    scene_path=args.output/"configs/observed_scene.json"
    write(scene_path,scene)
    request={"operation":"check_observed_state","state_kind":"measured_bilateral_joint_state",
             **bound, "scene_hash":sha(scene_path), "joint_positions":q,"units":{"prismatic":"m","revolute":"rad"},
             "objects":scene["objects"]}
    req_path=args.output/"configs/check_observed_state_request.json"
    write(req_path,request)
    report={"status":"BLOCKED","kind":"current_fixture_candidate_audit_no_token",
            "prepared_as_of_utc":now.isoformat(), "physical_geometry_static_precheck":"PASS",
            "current_fixture_contract":"NOT_ISSUED", "collision_query_authority":False,
            "execution_authority":False,"command_authority":False,"new_fcl_checks":0,"physics_steps":0,
            "reason_codes":["COLLISION_MESH_GRASP_BASE_MEASURED_VS_FROZEN_URDF_MISMATCH",
                            "HISTORICAL_FIXTURE_EXPIRED"],
            "bound_state":bound,"scene":{"path":"configs/observed_scene.json","sha256":sha(scene_path)},
            "request":{"path":"configs/check_observed_state_request.json","sha256":sha(req_path)},
            "source_file_identities":sources,"asset_identities":asset_map,
            "historical_fixture":{"sha256":sources["old_contract"]["sha256"],"expired_utc":old["expires_utc"],
                                  "historical_only":True,"reused_as_token":False},
            "sole_possible_allowed_pair_for_future_qualified_contract":ALLOWED_PAIR,
            "srdf_disabled_pairs":disabled,"srdf_enabled_pairs":enabled,
            "collision_mesh_comparison":mesh_comparison,"grasp_base_surface_evidence":mesh_surface,
            "target":{"z_actual_m":target["transform"][11],"z_nominal_archived_m":archived["diagnostic_target"]["transform"][11],
                      "target_world_aabb_m":[[xmin,ymin,zmin],[xmax,ymax,zmax]],"worktop_top_z_m":z+sz,
                      "xy_margin_m":margin,"geometric_overlap_depth_m":z+sz-zmin},
            "future_binding_requirements":["Reconcile and independently verify exact collision mesh and FK provenance.",
                "Pin the final static checker binary, model, untouched SRDF, scene bytes, observed request bytes and source state.",
                "Issue a current, short-lived permit consumed once by authorized static checker only; never use historical token."]}
    write(args.output/"audit/current_fixture_candidate.json",report)


if __name__=="__main__":
    main()
