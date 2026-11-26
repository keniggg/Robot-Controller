"""Freeze and parse the named SIM-E02 calibration evidence without generating observations."""
import argparse
import csv
from datetime import datetime, timezone
from decimal import Decimal
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import uuid
from PIL import Image, __version__ as PIL_VERSION


PARENT = Path("/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116")
VERSIONS = PARENT/"versions"
REPO = Path("/home/zhuyupei/alicia_wa_full")
CAL = Path("/home/zhuyupei/电子皮肤标定数据.png")
DESKTOP = Path("/home/zhuyupei/Desktop")
E01 = VERSIONS/"SIM-E01-01_20261118T043732Z_87707d"
UUID = "32eb02e3-31f1-42c4-9b1a-6af81f5751e3"
TABLE_SHA = "f77a1f8832194ccd0be0a381ee17193dde7ab29c2f27205c098c59cb790c2f1d"
REFERENCES = ("0.5","1","2","3","5","7","10","12","16","20")
TRANSCRIPT = {
    "样品1": ("0.5","1.1","1.87","2.8","5.1","7.2","10.2","12.3","16.2","19.6"),
    "样品2": ("0.5","1","2","2.7","5.2","7.4","10.7","12","16.6","20.6"),
}
XB = [397,492,587,682,777,872,967,1062,1157,1252,1345]


def read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def save(path,data):
    with path.open("x",encoding="utf-8") as stream:
        json.dump(data,stream,indent=2,ensure_ascii=False,allow_nan=False)
        stream.write("\n")


def sha(path):
    h=hashlib.sha256()
    with Path(path).open("rb") as s:
        for part in iter(lambda:s.read(1024*1024),b""):
            h.update(part)
    return h.hexdigest()


def repo_state():
    env=dict(os.environ,GIT_OPTIONAL_LOCKS="0")
    return {str(repo):[subprocess.check_output(["git","-C",str(repo),*a],cwd="/tmp",text=True,env=env)
           for a in (["rev-parse","HEAD"],["status","--porcelain=v1"])]
           for repo in (REPO,REPO/".worktrees/protocol-v3-upgrade")}


def volume(path):
    m=json.loads(subprocess.check_output(["findmnt","-J","-T",str(path),"-o",
        "TARGET,SOURCE,FSTYPE,UUID,OPTIONS"],cwd="/tmp",text=True))["filesystems"][0]
    if (m["uuid"] != UUID or m["target"]!="/home/zhuyupei/ssd_data" or m["fstype"]!="ext4"
            or "rw" not in m["options"].split(",")):
        raise RuntimeError(f"Unexpected or read-only SSD mount {m}")
    if shutil.disk_usage(path).free < 512*1024**2:
        raise RuntimeError("Insufficient free space")
    return m


def verify(root):
    if root.parent != VERSIONS or not root.name.startswith("SIM-E02-P0P1_"):
        raise ValueError("Wrong isolated experiment root")
    current=volume(root)
    binding=read(root/"source_snapshot/storage_binding.json")["mount"]
    if any(current[k]!=binding[k] for k in ("uuid","target","source","fstype")):
        raise RuntimeError("SSD changed")


def inventory():
    desktop_matches=sorted(str(p) for p in DESKTOP.rglob("*") if "电子皮肤标定数据" in p.name)
    home_matches=sorted(str(p) for p in CAL.parent.iterdir() if "电子皮肤标定数据" in p.name)
    return {"requested_directory":str(DESKTOP),"actual_desktop_entries":sorted(p.name for p in DESKTOP.iterdir()),
            "matching_desktop_paths":desktop_matches,"matching_home_level_paths":home_matches,
            "selected_exact_named_candidate":str(CAL),"selected_file_not_in_Desktop":True}


def snapshot(root,attachment):
    backup=root/"inputs/tactile_calibration_original"
    out=backup/CAL.name
    before=CAL.stat()
    digest=sha(CAL)
    if digest!=TABLE_SHA:
        raise ValueError("PNG differs from the independently reviewed table")
    shutil.copyfile(CAL,out)
    after=CAL.stat()
    if sha(out)!=digest or sha(CAL)!=digest or (before.st_size,before.st_mtime_ns,before.st_ino)!=(
        after.st_size,after.st_mtime_ns,after.st_ino):
        raise ValueError("Source changed during copy")
    with Image.open(out) as image:
        image.load()
        if image.format!="PNG" or image.size!=(1345,225):
            raise ValueError("unexpected calibration image")
        image_info={"format":image.format,"image_size":list(image.size),"mode":image.mode,
                    "container_metadata":image.info}
    with (backup/"SHA256SUMS").open("x",encoding="utf-8") as f:
        f.write(f"{digest}  {out.name}\n")
    save(backup/"calibration_source_manifest.json",{"files":[{
        "original_path":str(CAL),"file_name":out.name,"original_file_bytes":before.st_size,
        "original_modified_at_utc":datetime.fromtimestamp(before.st_mtime,timezone.utc).isoformat(),
        "original_mtime_ns":before.st_mtime_ns,"original_sha256":digest,
        "snapshot_path":str(out.relative_to(root)),"snapshot_sha256":sha(out),"file_type":"image/png",
        "parser_and_version":{"image_decoder":"Pillow "+PIL_VERSION,
                              "cell_data":"independent visual transcription checked at integer magnification"},
        "parsed":True,"parsed_scope":"visible test table only",**image_info,
      }],"multiple_calibration_files_found":False,"source_search":inventory()})
    shutil.copyfile(attachment,root/"source_snapshot/任务原文.txt")


def prior_snapshot(root):
    files={}
    def add(p,scope):
        if p.is_file():
            files[str(p)]={"sha256":sha(p),"bytes":p.stat().st_size,"scope":scope}
    for repo in (PARENT,*[p for p in VERSIONS.iterdir() if p.name.startswith(("P3-R_","CARTON-","SIM-E01-01_"))]):
        for n in ("experiment_manifest.json","figure_manifest.json","data_lineage.csv","SHA256SUMS",
                  "carton_experiment_manifest.json","carton02_experiment_manifest.json","carton03_annotation_manifest.json",
                  "sim_e01_experiment_manifest.json","sim_e01_model_manifest.json"):
            add(repo/n,"prior version anchor")
    predecessor=E01/"models/SIM_E01/carton_nominal"
    for p in predecessor.rglob("*"):
        add(p,"prior model asset")
    layout=E01/"results/SIM_E01/statistics/tactile_layout_provenance.json"
    add(layout,"legacy tactile evidence")
    old=REPO/".worktrees/protocol-v3-upgrade"
    for name in ("config/tactile.yaml","gui/widgets/tactile_array_view.py","scripts/tactile_skin_node.py"):
        add(old/"src/alicia_flexible_grasp_supervisor"/name,"legacy production logic evidence")
    add(old/"docs/operations/2026-11-05-tactile-calibration.md","legacy test and invalid fixture evidence")
    save(root/"source_snapshot/protected_anchors.json",
         {"files":files,"count":len(files),"current_repositories":repo_state(),"predecessor_root":str(E01)})


def parse(root):
    result=root/"results/SIM_E02/calibration"
    rows=[]
    for i,force in enumerate(REFERENCES):
        for sample, values in TRANSCRIPT.items():
            y=[81,151] if sample=="样品1" else [152,223]
            rows.append({"sample_label":sample,"table_group":"整面测试","reference_load_as_printed":force+"N",
                "reference_load_N":force,"response_value_as_printed":values[i],
                "response_unit":"unknown","sensor_side":"unknown",
                "source_image_sha256":TABLE_SHA,
                "reference_cell_bbox_xyxy":f"{XB[i]+1},10,{XB[i+1]},80",
                "response_cell_bbox_xyxy":f"{XB[i]+1},{y[0]},{XB[i+1]},{y[1]}"})
    table=result/"whole_surface_reference_points.csv"
    with table.open("x",encoding="utf-8",newline="") as out:
        w=csv.DictWriter(out,fieldnames=list(rows[0]))
        w.writeheader(); w.writerows(rows)
    save(result/"calibration_model.json",{
        "source_type":"transcribed_reference_points","source_sha256":TABLE_SHA,"header":"力校准压力点",
        "evidence_scope":"whole-surface test, two unnamed specimens",
        "samples":list(TRANSCRIPT),"left_calibration":None,"right_calibration":None,
        "channel_calibration":None,"global_operational_calibration":None,
        "no_side_assignment":"sample labels are unbound to installed units",
        "experimental_reference_quantity":"force reference point","experimental_reference_unit":"N",
        "tested_reference_nodes_N":[float(v) for v in REFERENCES],
        "observed_response_unit":"unknown","raw_electrical_input":None,"tactile_value_si":None,
        "observation_table_path":str(table.relative_to(root)),"observation_table_sha256":sha(table),
        "lookup_policy":"exact specimen label and exact published reference point only",
        "operational_forward_or_inverse_transform":None,
        "loading":None,"unloading":None,"hysteresis":"unavailable","valid_operating_range":"unknown",
        "lowest_tested_reference_N":.5,"highest_tested_reference_N":20.0,
        "reference_nodes_do_not_define_a_continuous_calibrated_range":True,
        "zero_load_baseline":None,"saturation":None,"channel_failure_flags":None,
        "measured_rate_hz":None,"configured_rate_hz":None,"time_samples":0,"calibration_valid_for_P1":False})
    save(result/"tactile_channel_map.json",{
        "status":"unresolved_latest_calibration_has_no_channel_or_side_metadata",
        "source_sha256":TABLE_SHA,"left_count":None,"right_count":None,"total_count":None,
        "spatial_geometry_status":"unresolved","physical_channel_map":[],"algorithm_index_map":None,
        "mapping_field_schema":["side","channel_id","raw_channel_id","device_address","physical_index","valid","source",
                                "physical_position_mm","normal_direction","mounting_orientation"],
        "omission_reason":"no individual channels or links between samples and installed sides in selected source",
        "historic_mapping_kept_out_of_operational_config":True})
    # Assure the selected source table itself has the bin labels and unique pairs expected by exact lookup.
    assert len(rows)==len({(r["sample_label"],Decimal(r["reference_load_N"])) for r in rows})==20


def initialize(attachment):
    m=volume(VERSIONS)
    now=datetime.now(timezone.utc)
    root=VERSIONS/("SIM-E02-P0P1_"+now.strftime("%Y%m%dT%H%M%SZ")+"_"+uuid.uuid4().hex[:6])
    root.mkdir()
    for p in ("scripts","source_snapshot","inputs/tactile_calibration_original","results/SIM_E02/calibration","reports","logs"):
        (root/p).mkdir(parents=True)
    save(root/"source_snapshot/storage_binding.json",{"mount":m,"root":str(root),"backend":"ssd",
              "utc":now.isoformat(),"free_bytes":shutil.disk_usage(root).free})
    print(str(root),flush=True)
    os.chdir(root/"logs")
    shutil.copyfile(__file__,root/"scripts/p0_inputs.py")
    snapshot(root,attachment)
    prior_snapshot(root)
    parse(root)
    print("20 reference table nodes archived. No virtual output generated.",flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--task",type=Path,required=True)
    initialize(p.parse_args().task.resolve(strict=True))
