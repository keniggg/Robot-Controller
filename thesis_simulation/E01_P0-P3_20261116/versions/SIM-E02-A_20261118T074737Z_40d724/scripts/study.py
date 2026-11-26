"""Initialize a SIM-E02-A release and check its read-only input boundaries."""
import argparse
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import uuid


VERSIONS = Path("/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116/versions")
E01 = VERSIONS/"SIM-E01-01_20261118T043732Z_87707d"
P0 = VERSIONS/"SIM-E02-P0P1_20261118T052208Z_67d77e"
REPO = Path("/home/zhuyupei/alicia_wa_full")
SOURCE_CAL = Path("/home/zhuyupei/电子皮肤标定数据.png")
SOURCE_CAL_SHA = "f77a1f8832194ccd0be0a381ee17193dde7ab29c2f27205c098c59cb790c2f1d"
SSD_UUID = "32eb02e3-31f1-42c4-9b1a-6af81f5751e3"
TRIALS = ("nominal_01", "nominal_02")
CONFIG = {
 "schema_version":1,"model":"r = F / (F + F_ref)","physics_dt_s":.002,
 "sample_every_steps":5,"max_sample_age_s":.040,"baseline_relative_response":0.,
 "measurement_unit":"dimensionless relative response",
 "scope":"abstract_simulation, relative bounded scalar per finger, no device calibration",
 "parameter_choice":"0.3 N yields intermediate response for both low and typical frozen positive forces; 0.1/0.6 N bracket this assumed scale",
 "source_force_unit":"N","source_force_scope":"positive target-side normal force on each finger; internally generated observation only",
 "timing":"use saved monotonically increasing step/time; as-of delivered sample, causal latest-past only",
 "quality":"observation expires after 0.040 s; no default zero after expiry",
 "random_seed":None,
 "conditions":{"nominal":{"reference_force_N":.3,"delay_steps":0,"dropping":None},
  "ref_low":{"reference_force_N":.1,"delay_steps":0,"dropping":None},
  "ref_high":{"reference_force_N":.6,"delay_steps":0,"dropping":None},
  "delay30":{"reference_force_N":.3,"delay_steps":15,"dropping":None},
  "drop_burst":{"reference_force_N":.3,"delay_steps":0,
    "dropping":{"period_ticks":50,"start_tick_mod":20,"end_tick_mod_inclusive":25}}},
 "assumed_fault_scope":"zero noise; deterministic nominal delivery, constant delay branch and event-independent burst losses; no physical sensor timing or noise claim"
}


def sha(path):
    h=hashlib.sha256()
    with Path(path).open("rb") as f:
        for part in iter(lambda:f.read(1024*1024),b""):
            h.update(part)
    return h.hexdigest()


def load(path):
    return json.loads(Path(path).read_text(encoding="utf-8"))


def save(path,data):
    with Path(path).open("x",encoding="utf-8") as f:
        json.dump(data,f,ensure_ascii=False,indent=2,allow_nan=False)
        f.write("\n")


def jsonl(path):
    with Path(path).open(encoding="utf-8") as f:
        return [json.loads(line) for line in f if line.strip()]


def repos():
    env=dict(os.environ,GIT_OPTIONAL_LOCKS="0")
    result={}
    for path in (REPO,REPO/".worktrees/protocol-v3-upgrade"):
        result[str(path)]={k:subprocess.check_output(["git","-C",str(path),*cmd],cwd="/tmp",env=env,text=True)
            for k,cmd in (("HEAD",["rev-parse","HEAD"]),("status",["status","--porcelain=v1"]))}
    important=[REPO/"src/real-arm/alicia_d_driver/src/alicia_d_driver_node.cpp",
        REPO/"AGENTS.md",
        REPO/".worktrees/protocol-v3-upgrade/src/alicia_flexible_grasp_supervisor/config/tactile.yaml"]
    return {"states":result,"protected_file_sha256":{str(p):sha(p) for p in important if p.is_file()}}


def mount(path):
    m=json.loads(subprocess.check_output(["findmnt","-J","-T",str(path),"-o",
        "TARGET,SOURCE,FSTYPE,UUID,OPTIONS"],cwd="/tmp",text=True))["filesystems"][0]
    if (m["target"],m["fstype"],m["uuid"])!=("/home/zhuyupei/ssd_data","ext4",SSD_UUID) or "rw" not in m["options"].split(","):
        raise RuntimeError(f"SSD write mount or identity mismatch {m}")
    if shutil.disk_usage(path).free<1024**3:
        raise RuntimeError("Insufficient free SSD space")
    return m


def check_root(root):
    if root.parent!=VERSIONS or not root.name.startswith("SIM-E02-A_"):
        raise ValueError("Expected independent SSD release")
    a=mount(root)
    b=load(root/"source_snapshot/storage_binding.json")["mount"]
    for k in ("target","source","uuid","fstype"):
        if a[k]!=b[k]:
            raise ValueError(f"Changed storage binding {k}")
    lock=load(root/"source_snapshot/design_freeze.json")
    if sha(root/"configs/abstract_tactile_v1.json")!=lock["parameter_sha256"]:
        raise ValueError("Frozen experiment parameters changed")


def seal_read(path):
    checks=path/"SHA256SUMS"
    count=0
    covered=set()
    for line in checks.read_text(encoding="utf-8").splitlines():
        expect,relative=line.split("  ",1)
        p=(path/relative).resolve(strict=True)
        p.relative_to(path)
        if p in covered:
            raise ValueError("Duplicate sealed file")
        covered.add(p)
        if sha(p)!=expect:
            raise ValueError("Historical mismatch "+str(p))
        count+=1
    return {"root":str(path),"SHA256SUMS":sha(checks),"verified_file_count":count}


def protected_state():
    e01=seal_read(E01)
    p0=seal_read(P0)
    if sha(SOURCE_CAL)!=SOURCE_CAL_SHA:
        raise ValueError("Original tactile calibration PNG differs from R0")
    gate=load(P0/"results/SIM_E02/p0_acceptance.json")
    if gate["status"]!="BLOCKED" or gate["P1_started"]:
        raise ValueError("Real calibration P0 status differs")
    return {"e01":e01,"p0":p0,"p0_status":"BLOCKED",
        "source_calibration_png":{"path":str(SOURCE_CAL),"sha256":SOURCE_CAL_SHA},"production":repos()}


def initialize(attachment):
    m=mount(VERSIONS)
    when=datetime.now(timezone.utc)
    root=VERSIONS/("SIM-E02-A_"+when.strftime("%Y%m%dT%H%M%SZ")+"_"+uuid.uuid4().hex[:6])
    root.mkdir()
    for d in ("configs","scripts","source_snapshot","logs","datasets/SIM_E02_A","results/SIM_E02_A",
              "figures","videos/SIM_E02_A","reports/SIM_E02_A"):
        (root/d).mkdir(parents=True)
    print(str(root),flush=True)
    os.chdir(root/"logs")
    save(root/"source_snapshot/storage_binding.json",{"mount":m,"backend":"ssd","root":str(root),
                                                       "initialized_utc":when.isoformat(),"free_bytes":shutil.disk_usage(root).free})
    shutil.copyfile(attachment,root/"source_snapshot/任务原文.txt")
    shutil.copyfile(__file__,root/"scripts/study.py")
    save(root/"source_snapshot/protection_start.json",protected_state())
    save(root/"configs/abstract_tactile_v1.json",CONFIG)
    save(root/"source_snapshot/design_freeze.json",{
      "parameter_sha256":sha(root/"configs/abstract_tactile_v1.json"),"before_generation":True,
      "frozen_utc":datetime.now(timezone.utc).isoformat(),"trials":TRIALS,
      "prior_model":"no physical step, use saved states","training":False,"sensor_hardware":False})
    print("Historical seals verified and assumed configuration frozen.",flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--task",type=Path,required=True)
    initialize(p.parse_args().task.resolve(strict=True))
