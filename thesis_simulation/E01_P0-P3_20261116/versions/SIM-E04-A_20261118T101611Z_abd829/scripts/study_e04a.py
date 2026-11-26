"""Bind an independent SIM-E04-A release to the SSD and verify protected anchors."""
import argparse
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import uuid

HOME_DIR=Path("/home/zhuyupei")
SSD=HOME_DIR/"ssd_data"
PROJECT=SSD/"大论文/E01_P0-P3_20261116"
VERSIONS=PROJECT/"versions"
E03=VERSIONS/"SIM-E03-A_20261118T094311Z_fcba0b"
E02B=VERSIONS/"SIM-E02-B_20261118T082354Z_1ba6ab"
E02A=VERSIONS/"SIM-E02-A_20261118T074737Z_40d724"
E01=VERSIONS/"SIM-E01-01_20261118T043732Z_87707d"
P0=VERSIONS/"SIM-E02-P0P1_20261118T052208Z_67d77e"
CAL_UPDATE=VERSIONS/"SIM-E02-CAL-UPDATE_20261118T095138Z_7eaf7a"
REPO=HOME_DIR/"alicia_wa_full"
WT=REPO/".worktrees/protocol-v3-upgrade"
CAL_IMAGE=HOME_DIR/"电子皮肤标定数据.png"
TASK=HOME_DIR/".codex/attachments/cd76e0ea-9791-4b65-8f8d-0774c59718d2/已粘贴的文本.txt"
D=Path("datasets/SIM_E04_A")
R=Path("results/SIM_E04_A")
F=Path("figures/SIM_E04_A")
L=Path("logs/SIM_E04_A")
MOUNT_UUID="32eb02e3-31f1-42c4-9b1a-6af81f5751e3"


def now():
    return datetime.now(timezone.utc)


def need(ok,message):
    if not ok:
        raise ValueError(message)


def sha(p):
    h=hashlib.sha256()
    with Path(p).open("rb") as f:
        for buf in iter(lambda:f.read(1024*1024),b""):
            h.update(buf)
    return h.hexdigest()


def load(p):
    return json.loads(Path(p).read_text(encoding="utf-8"))


def jsonl(p):
    with Path(p).open(encoding="utf-8") as f:
        return [json.loads(row) for row in f if row.strip()]


def save(p,data):
    with Path(p).open("x",encoding="utf-8") as f:
        json.dump(data,f,indent=2,ensure_ascii=False,allow_nan=False)
        f.write("\n")


def mount(p):
    m=json.loads(subprocess.check_output(["findmnt","-J","-T",str(p),"-o","SOURCE,TARGET,FSTYPE,UUID,OPTIONS"],
                                         text=True,cwd="/tmp"))["filesystems"][0]
    need((m["target"],m["fstype"],m["uuid"])==(str(SSD),"ext4",MOUNT_UUID) and "rw" in m["options"].split(","),
         "Expected SSD write mount is unavailable")
    need(shutil.disk_usage(p).free>1024**3,"Insufficient free SSD space")
    return m


def check_root(p):
    need(p.parent==VERSIONS and p.name.startswith("SIM-E04-A_"),"Not an independent SIM-E04-A release")
    fixed=load(p/"audit/storage_binding.json")["mount"]
    live=mount(p)
    need(all(fixed[k]==live[k] for k in ("target","source","uuid","fstype")),"SSD binding changed")


def sealed(root):
    path=root/"SHA256SUMS"
    d={}
    for line in path.read_text(encoding="utf-8").splitlines():
        h,name=line.split("  ",1)
        need(name not in d,"Duplicate sealed member")
        d[name]=h
    return d


def protected_state():
    select={
        E03:("sim_e03a_experiment_manifest.json","configs/split_manifest.json",
             "configs/training_protocol.json","configs/feature_schema.json","configs/label_schema.json",
             "audit/reproduction_check/replay_verification.json","audit/model_causality.json",
             "results/prediction_manifest.json","results/training_manifest.json","results/reject_intervals.csv",
             "results/event_results.csv","scripts/train_replay.py","scripts/prepare_e03a_data.py",
             "reports/SIM-E03-A_因果接触状态估计原型验收报告.md","reports/SIM-E03-A_误判与事件延迟分析.md",
             *[f"models/fold_{i}/{name}" for i in range(3) for name in (
                 "R0.json","normalization.json","selection.json","M0_prototype.pt","M1_prototype.pt")]),
        E02B:("sim_e02b_experiment_manifest.json","scripts/multimodal_b.py",
              "results/SIM_E02_B/p1_verification.json","results/SIM_E02_B/p1_guard_revalidation.json"),
        E02A:("sim_e02a_experiment_manifest.json","configs/abstract_tactile_v1.json"),
        E01:("sim_e01_experiment_manifest.json","models/SIM_E01/carton_nominal/model.xml",
              "models/SIM_E01/carton_nominal/physics_config.json","source_snapshot/frozen_inputs.json"),
        P0:("results/SIM_E02/p0_acceptance.json",),
        CAL_UPDATE:("skin_calibration_experiment_manifest.json",),
    }
    input_digests={}
    indexes={}
    for root,names in select.items():
        indexed=sealed(root)
        indexes[str(root/"SHA256SUMS")]=sha(root/"SHA256SUMS")
        for rel in names:
            p=root/rel
            h=sha(p)
            need(h==indexed[rel],"Protected anchor differs: "+str(p))
            input_digests[str(p)]=h
    parked=load(P0/"results/SIM_E02/p0_acceptance.json")
    image=sha(CAL_IMAGE)
    need(parked["status"]=="BLOCKED" and not parked["P1_started"] and image==parked["calibration_sha256"],
         "Protected calibration identity or gate changed")
    ref=PROJECT/"project/simulation/reference_scene"
    production={}
    for path in (ref,REPO/"src/arm-mujoco/synriard/mjcf/Alicia_D_v5_6",WT/"src/arm-mujoco/synriard/mjcf/Alicia_D_v5_6"):
        production.update({str(p):sha(p) for p in sorted(path.rglob("*")) if p.is_file()})
    model=str(ref/"model.xml")
    need(production[model]==load(E01/"source_snapshot/frozen_inputs.json")["files"][model]["sha256"],
         "Protected production A model differs")
    env=dict(os.environ,GIT_OPTIONAL_LOCKS="0")
    git={str(rep):{k:subprocess.check_output(["git","-C",str(rep),*arg],text=True,env=env,cwd="/tmp")
         for k,arg in (("HEAD",["rev-parse","HEAD"]),("status",["status","--porcelain=v1"]))} for rep in (REPO,WT)}
    return dict(targeted_archive_sha256=input_digests,prior_manifest_sha256=indexes,source_image={str(CAL_IMAGE):image},
                production_A_sources=production,production_repositories=git,real_hardware_calibration_P0="BLOCKED")


def bootstrap():
    source=Path(__file__).resolve(strict=True)
    m=mount(VERSIONS)
    utc=now()
    root=VERSIONS/("SIM-E04-A_"+utc.strftime("%Y%m%dT%H%M%SZ")+"_"+uuid.uuid4().hex[:6])
    root.mkdir()
    for d in (D,R,F/"thesis_png",F/"thesis_pdf",L,"reports/SIM_E04_A","reports","configs","scripts","audit","source_snapshot"):
        (root/d).mkdir(parents=True,exist_ok=True)
    for d in ("bootstrap_cwd","replay_cwd","replay_verify_cwd","audit_cwd","safety_test_cwd","figure_cwd",
              "figure_rebuild_cwd","report_cwd","seal_cwd"):
        (root/L/d).mkdir()
    os.chdir(root/L/"bootstrap_cwd")
    save(root/"audit/storage_binding.json",dict(root=str(root),mount=m,started_utc=utc.isoformat(),
         free_bytes=shutil.disk_usage(root).free))
    shutil.copyfile(source,root/"scripts/study_e04a.py")
    shutil.copyfile(TASK,root/"source_snapshot/任务原文.txt")
    print(root,flush=True)
    save(root/"audit/protection_start.json",protected_state())
    print("Targeted frozen estimator/model/checkpoint and production hashes validated.",flush=True)


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bootstrap",action="store_true",required=True)
    parser.parse_args()
    bootstrap()
