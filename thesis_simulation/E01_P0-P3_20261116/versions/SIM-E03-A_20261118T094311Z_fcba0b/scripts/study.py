"""Bind the SSD release and audit the targeted frozen SIM-E03-A sources."""
from datetime import datetime, timezone
import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import uuid

SSD=Path("/home/zhuyupei/ssd_data")
BASE=SSD/"大论文/E01_P0-P3_20261116"
VERSIONS=BASE/"versions"
E01=VERSIONS/"SIM-E01-01_20261118T043732Z_87707d"
E02A=VERSIONS/"SIM-E02-A_20261118T074737Z_40d724"
E02B=VERSIONS/"SIM-E02-B_20261118T082354Z_1ba6ab"
P0=VERSIONS/"SIM-E02-P0P1_20261118T052208Z_67d77e"
REPO=Path("/home/zhuyupei/alicia_wa_full")
WT=REPO/".worktrees/protocol-v3-upgrade"
CAL=Path("/home/zhuyupei/电子皮肤标定数据.png")
REF=BASE/"project/simulation/reference_scene"
REQUEST=Path("/home/zhuyupei/.codex/attachments/d8d3b5f3-539e-4f54-99bb-17d7973d1a8e/已粘贴的文本.txt")
EXPECTED_UUID="32eb02e3-31f1-42c4-9b1a-6af81f5751e3"


def require(test,message):
    if not test:
        raise RuntimeError(message)


def sha(p):
    h=hashlib.sha256()
    with Path(p).open("rb") as f:
        for blk in iter(lambda:f.read(1024*1024),b""):
            h.update(blk)
    return h.hexdigest()


def load(p):
    return json.loads(Path(p).read_text(encoding="utf-8"))


def save(p,data):
    with Path(p).open("x",encoding="utf-8") as f:
        json.dump(data,f,ensure_ascii=False,allow_nan=False,indent=2)
        f.write("\n")


def now():
    return datetime.now(timezone.utc)


def mount(path):
    result=subprocess.run(["findmnt","-J","-T",str(path),"-o","TARGET,SOURCE,FSTYPE,UUID,OPTIONS"],
                          check=True,text=True,capture_output=True,cwd="/tmp")
    m=json.loads(result.stdout)["filesystems"][0]
    require(m["target"]==str(SSD) and m["uuid"]==EXPECTED_UUID and m["fstype"]=="ext4" and
            "rw" in m["options"].split(","),"Required SSD binding is unavailable")
    require(shutil.disk_usage(path).free>1024**3,"SSD available space below 1 GiB")
    return m


def check_root(path):
    require(path.parent==VERSIONS and path.name.startswith("SIM-E03-A_"),"Not an independent version root")
    m=mount(path)
    saved=load(path/"audit/ssd_binding.json")["mount"]
    require(all(m[key]==saved[key] for key in ("target","source","fstype","uuid")),"SSD mount identity changed")


def seal_entries(root):
    return {name:h for h,name in (line.split("  ",1) for line in
            (root/"SHA256SUMS").read_text(encoding="utf-8").splitlines() if line.strip())}


def targeted_protection():
    e01manifest=E01/"sim_e01_experiment_manifest.json"
    e02amanifest=E02A/"sim_e02a_experiment_manifest.json"
    e02bmanifest=E02B/"sim_e02b_experiment_manifest.json"
    p0entry=P0/"results/SIM_E02/p0_acceptance.json"
    primary=(
        (E01,[e01manifest,E01/"models/SIM_E01/carton_nominal/model.xml",
              E01/"models/SIM_E01/carton_nominal/physics_config.json"]),
        (E02A,[e02amanifest,E02A/"configs/abstract_tactile_v1.json",E02A/"scripts/build_observations.py"]),
        (E02B,[e02bmanifest,E02B/"scripts/multimodal_b.py",
               E02B/"results/SIM_E02_B/split_and_shortcut_audit.json",
               E02B/"results/SIM_E02_B/multimodal_validation.json",
               E02B/"results/SIM_E02_B/p1_verification.json",
               *sorted((E02B/"reports").glob("SIM-E02-B_*.md"))]),
        (P0,[p0entry]),
    )
    frozen={}
    for root,paths in primary:
        items=seal_entries(root)
        frozen[str(root/"SHA256SUMS")]=sha(root/"SHA256SUMS")
        for p in paths:
            h=sha(p)
            require(h==items[str(p.relative_to(root))],"Prior key input digest mismatch: "+str(p))
            frozen[str(p)]=h
    p0=load(p0entry)
    require(p0["status"]=="BLOCKED" and p0["P1_started"] is False and sha(CAL)==p0["calibration_sha256"],
            "Real calibration gate or sealed image differs")
    models={}
    for p in (REF,REPO/"src/arm-mujoco/synriard/mjcf/Alicia_D_v5_6",WT/"src/arm-mujoco/synriard/mjcf/Alicia_D_v5_6"):
        models.update({str(x):sha(x) for x in sorted(p.rglob("*")) if x.is_file()})
    reference=str(REF/"model.xml")
    expected=load(E01/"source_snapshot/frozen_inputs.json")["files"][reference]["sha256"]
    require(models[reference]==expected,"Production A reference model has changed")
    git={}
    env=dict(os.environ,GIT_OPTIONAL_LOCKS="0")
    for p in (REPO,WT):
        git[str(p)]={name:subprocess.check_output(["git","-C",str(p),*args],text=True,cwd="/tmp",env=env)
                     for name,args in (("head",["rev-parse","HEAD"]),("status",["status","--porcelain=v1"]))}
    return dict(targeted_sealed_sha256=frozen,production_reference_model_files=models,
                original_calibration={str(CAL):sha(CAL)},real_calibration_P0="BLOCKED",repositories=git)


def bootstrap():
    src=Path(__file__).resolve(strict=True)
    m=mount(VERSIONS)
    start=now()
    root=VERSIONS/("SIM-E03-A_"+start.strftime("%Y%m%dT%H%M%SZ")+"_"+uuid.uuid4().hex[:6])
    root.mkdir()
    for rel in ("scripts","configs","datasets/derived","models","predictions","results","audit","reports",
                "figures/thesis_png","figures/thesis_pdf","logs/bootstrap_cwd","logs/data_cwd","logs/training_cwd",
                "logs/eval_cwd","logs/plots_cwd","logs/plots_verify_cwd","logs/seal_cwd",
                "environment","source_snapshot","presentation/windows"):
        (root/rel).mkdir(parents=True,exist_ok=True)
    os.chdir(root/"logs/bootstrap_cwd")
    save(root/"audit/ssd_binding.json",dict(mount=m,root=str(root),started_utc=start.isoformat(),
                                          free_bytes=shutil.disk_usage(root).free))
    shutil.copyfile(src,root/"scripts/study.py")
    shutil.copyfile(REQUEST,root/"source_snapshot/任务原文.txt")
    print(root,flush=True)
    evidence=targeted_protection()
    save(root/"audit/protected_inputs_start.json",evidence)
    print("Targeted predecessor and production anchors checked.",flush=True)


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bootstrap",action="store_true",required=True)
    parser.parse_args()
    bootstrap()
