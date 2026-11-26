"""Create and verify an isolated SSD release for read-only bridge preacceptance."""
import argparse
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import uuid

USER_HOME=Path("/home/zhuyupei")
SSD=USER_HOME/"ssd_data"
BASE=SSD/"大论文/E01_P0-P3_20261116"
VERSIONS=BASE/"versions"
E04=VERSIONS/"SIM-E04-A_20261118T101611Z_abd829"
E03=VERSIONS/"SIM-E03-A_20261118T094311Z_fcba0b"
E02B=VERSIONS/"SIM-E02-B_20261118T082354Z_1ba6ab"
E02A=VERSIONS/"SIM-E02-A_20261118T074737Z_40d724"
E01=VERSIONS/"SIM-E01-01_20261118T043732Z_87707d"
P0=VERSIONS/"SIM-E02-P0P1_20261118T052208Z_67d77e"
CAL=VERSIONS/"SIM-E02-CAL-UPDATE_20261118T095138Z_7eaf7a"
REPO=USER_HOME/"alicia_wa_full"
WT=REPO/".worktrees/protocol-v3-upgrade"
ORIGINAL_CAL=USER_HOME/"电子皮肤标定数据.png"
TASK=USER_HOME/".codex/attachments/11d65dca-d624-468a-a0d4-5e3c31a73ea4/已粘贴的文本.txt"
MOUNT_UUID="32eb02e3-31f1-42c4-9b1a-6af81f5751e3"


def need(x,detail):
    if not x:
        raise ValueError(detail)


def now():
    return datetime.now(timezone.utc)


def sha(p):
    h=hashlib.sha256()
    with Path(p).open("rb") as f:
        for b in iter(lambda:f.read(1024*1024),b""):
            h.update(b)
    return h.hexdigest()


def load(p):
    return json.loads(Path(p).read_text(encoding="utf-8"))


def rows(p):
    with Path(p).open(encoding="utf-8") as f:
        return [json.loads(line) for line in f if line.strip()]


def save(p,x):
    with Path(p).open("x",encoding="utf-8") as f:
        json.dump(x,f,indent=2,ensure_ascii=False,allow_nan=False)
        f.write("\n")


def mount(p):
    info=json.loads(subprocess.check_output(["findmnt","-J","-T",str(p),"-o","SOURCE,TARGET,FSTYPE,UUID,OPTIONS"],
                                            text=True,cwd="/tmp"))["filesystems"][0]
    need((info["target"],info["fstype"],info["uuid"])==(str(SSD),"ext4",MOUNT_UUID) and
         "rw" in info["options"].split(","),"Required SSD write mount is unavailable")
    need(shutil.disk_usage(p).free>1024**3,"SSD space is too small")
    return info


def check_root(p):
    need(p.parent==VERSIONS and p.name.startswith("SIM-E04-B-IFACE_"),"Expected independent version")
    current=mount(p)
    expected=load(p/"audit/storage_binding.json")["mount"]
    need(all(current[k]==expected[k] for k in ("target","source","uuid","fstype")),"Mount identity changed")


def sealed(root):
    paths={}
    for line in (root/"SHA256SUMS").read_text(encoding="utf-8").splitlines():
        h,name=line.split("  ",1)
        need(name not in paths,"Duplicate historical seal entry")
        paths[name]=h
    return paths


def protection():
    frozen={}
    tail={}
    for root in (E04,E03,E02B,E02A,E01,P0,CAL):
        index=sealed(root)
        tail[str(root/"SHA256SUMS")]=sha(root/"SHA256SUMS")
        if root==E04:
            selection=sorted(index)
        elif root==E03:
            selection=[rel for rel in index if rel.startswith(("models/","configs/")) or rel in
                       ("sim_e03a_experiment_manifest.json","results/prediction_manifest.json","results/training_manifest.json")]
        elif root==E02B:
            selection=[rel for rel in index if rel.startswith("models/SIM_E02_B/carton_proxy/") or rel in
                       ("sim_e02b_experiment_manifest.json","results/SIM_E02_B/p1_guard_revalidation.json",
                        "results/SIM_E02_B/p1_verification.json")]
        elif root==E02A:
            selection=["sim_e02a_experiment_manifest.json","configs/abstract_tactile_v1.json"]
        elif root==E01:
            selection=["sim_e01_experiment_manifest.json","models/SIM_E01/carton_nominal/model.xml",
                       "models/SIM_E01/carton_nominal/physics_config.json","source_snapshot/frozen_inputs.json"]
        elif root==P0:
            selection=["sim_e02_experiment_manifest.json","results/SIM_E02/p0_acceptance.json"]
        else:
            selection=["skin_calibration_experiment_manifest.json"]
        need(selection,"An input release has no stored anchors")
        for name in selection:
            p=(root/name).resolve(strict=True)
            need(root in p.parents and sha(p)==index[name],"Protected digest differs: "+str(p))
            frozen[str(p)]=index[name]
    cal=load(P0/"results/SIM_E02/p0_acceptance.json")
    image=sha(ORIGINAL_CAL)
    need(cal["status"]=="BLOCKED" and cal["calibration_sha256"]==image,"Calibration input or status changed")
    ref=BASE/"project/simulation/reference_scene"
    model={}
    for d in (ref,REPO/"src/arm-mujoco/synriard/mjcf/Alicia_D_v5_6",WT/"src/arm-mujoco/synriard/mjcf/Alicia_D_v5_6"):
        model.update({str(x):sha(x) for x in sorted(d.rglob("*")) if x.is_file()})
    ref_model=str(ref/"model.xml")
    need(model[ref_model]==load(E01/"source_snapshot/frozen_inputs.json")["files"][ref_model]["sha256"],
         "Production reference model altered")
    env=dict(os.environ,GIT_OPTIONAL_LOCKS="0")
    repo={str(d):{k:subprocess.check_output(["git","-C",str(d),*args],text=True,cwd="/tmp",env=env)
         for k,args in (("head",["rev-parse","HEAD"]),("status",["status","--porcelain=v1"]))} for d in (REPO,WT)}
    return dict(release_seals=tail,selected_archive_files=frozen,production_models=model,repositories=repo,
                original_calibration={str(ORIGINAL_CAL):image},real_calibration_P0="BLOCKED")


def bootstrap():
    src=Path(__file__).resolve(strict=True)
    m=mount(VERSIONS)
    stamp=now()
    root=VERSIONS/("SIM-E04-B-IFACE_"+stamp.strftime("%Y%m%dT%H%M%SZ")+"_"+uuid.uuid4().hex[:6])
    root.mkdir()
    for d in ("bridge","configs","scripts","tests","logs","audit","results","figures/thesis_png","figures/thesis_pdf",
              "reports","models","datasets","source_snapshot"):
        (root/d).mkdir(parents=True,exist_ok=True)
    for d in ("bootstrap_cwd","model_cwd","static_feedback_cwd","tests_cwd","replay_cwd","figures_cwd",
              "figures_rebuild_cwd","reports_cwd","seal_cwd"):
        (root/"logs"/d).mkdir()
    os.chdir(root/"logs/bootstrap_cwd")
    save(root/"audit/storage_binding.json",dict(root=str(root),mount=m,started_utc=stamp.isoformat(),
         free_bytes=shutil.disk_usage(root).free))
    shutil.copyfile(src,root/"scripts/study_iface.py")
    shutil.copyfile(TASK,root/"source_snapshot/任务原文.txt")
    print(root,flush=True)
    result=protection()
    save(root/"audit/protection_start.json",result)
    print(f"Verified {len(result['selected_archive_files'])} protected archive files and production anchors.",flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--bootstrap",action="store_true",required=True)
    p.parse_args()
    bootstrap()
