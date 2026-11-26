"""Initialize and protect the independent SIM-E02-B release."""
import argparse
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import uuid

PARENT = Path("/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116")
VERSIONS = PARENT/"versions"
E01 = VERSIONS/"SIM-E01-01_20261118T043732Z_87707d"
E02A = VERSIONS/"SIM-E02-A_20261118T074737Z_40d724"
P0 = VERSIONS/"SIM-E02-P0P1_20261118T052208Z_67d77e"
C01 = VERSIONS/"CARTON-01_20261118T012933Z_fba230"
REPO = Path("/home/zhuyupei/alicia_wa_full")
WT = REPO/".worktrees/protocol-v3-upgrade"
CAL = Path("/home/zhuyupei/电子皮肤标定数据.png")
MODEL = PARENT/"project/simulation/reference_scene"
ATTACHMENT = Path("/home/zhuyupei/.codex/attachments/0277cd32-ef79-436b-a4ac-48ab96cc4349/已粘贴的文本.txt")
UUID = "32eb02e3-31f1-42c4-9b1a-6af81f5751e3"
D = Path("datasets/SIM_E02_B")
R = Path("results/SIM_E02_B")
F = Path("figures/SIM_E02_B")
L = Path("logs/SIM_E02_B")


def sha(path):
    d=hashlib.sha256()
    with open(path,"rb") as f:
        for b in iter(lambda:f.read(1024*1024),b""):
            d.update(b)
    return d.hexdigest()


def load(path):
    return json.loads(path.read_text(encoding="utf-8"))


def rows(path):
    with path.open(encoding="utf-8") as stream:
        return [json.loads(x) for x in stream if x.strip()]


def save(path,data):
    with path.open("x",encoding="utf-8") as stream:
        json.dump(data,stream,allow_nan=False,ensure_ascii=False,indent=2)
        stream.write("\n")


def write_rows(path,data):
    with path.open("x",encoding="utf-8") as stream:
        for row in data:
            stream.write(json.dumps(row,allow_nan=False,ensure_ascii=False,separators=(",",":"))+"\n")


def require(condition,message):
    if not condition:
        raise ValueError(message)


def mount(path):
    info=json.loads(subprocess.check_output(["findmnt","-J","-T",str(path),"-o","TARGET,SOURCE,FSTYPE,UUID,OPTIONS"],
                                           cwd="/tmp",text=True))["filesystems"][0]
    require((info["target"],info["fstype"],info["uuid"])==(str(PARENT.parent.parent), "ext4",UUID) and
            "rw" in info["options"].split(","),"Required SSD write mount is unavailable")
    require(shutil.disk_usage(path).free > 2*1024**3,"Insufficient free SSD space")
    return info


def check_root(root):
    require(root.parent==VERSIONS and root.name.startswith("SIM-E02-B_"),"Invalid independent version")
    m0=load(root/"source_snapshot/storage_binding.json")["mount"]
    m=mount(root)
    require(all(m[k]==m0[k] for k in ("source","uuid","target","fstype")),"SSD mount identity changed")


def seal_check(path):
    checks=path/"SHA256SUMS"
    seen=set()
    for line in checks.read_text(encoding="utf-8").splitlines():
        digest,relative=line.split("  ",1)
        p=(path/relative).resolve(strict=True)
        require(path in p.parents and p not in seen and sha(p)==digest,"Frozen hash mismatch: "+str(p))
        seen.add(p)
    return {"dir":str(path),"manifest_sha256":sha(checks),"verified_files":len(seen)}


def protection():
    frozen={p.name:seal_check(p) for p in (E01,E02A,P0,C01) if (p/"SHA256SUMS").is_file()}
    require(all(p.name in frozen for p in (E01,E02A,P0)),"Missing protected release")
    p0=load(P0/"results/SIM_E02/p0_acceptance.json")
    require(p0["status"]=="BLOCKED" and not p0["P1_started"] and sha(CAL)==p0["calibration_sha256"],
            "Real calibration input or gate changed")
    repository={}
    env=dict(os.environ,GIT_OPTIONAL_LOCKS="0")
    for repo in (REPO,WT):
        repository[str(repo)]={key:subprocess.check_output(["git","-C",str(repo),*args],cwd="/tmp",env=env,text=True)
            for key,args in (("head",["rev-parse","HEAD"]),("status",["status","--porcelain=v1"]))}
    models={}
    for src in (MODEL,REPO/"src/arm-mujoco/synriard/mjcf/Alicia_D_v5_6",
                WT/"src/arm-mujoco/synriard/mjcf/Alicia_D_v5_6"):
        models.update({str(p):sha(p) for p in sorted(src.rglob("*")) if p.is_file()})
    primary=MODEL/"model.xml"
    ref=load(E01/"source_snapshot/frozen_inputs.json")["files"][str(primary)]["sha256"]
    require(models[str(primary)]==ref,"A reference model mismatch")
    return dict(sealed_inputs=frozen,repositories=repository,production_model_hashes=models,
                original_calibration_png={"path":str(CAL),"sha256":sha(CAL)},real_calibration_gate="BLOCKED")


def initialize():
    source = Path(__file__).resolve()
    info=mount(VERSIONS)
    utc=datetime.now(timezone.utc)
    root=VERSIONS/("SIM-E02-B_"+utc.strftime("%Y%m%dT%H%M%SZ")+"_"+uuid.uuid4().hex[:6])
    root.mkdir()
    for rel in (D,R,F/"thesis_png",F/"thesis_pdf",L,"screenshots/SIM_E02_B","videos/SIM_E02_B",
                "reports/SIM_E02_B","scripts","configs","models","source_snapshot"):
        (root/rel).mkdir(parents=True)
    os.chdir(root/L)
    save(root/"source_snapshot/storage_binding.json",dict(root=str(root),mount=info,started_utc=utc.isoformat(),
                                                         free_bytes=shutil.disk_usage(root).free))
    shutil.copyfile(source,root/"scripts/study_b.py")
    shutil.copyfile(ATTACHMENT,root/"source_snapshot/任务原文.txt")
    print(root,flush=True)
    save(root/"source_snapshot/protection_start.json",protection())
    print("Frozen E01, E02-A, P0 and original model / image verified.",flush=True)


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bootstrap",action="store_true",required=True)
    parser.parse_args()
    initialize()
