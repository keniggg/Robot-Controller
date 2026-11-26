"""Initialize the independent, offline electronic skin evidence update."""
from datetime import datetime, timezone
import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import uuid

HOME_DIR=Path("/home/zhuyupei")
SSD=HOME_DIR/"ssd_data"
BASE=SSD/"大论文/E01_P0-P3_20261116"
VERSIONS=BASE/"versions"
REPO=HOME_DIR/"alicia_wa_full"
P0=VERSIONS/"SIM-E02-P0P1_20261118T052208Z_67d77e"
E01=VERSIONS/"SIM-E01-01_20261118T043732Z_87707d"
CAL=HOME_DIR/"电子皮肤标定数据.png"
UUID="32eb02e3-31f1-42c4-9b1a-6af81f5751e3"


def require(ok,detail):
    if not ok:
        raise ValueError(detail)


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


def mount(p):
    m=json.loads(subprocess.check_output(["findmnt","-J","-T",str(p),"-o",
        "TARGET,SOURCE,UUID,FSTYPE,OPTIONS"],cwd="/tmp",text=True))["filesystems"][0]
    require(m["target"]==str(SSD) and m["uuid"]==UUID and m["fstype"]=="ext4" and
            "rw" in m["options"].split(","),"SSD binding unavailable")
    require(shutil.disk_usage(p).free>1024**3,"Insufficient SSD space")
    return m


def check_root(root):
    require(root.parent==VERSIONS and root.name.startswith("SIM-E02-CAL-UPDATE_"),"Invalid release root")
    saved=load(root/"audit/ssd_binding.json")
    m=mount(root)
    require(all(saved["mount"][k]==m[k] for k in ("target","source","uuid","fstype")),"SSD identity changed")


def protection():
    lock=P0/"SHA256SUMS"
    indexed={}
    for line in lock.read_text(encoding="utf-8").splitlines():
        h,rel=line.split("  ",1)
        p=(P0/rel).resolve(strict=True)
        require(P0 in p.parents and sha(p)==h,"Sealed historical calibration input differs")
        indexed[str(p)]=h
    gate=load(P0/"results/SIM_E02/p0_acceptance.json")
    h=sha(CAL)
    require(gate["status"]=="BLOCKED" and gate["P1_started"] is False and h==gate["calibration_sha256"],
            "P0 gate or calibration image changed")
    env=dict(os.environ,GIT_OPTIONAL_LOCKS="0")
    prod={}
    for repo in (REPO,REPO/".worktrees/protocol-v3-upgrade"):
        prod[str(repo)]={label:subprocess.check_output(["git","-C",str(repo),*args],cwd="/tmp",text=True,env=env)
                        for label,args in (("head",["rev-parse","HEAD"]),("status",["status","--porcelain=v1"]))}
    research={}
    for path in (E01,*sorted(VERSIONS.glob("SIM-E02-A_*")),*sorted(VERSIONS.glob("SIM-E02-B_*"))):
        if (path/"SHA256SUMS").is_file():
            research[str(path/"SHA256SUMS")]=sha(path/"SHA256SUMS")
    docs={str(x):sha(x) for x in sorted((REPO/"src/Electronic-Skin-ML").rglob("*"))
          if x.is_file() and not x.is_symlink() and ".git" not in x.parts and "__pycache__" not in x.parts}
    return dict(P0_status="BLOCKED",historical_calibration_sha256=indexed,historical_seal_sha256=sha(lock),
                source_image=dict(path=str(CAL),sha256=h),repositories=prod,research_seals=research,
                SDK_area_readonly_sources=docs)


def bootstrap(feedback):
    src=Path(__file__).resolve(strict=True)
    m=mount(VERSIONS)
    utc=datetime.now(timezone.utc)
    root=VERSIONS/("SIM-E02-CAL-UPDATE_"+utc.strftime("%Y%m%dT%H%M%SZ")+"_"+uuid.uuid4().hex[:6])
    root.mkdir()
    for p in ("audit","source_snapshot","configs","scripts","reports","templates","tests","results","logs/setup_cwd","logs/test_cwd","logs/seal_cwd"):
        (root/p).mkdir(parents=True,exist_ok=True)
    dest=feedback.resolve(strict=True)
    os.chdir(root/"logs/setup_cwd")
    save(root/"audit/ssd_binding.json",dict(root=str(root),mount=m,started_utc=utc.isoformat()))
    shutil.copyfile(src,root/"scripts/skin_study.py")
    shutil.copyfile(dest,root/"source_snapshot/厂家反馈_用户转述原文.txt")
    print(root,flush=True)
    save(root/"audit/protection_start.json",protection())
    print("Historical calibration anchors and source protection recorded.",flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--feedback",type=Path,required=True)
    bootstrap(p.parse_args().feedback)
