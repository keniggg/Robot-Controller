"""Verify the interface-only boundary and freeze code before the historical bridge replay."""
import argparse
import importlib.metadata
import os
from pathlib import Path
import platform
import sys

from study_iface import check_root, load, need, now, save, sha


def prepare(root):
    check_root(root)
    env=dict(python=sys.version,interpreter=sys.executable,platform=platform.platform(),
             packages={k:importlib.metadata.version(k) for k in ("numpy","matplotlib","Pillow")},
             cpu_affinity=len(os.sched_getaffinity(0)),threads_per_worker=1,
             hardware_network_transport=False,scope="existing local research environment")
    save(root/"audit/environment.json",env)


def freeze(root,extra):
    check_root(root)
    c=load(root/"configs/interface_protocol.json")
    need(c["execution_mode"]=="SHADOW_ONLY" and not c["actuation_enabled"] and not c["physics_stepping_enabled"]
         and not c["hardware_transport_enabled"] and c["motion_certificate_generation"]=="unavailable","Invalid bridge scope")
    files={Path("configs/interface_protocol.json"),Path("audit/environment.json"),Path("audit/protection_start.json")}
    for d in ("bridge","configs","tests","scripts"):
        files.update(p.relative_to(root) for p in (root/d).rglob("*") if p.is_file() and p.suffix in (".py",".json"))
    files.update(Path(p) for p in extra)
    need(all((root/p).is_file() for p in files),"Missing freeze dependency")
    need((root/"results/model_actuator_audit.json").is_file() and (root/"results/mujoco_static_public_states.jsonl").is_file(),
         "Static StateAdapter preflight incomplete")
    files.update((Path("results/model_actuator_audit.json"),Path("results/mujoco_static_public_states.jsonl")))
    save(root/"audit/design_freeze.json",dict(study="SIM-E04-B-IFACE",schema_version=1,
         frozen_utc=now().isoformat(),before_full_archived_replay=True,files={str(p):sha(root/p) for p in sorted(files)},
         actuation_enabled=False,physics_stepping_enabled=False))
    print("Read-only bridge, static feedback and frozen as-of replay design registered.",flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root",required=True,type=Path)
    p.add_argument("--phase",required=True,choices=("prepare","freeze"))
    p.add_argument("--extra",nargs="*",default=[])
    opt=p.parse_args()
    r=opt.root.resolve(strict=True)
    if opt.phase=="prepare":
        prepare(r)
    else:
        freeze(r,opt.extra)
