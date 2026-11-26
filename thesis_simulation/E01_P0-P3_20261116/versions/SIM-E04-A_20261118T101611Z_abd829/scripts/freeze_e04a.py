"""Freeze shadow decisions and independent post-hoc measurement rules before historical replay."""
import argparse
import importlib.metadata
import os
from pathlib import Path
import platform
import sys

from study_e04a import D, E02B, check_root, load, need, now, save, sha

DEPENDENCIES=(
    "configs/control_decision_protocol.json",
    "configs/posthoc_audit_protocol.json",
    "audit/p0_replay_source_manifest.json",
    "audit/protection_start.json",
    "scripts/study_e04a.py",
    "scripts/shadow_controller.py",
    "scripts/shadow_replay.py",
    "scripts/test_shadow_controller.py",
)


def freeze(root):
    check_root(root)
    need(not (root/D/"replay").exists(),"Replay started before freeze")
    need(all((root/p).is_file() for p in DEPENDENCIES),"An executable or protocol is missing")
    c=load(root/DEPENDENCIES[0])
    rules=load(root/DEPENDENCIES[1])
    p=load(root/DEPENDENCIES[2])
    need(c["study"]=="SIM-E04-A" and c["controls"]["executor"] is None and not c["controls"]["command_output"]
         and not c["controls"]["real_force_target"],"Unsafe study side effects")
    need(rules["physical_replay"] is False and rules["actuation"] is False
         and rules["thresholds_determined_without_replay_outputs"] is True,"Unfrozen or actuating audit")
    need(len(p["streams"])==33 and len({e["trial_id"] for e in p["streams"]})==11,"Wrong replay cohort")
    env=dict(python=sys.version,executable=sys.executable,platform=platform.platform(),
             process_affinity_cpus=len(os.sched_getaffinity(0)),local_system_cpus=os.cpu_count(),
             libraries={k:importlib.metadata.version(k) for k in ("numpy","matplotlib","Pillow")},
             env_scope="existing Python read-only runtime, no device or model execution")
    envfile=root/"audit/environment.json"
    save(envfile,env)
    files={key:sha(root/key) for key in DEPENDENCIES}
    files[str(envfile.relative_to(root))]=sha(envfile)
    save(root/"audit/design_freeze.json",dict(schema_version=1,freeze_timestamp_utc=now().isoformat(),
        before_historical_replay=True,files=files,reference_model_scope=str(E02B/"models/SIM_E02_B/carton_proxy"),
        rules_use_posthoc_truth_only=True,replay_motion_certificates_available=False,hardware=False))
    print("Frozen 33 held-out streams and independent advisory/audit protocols.",flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root",required=True,type=Path)
    freeze(p.parse_args().root.resolve(strict=True))
