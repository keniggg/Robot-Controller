"""Re-run held-out inference from archived checkpoints and verify the evaluation outputs."""
import argparse
import os
from pathlib import Path
import subprocess
import sys

from study import check_root, load, now, require, save, sha


def run(root,out):
    check_root(root)
    require(root in out.parents and not out.exists(),"Use a fresh replay output within this release")
    out.mkdir(parents=True)
    logs=out/"logs"
    reserve=[logs/"replay_cwd",logs/"evaluation_cwd",logs/"training_cwd"]
    for d in reserve:
        d.mkdir(parents=True)
    env=dict(os.environ,PYTHONHASHSEED="0",PYTHONDONTWRITEBYTECODE="1",
             OPENBLAS_NUM_THREADS="1",OMP_NUM_THREADS="1",MKL_NUM_THREADS="1")
    commands=[
        (root/"scripts/train_replay.py",("--root",str(root),"--mode","replay","--output-root",str(out),
           "--logdir",str(reserve[2]))),
        (root/"scripts/evaluate_e03a.py",("--root",str(root),"--predictions",str(out/"predictions"),
           "--out",str(out/"results/evaluation"))),
    ]
    for i,(script,args) in enumerate(commands):
        log=reserve[i]/"output.log"
        with log.open("x",encoding="utf-8") as f:
            subprocess.run([sys.executable,"-B",str(script),*args],cwd=str(reserve[i]),env=env,stdout=f,stderr=f,check=True)
    original=root/"predictions"
    regenerated=out/"predictions"
    first={p.relative_to(original):sha(p) for p in sorted(original.rglob("*.jsonl"))}
    second={p.relative_to(regenerated):sha(p) for p in sorted(regenerated.rglob("*.jsonl"))}
    require(first==second and len(first)==33,"Held-out replay prediction digest mismatch")
    base=load(root/"results/evaluation_summary.json")
    made=load(out/"results/evaluation/evaluation_summary.json")
    for key in ("per_trial","per_fold","pooled","event_summary","artifact_sha256"):
        require(base[key]==made[key],"Evaluation replay differs at "+key)
    save(out/"replay_verification.json",dict(status="PASS",prediction_jsonl_identical=len(first),
         exact_evaluation_csv_count=len(base["artifact_sha256"]),
         checked_evaluation_sections=["per_trial","per_fold","pooled","event_summary"],
         saved_models_used=True,training_launched=False,date_utc=now().isoformat()))
    print("Validated 33 replay prediction hashes and",len(base["artifact_sha256"]),"evaluation CSV hashes.")


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root",type=Path,required=True)
    parser.add_argument("--out",type=Path)
    opt=parser.parse_args()
    root=opt.root.resolve(strict=True)
    out=(opt.out or root/"reproduction"/now().strftime("%Y%m%dT%H%M%SZ")).resolve()
    run(root,out)
