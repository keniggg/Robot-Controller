"""Replay into a hash stream, verifying all saved decisions without opening output files for writing."""
import argparse
from hashlib import sha256
from pathlib import Path

import shadow_replay as replay
from study_e04a import R, load, need, save, sha


def verify(root):
    proof=load(root/"audit/design_freeze.json")
    need(proof["before_historical_replay"] is True,"Protocol was not frozen first")
    for rel,digest in proof["files"].items():
        need(sha(root/rel)==digest,"Frozen dependency differs: "+rel)
    source=replay.current_source_audit(root)
    manifest=load(root/R/"replay_manifest.json")
    control=root/"configs/control_decision_protocol.json"
    specs=load(control)
    ch=sha(control)
    frames={t:replay.public_frames(t,p,source["limits"]) for t,p in source["trials"].items()}
    saved={(v["condition"],v["trial_id"]):v for v in manifest["outputs"]}
    count=0
    for entry in source["streams"]:
        condition,t=entry["condition"],entry["trial_id"]
        rec=saved[(condition,t)]
        h=sha256()
        n=0
        for row in replay.one_stream(entry,source,specs,ch,frames[t]):
            h.update(replay.csv_safe_line(row))
            n+=1
        need(h.hexdigest()==rec["sha256"]==sha(root/rec["path"]) and n==rec["rows"],
             "Independent deterministic replay differs")
        count+=n
    need(len(saved)==33 and count==21000,"Wrong independent replay scope")
    return dict(status="PASS",independent_process_replayed_sequences=len(saved),
                independent_process_replayed_timestamps=count,
                execution_mode="sha256 hashing only without saving actions",
                checkpoint_inference_or_actuation=False,read_only_input=True)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root",required=True,type=Path)
    p.add_argument("--receipt",type=Path)
    x=p.parse_args()
    root=x.root.resolve(strict=True)
    result=verify(root)
    if x.receipt:
        dest=x.receipt.resolve()
        need(root in dest.parents,"Optional receipt must be inside the independent version")
        save(dest,result)
    print(result,flush=True)
