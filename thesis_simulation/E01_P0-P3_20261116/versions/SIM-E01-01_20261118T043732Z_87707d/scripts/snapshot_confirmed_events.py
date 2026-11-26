"""Export confirmed dwell and bilateral-hold frames from immutable dynamic output."""
import argparse
from pathlib import Path

from scope import verify
from package_media import jsonl, snapshot, DATA


def main(root, trials):
    verify(root)
    for trial in trials:
        p=root/DATA/"annotations"/trial/"frames.jsonl"
        frames=jsonl(p)
        folder=root/"screenshots/SIM_E01"/trial
        for name in ("S2_confirmed","S4_confirmed"):
            hits=[r for r in frames if name in r.get("events",[])]
            if len(hits)==1:
                snapshot(root,folder,hits[0],name)
            elif len(hits)>1:
                raise ValueError(f"Repeated confirmation event {trial}, {name}")


if __name__=="__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--root",type=Path,required=True)
    cli.add_argument("--trial",action="append",required=True)
    args=cli.parse_args()
    main(args.root.resolve(strict=True),args.trial)
