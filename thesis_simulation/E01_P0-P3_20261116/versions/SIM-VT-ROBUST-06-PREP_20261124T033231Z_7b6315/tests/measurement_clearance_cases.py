"""Verify existing native FCL outputs against the required roster. No FCL execution."""
import csv
import hashlib
import json
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/"source"))
from measurement_geometry import state_digest
from measurement_clearance import PairRoster


def main():
    d=ROOT/"geometry"
    roster=PairRoster(d/"pair_roster.csv")
    fcl=json.loads((d/"range_receipt.json").read_bytes())
    with (d/"static_fcl_pairs.csv").open() as s:rows=list(csv.DictReader(s))
    result={}
    for name,state in fcl["states"].items():
        origin=dict(source_step=0,q8_sha256=state_digest(state["q8"]),model_hash=fcl["model_sha256"],
                    scene_hash=fcl["scene_contract_sha256"])
        # All states in this file are independent static FK/FCL queries with sim_time=0.
        subset=[r for r in rows if r["pose"]==name]
        native=dict(origin,rows=subset,required_set_sha256=roster.sha256)
        real=roster.summarize(native,origin)
        assert real["full_coverage"] and real["count"]==state["checked_pairs"]==85
        assert real["minimum_m"]==state["min_unsigned_fcl_distance_m"]
        assert sorted(real["pair"])==sorted(state["closest_pair"])
        assert len(real["intersecting_pairs"])==state["hits"]
        missing=roster.summarize(dict(native,rows=subset[:-1]),origin)
        assert not missing["full_coverage"] and missing["count"]==84
        for query in (dict(native,source_step=1),dict(native,rows=subset+[subset[0]]),
                      dict(native,q8_sha256="0"*64),dict(native,required_set_sha256="0"*64)):
            try:roster.summarize(query,origin)
            except ValueError:pass
            else:raise AssertionError("unbound or duplicate clearance must be rejected")
        result[name]=real
    out=dict(kind="static registered FCL evidence only",cases=result,
        negative_controls=["missing one pair -> partial","foreign step","duplicate pair",
                           "different q8 state","different roster"],status="PASS",
        inputs={str((d/n).relative_to(ROOT)):hashlib.sha256((d/n).read_bytes()).hexdigest()
                for n in ("static_fcl_pairs.csv","range_receipt.json","pair_roster.csv","verify_range.py")})
    if "--receipt" in sys.argv:
        with Path(sys.argv[sys.argv.index("--receipt")+1]).open("x") as f:json.dump(out,f,indent=2)
    print("PASS: three 85-pair static results, three 84-pair partial results and 12 binding rejection checks")


if __name__=="__main__": main()
