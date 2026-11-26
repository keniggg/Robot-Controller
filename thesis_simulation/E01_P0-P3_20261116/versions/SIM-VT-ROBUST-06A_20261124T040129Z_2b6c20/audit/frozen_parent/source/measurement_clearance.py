"""Bind signed/separation distances reported by a same-state static geom/FCL provider."""
import csv
import hashlib
import math
from pathlib import Path


class PairRoster:
    def __init__(self, path):
        self.sha256=hashlib.sha256(Path(path).read_bytes()).hexdigest()
        with Path(path).open() as f:
            rows=[r for r in csv.DictReader(f) if r["relation"]=="must_check"]
        self.pairs={tuple(sorted([r["a"],r["b"]])) for r in rows}
        if len(self.pairs)!=len(rows) or not self.pairs: raise ValueError("invalid required-pair contract")

    def summarize(self,query,expected):
        """Query identity must originate with the provider, not be backfilled at consumption."""
        for k in ("model_hash","scene_hash","q8_sha256","source_step"):
            if query.get(k)!=expected[k]: raise ValueError("different query state: "+k)
        if query.get("required_set_sha256")!=self.sha256: raise ValueError("different pair roster")
        got={}
        intersects=[]
        for row in query["rows"]:
            key=tuple(sorted([row["geom_i"],row["geom_j"]]))
            if key not in self.pairs or key in got: raise ValueError("duplicate or unregistered pair")
            d=float(row["distance_m"])
            if not math.isfinite(d): raise ValueError("undefined distance for "+str(key))
            hit=row.get("collision")
            if hit not in ("0","1",0,1): raise ValueError("unbound collision decision")
            if int(hit):
                if d>0: raise ValueError("contradictory pair intersection and positive distance")
                intersects.append(list(key))
            got[key]=d
        if not got: return None
        nearest=min(got,key=got.get)
        return {**{k:expected[k] for k in ("model_hash","scene_hash","q8_sha256","source_step")},
                "required_set_sha256":self.sha256,"full_coverage":set(got)==self.pairs,
                "minimum_m":got[nearest],"pair":list(nearest),"count":len(got),
                "required_count":len(self.pairs),"intersecting_pairs":intersects,
                "distance_semantics":"FCL separation, zero at flagged intersection, penetration depth unavailable"}
