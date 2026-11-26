"""Standard-library check of a full or CHAT_REVIEW extraction, without a simulator or weights."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
from statistics import median

def verify(root):
    info=json.loads((root/"results/paired_summary.json").read_text(encoding="utf-8"))
    with (root/"results/contact13.csv").open(encoding="utf-8-sig",newline="") as f:
        contact=list(csv.DictReader(f))
    assert len(contact)==52 and len({r["frame_uid"] for r in contact})==13
    assert info["physical_source_groups"]==1 and info["physical_exposures"]==1424
    assert info["valid_nonzero_tactile"]==87
    out={}
    for b in ("A","B"):
        prefix=info["branches"][b]
        assert prefix["calls"]==475+int(prefix["additional_yolo"])
        for m in ("V1","V2"):
            stats=info["methods"][b+"_"+m]
            rows=[r for r in contact if r["branch"]==b and r["method"]==m]
            assert len({r["frame_uid"] for r in rows})==13
            ious=[]
            for r in rows:
                if r["iou"]:
                    tp,fp,fn=[int(r[k]) for k in ("tp","fp","fn")]
                    occ=tp/(tp+fp+fn)
                    assert abs(occ-float(r["iou"]))<1e-12
                    ious.append(occ)
            assert abs(median(ious)-stats["contact_iou_median"])<1e-12
            assert sum(v>=0.5 for v in ious)==stats["contact_iou_qualified"]
            assert sum(r["available"]=="True" for r in rows)==stats["contact_usable"]
            correct=stats["nonzero_touch_pairs"]["qualified"]
            if not correct["unique_exposures"]:
                assert correct["first_to_last_exposure_span_s"] is None and correct["longest_s"]==0
            out[b+"_"+m]=dict(exposures=len(rows),median_iou=median(ious),
                qualified_exposures=correct["unique_exposures"],longest_s=correct["longest_s"])
    seal=json.loads((root/"audit/paired_prediction_seal.json").read_text(encoding="utf-8"))
    assert seal["a_parent_scientific_mismatches"]==0
    assert len(seal["extra_frame_ids"])==info["branches"]["B"]["additional_yolo"]
    if (root/"文件清单.csv").exists():
        with (root/"文件清单.csv").open(encoding="utf-8-sig",newline="") as f:
            for row in csv.DictReader(f):
                h=hashlib.sha256()
                with (root/row["path"]).open("rb") as src:
                    for block in iter(lambda:src.read(1024*1024),b""):
                        h.update(block)
                assert h.hexdigest()==row["sha256"],row["path"]
    return out
if __name__=="__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--root",type=Path,default=Path(__file__).resolve().parents[1])
    print(json.dumps(verify(cli.parse_args().root),ensure_ascii=False))
