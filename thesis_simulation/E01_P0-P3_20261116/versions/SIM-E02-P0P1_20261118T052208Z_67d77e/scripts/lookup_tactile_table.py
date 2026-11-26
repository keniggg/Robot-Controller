"""Reproduce an exact published cell, with no automatic operational calibration."""
import argparse
import csv
from decimal import Decimal, InvalidOperation
import json
from pathlib import Path

from p0_inputs import TABLE_SHA, sha, read


def load(root):
    model=read(root/"results/SIM_E02/calibration/calibration_model.json")
    path=root/model["observation_table_path"]
    if sha(root/"inputs/tactile_calibration_original/电子皮肤标定数据.png")!=TABLE_SHA or sha(path)!=model["observation_table_sha256"]:
        raise ValueError("Source or transcription hash changed")
    cells={}
    with path.open(encoding="utf-8",newline="") as stream:
        for row in csv.DictReader(stream):
            key=(row["sample_label"],Decimal(row["reference_load_N"]))
            if key in cells or row["source_image_sha256"]!=TABLE_SHA:
                raise ValueError(f"Ambiguous or unbound cell {key}")
            cells[key]=row
    return cells


def lookup(cells, sample, value):
    try:
        reference=Decimal(value)
    except (InvalidOperation,TypeError) as exc:
        raise ValueError("reference load must be a finite decimal") from exc
    if not reference.is_finite() or (sample,reference) not in cells:
        raise ValueError("No published cell. No interpolation, extrapolation or assignment by side.")
    row=cells[sample,reference]
    return dict(status="exact_published_cell",sample_label=row["sample_label"],reference_load_N=row["reference_load_N"],
                response_value_as_printed=row["response_value_as_printed"],response_unit=row["response_unit"],
                sensor_side=row["sensor_side"],tactile_value_si=None,
                cell_pixel_bbox_xyxy=row["response_cell_bbox_xyxy"],original_sha256=TABLE_SHA)


def tests(cells):
    # Independent readback from the magnified image includes sample 2 at 16 N = 16.6.
    raw=[("0.5","0.5","0.5"),("1","1.1","1"),("2","1.87","2"),("3","2.8","2.7"),
         ("5","5.1","5.2"),("7","7.2","7.4"),("10","10.2","10.7"),("12","12.3","12"),
         ("16","16.2","16.6"),("20","19.6","20.6")]
    assert len(cells)==20
    for ref,x,y in raw:
        for label,want in zip(("样品1","样品2"),(x,y)):
            cell=lookup(cells,label,ref)
            assert cell["response_value_as_printed"]==want and cell["response_unit"]=="unknown"
            assert cell["tactile_value_si"] is None
    assert lookup(cells,"样品2","16.000")["response_value_as_printed"]=="16.6"
    exclusions=[("样品1","0"),("样品1","0.338644"),("样品2","6"),("样品2","21"),("左","1"),("样品1","NaN")]
    for label,ref in exclusions:
        try:
            lookup(cells,label,ref)
        except ValueError:
            continue
        raise AssertionError(f"Unsupported query accepted {label} {ref}")
    return dict(exact_reference_cells_passed=20,unsupported_queries_rejected=len(exclusions),
                exact_decimal_notation=True,reference_example=lookup(cells,"样品2","16"),passed=True)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root",type=Path,required=True)
    p.add_argument("--sample")
    p.add_argument("--reference-load-N")
    p.add_argument("--self-test",action="store_true")
    a=p.parse_args()
    cells=load(a.root.resolve(strict=True))
    print(json.dumps(tests(cells) if a.self_test else lookup(cells,a.sample,a.reference_load_N),ensure_ascii=False,indent=2))
