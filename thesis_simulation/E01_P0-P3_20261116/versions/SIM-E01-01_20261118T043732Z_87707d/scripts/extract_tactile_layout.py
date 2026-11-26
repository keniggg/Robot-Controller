#!/usr/bin/env python3
"""Read manufacturer-relative display mapping without importing any Qt or hardware module."""
import argparse
import ast
import hashlib
import json
from pathlib import Path
import subprocess

ROOT=Path("/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade")
SRC=ROOT/"src/alicia_flexible_grasp_supervisor"
LAYOUT=SRC/"gui/widgets/tactile_array_view.py"
CONFIG=SRC/"config/tactile.yaml"

def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()

def row(node):
    if isinstance(node,ast.Tuple):
        return tuple(ast.literal_eval(node))
    assert isinstance(node,ast.Call) and node.func.id=="tuple"
    rng=node.args[0]
    assert isinstance(rng,ast.Call) and rng.func.id=="range"
    return tuple(range(ast.literal_eval(rng.args[0])))

def extract():
    tree=ast.parse(LAYOUT.read_text())
    values={node.targets[0].id:node.value for node in tree.body if isinstance(node,ast.Assign)}
    orig=tuple(row(n) for n in values["SCHEMATIC_ROWS"].elts)
    numbered_suffix=tuple(row(n) for n in values["NUMBERED_ROWS"].right.elts)
    data={"schematic":orig,"numbered":orig[:-1]+numbered_suffix}
    lists={key:[{"sdk_index":idx,"point_number":idx+1,"display_row":r,"display_col":c}
                    for idx,(r,c) in enumerate((r,c) for r,cols in enumerate(rows) for c in cols)]
           for key,rows in data.items()}
    assert all(len(array)==60 for array in lists.values())
    changed=[a["point_number"] for a,b in zip(lists["schematic"],lists["numbered"]) if a!=b]
    assert changed==[59,60],changed
    cfg=CONFIG.read_text()
    assert "left_slave_address: 2" in cfg and "right_slave_address: 1" in cfg and "dual_slave_addresses: true" in cfg
    head=subprocess.check_output(["git","-C",str(ROOT),"rev-parse","HEAD"],text=True).strip()
    return dict(source_head=head,source_layout_python=str(LAYOUT),source_layout_sha256=sha(LAYOUT),
                source_tactile_yaml=str(CONFIG),source_tactile_yaml_sha256=sha(CONFIG),
                source_kind="manufacturer-relative display correspondence from active protocol-v3-upgrade source",
                verification_kind="read-only AST extraction; no ROS, control, serial, Qt or hardware interface",
                two_banks={"left":{"slave_address":2,"channel_count":60},"right":{"slave_address":1,"channel_count":60}},
                shape="nonrectangular available as named alternative relative mappings; 13×8 and 14×8 bounding boxes",
                differing_point_numbers=changed,metric_coordinates_available=False,
                physical_mounting_mirroring_verified=False,alternatives=lists,
                tactile_observation_placeholder={"available":False,"source":"not_generated"})

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--out",type=Path,required=True)
    a=p.parse_args()
    data=extract()
    with a.out.open("x") as f:
        json.dump(data,f,ensure_ascii=False,allow_nan=False,indent=2)
        f.write("\n")

if __name__=="__main__":
    main()
