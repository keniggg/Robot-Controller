"""Evaluate the predetermined milestones through a named completed station. Read-only bags."""
import argparse
import hashlib
import json
import os
from pathlib import Path

import cv2
from fixed_board_corridor_drift import M,N,get_station,compare,pose_delta,MODELS,digest,evaluate
from frozen_corridor_models import evaluate as evaluate_models
from select_fixed_corridor import select
from native_depth_new_board_step import analyze

def write_once(path,data):
    with path.open('x') as h:
        json.dump(data,h,indent=2,allow_nan=False,ensure_ascii=False)

def main():
    assert os.environ['ROS_MASTER_URI']=='http://127.0.0.1:1'
    cv2.setNumThreads(1)
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('last',type=int,help='Explicit sealed corridor endpoint to include only as an additional final station')
    p.add_argument('output',type=Path)
    args=p.parse_args()
    receipt=args.output
    assert receipt.parent==N/'corridor_fixed_board_audit' and receipt.name=='through_s%02d'%args.last
    assert not receipt.exists()
    sel=select(args.last);assert sel['last_closed']==args.last
    ids=[row['n'] for row in sel['roles'] if row['status']=='selected']
    if args.last not in ids:ids.append(args.last)
    assert ids[0]==27 and len(ids)==len(set(ids))
    receipt.mkdir()
    write_once(receipt/'selection.json',sel)
    paths=[]
    for i in ids:
        path=N/('native_depth_s%02d.json'%i)
        if not path.exists():
            src=next(M.glob('gen36_board_a03_s%02d_*'%i))
            result=analyze(src)
            write_once(path,result)
        paths.append(path)
    observed=evaluate([(p,1) for p in paths])
    observed['source_indices']=ids
    model=evaluate_models([get_station(p,1) for p in paths]);model['source_indices']=ids
    write_once(receipt/'fixed_board_drift.json',observed);write_once(receipt/'frozen_models.json',model)
    modules=['fixed_board_corridor_drift.py','frozen_corridor_models.py','select_fixed_corridor.py',
             'native_depth_new_board_step.py','evaluate_closed_corridor.py']
    paths=[receipt/'selection.json',receipt/'fixed_board_drift.json',receipt/'frozen_models.json',
           *paths,*[Path(__file__).with_name(m) for m in modules]]
    manifest={str(p):digest(p) for p in paths};write_once(receipt/'sha256.json',manifest)
    assert all(digest(Path(p))==s for p,s in manifest.items())
    print('selected',sel['roles'],'last',args.last)
    for row in observed['rows']:
        print(row['station'],[(m,round(p['center_norm_mm'],3),round(p['normal_angle_deg'],3)) for m,p in row['measurements'].items()])
if __name__=='__main__':main()
