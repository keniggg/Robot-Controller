import argparse,json,os,sys,time
from pathlib import Path
from native_depth_new_board_step import BASE, analyze, compare

p=argparse.ArgumentParser();p.add_argument('indices',nargs='+',type=int);args=p.parse_args()
assert os.environ['ROS_MASTER_URI']=='http://127.0.0.1:1'
import cv2
cv2.setNumThreads(1)
out=BASE/'gen36_board_resume_real_a03'
for i in args.indices:
    matches=list(BASE.glob('gen36_board_a03_s%02d_*'%i))
    if not matches or not (matches[0]/'terminal.json').exists():
        print('not sealed yet',i,flush=True);continue
    assert len(matches)==1
    terminal=json.loads((matches[0]/'terminal.json').read_text())
    if not terminal['archive_writer']['archive_complete'] or terminal['status']!='completed':
        print('no completed accepted station',i,terminal['status'],flush=True);continue
    dest=out/('native_depth_s%02d.json'%i)
    if dest.exists():continue
    value=analyze(matches[0])
    with dest.open('x') as f:json.dump(value,f,indent=2,allow_nan=False)
    print(i,json.dumps(value['summary']),flush=True)
