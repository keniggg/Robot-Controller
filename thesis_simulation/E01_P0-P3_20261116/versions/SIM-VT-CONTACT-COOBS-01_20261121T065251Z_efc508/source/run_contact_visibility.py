"""Execute protected, bounded parallel supervision after the sole trial seals."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
from pathlib import Path
import subprocess
import sys

VERSION=Path(__file__).resolve().parents[1]


def read(p):
    return json.loads(p.read_bytes())


def sha(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for b in iter(lambda:f.read(1048576),b''):
            h.update(b)
    return h.hexdigest()


def rows(p):
    with p.open(encoding='utf-8') as f:
        return [json.loads(s) for s in f]


def save(p,data):
    with p.open('x',encoding='utf-8') as stream:
        json.dump(data,stream,ensure_ascii=False,indent=2,allow_nan=False)
        stream.write('\n')


def isolate(trial,frames,shards,shard,affinity):
    stage=f'visibility_{trial.name[-3:]}_{shard:02d}'
    out=VERSION/'supervision'/stage
    raw=trial/'vision'
    pins=[trial/x for x in ('observation_result.json','isolation_result.json','trajectory.jsonl')]
    pins.extend(raw/x for x in ('frames.jsonl','tracking_q1.jsonl'))
    part=frames[shard::shards]
    for frame in part:
        for field in ('capture_state_path','rgb_path','depth_path'):
            pins.append(raw/frame[field])
    args=[sys.executable,'-B',str(VERSION/'source/launch_contact_stage.py'),stage,
          '--out',str(out),'--timeout',str(60+3*len(part)),'--cpus',affinity]
    for p in pins:
        args.extend(('--pin',str(p)))
    child=['--',str(VERSION/'source/evaluate_contact_visibility.py'),'--root',str(VERSION),
           '--trial',str(trial),'--shard',str(shard),'--shards',str(shards)]
    with (VERSION/f'audit/{stage}_launcher.log').open('x',encoding='utf-8') as log:
        for mode in ('plan','run'):
            subprocess.run([*args,'--mode',mode,*child],check=True,stdout=log,stderr=subprocess.STDOUT)
    return out


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--trial',required=True,type=Path)
    p.add_argument('--cpu-groups',default='0,1;2,3;4,5;6,7')
    args=p.parse_args()
    trial=args.trial.resolve(strict=True)
    assert trial.parent==VERSION/'raw'
    receipts=read(trial/'isolation_result.json')
    assert receipts['sandbox']['private_namespace_verified'] and not any(
        receipts[key] for key in ('source_changed','import_violations','boundary_attempts'))
    worker=read(trial/'observation_result.json')
    frames=rows(trial/'vision/frames.jsonl')
    assert [frame['frame_id'] for frame in frames]==list(range(len(frames)))
    assert len(frames)>=worker['complete_visual_capture_calls']
    groups=args.cpu_groups.split(';')
    assert 1<=len(groups)<=4 and len({cpu for group in groups for cpu in group.split(',')})<=8
    with ThreadPoolExecutor(max_workers=len(groups)) as pool:
        pending=[pool.submit(isolate,trial,frames,len(groups),i,cpus) for i,cpus in enumerate(groups)]
    results=[]
    shards=[]
    for item in pending:
        stage=item.result()
        r=read(stage/'visibility_receipt.json')
        assert read(stage/'isolation_result.json')['passed']
        assert sha(stage/'frames.jsonl')==r['index']['sha256']
        shards.append(dict(path=str((stage/'visibility_receipt.json').relative_to(VERSION)),
                          sha256=sha(stage/'visibility_receipt.json')))
        results.extend(rows(stage/'frames.jsonl'))
    data=sorted(results,key=lambda x:x['frame_id'])
    assert len(data)==len(frames) and [x['frame_uid'] for x in data]==[x['frame_uid'] for x in frames]
    merged=VERSION/'supervision/visible_frames.jsonl'
    with merged.open('x',encoding='utf-8') as out:
        for row in data:
            out.write(json.dumps(row,ensure_ascii=False,allow_nan=False)+'\n')
    receipt=dict(status='ISOLATED_TRUTH_SEALED',exposures=len(data),
        matched_rgb_depth=sum(x['valid'] for x in data),new_mj_step_calls=0,new_detector_calls=0,
        prediction_stream_sha256=sha(trial/'vision/tracking_q1.jsonl'),
        shards=shards,index=dict(path=merged.relative_to(VERSION).as_posix(),sha256=sha(merged)))
    save(VERSION/'supervision/visibility_summary.json',receipt)
    print(json.dumps(receipt,ensure_ascii=False),flush=True)


if __name__=='__main__':
    main()
