"""Verify J3 negative excursion and the original missing positive step separately."""
from pathlib import Path
import csv, hashlib, json
n=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/gen36_board_resume_real_a03')
def sha(f):return hashlib.sha256(f.read_bytes()).hexdigest()
rows=[];hashes={};steps=[]
for i in range(22,28):
    f=n/('native_depth_s%02d.json'%i);d=json.loads(f.read_text());hashes[f.name]=sha(f)
    for side,s in zip(('pre','post'),d['sides']):
        t=[r['stamp_ns'] for r in s['frames']]
        assert len(t)>=8 and t==sorted(set(t)) and s['window_ns'][0]<=t[0]<=t[-1]<=s['window_ns'][1]
        assert all(r['joint_stamps'][0]<=r['stamp_ns']<=r['joint_stamps'][1] for r in s['frames'])
        rows.append(dict(step=i,side=side,window_ns=s['window_ns'],accepted=len(t),rejected=len(s['rejected'])))
    steps.append(dict(step=i,summary=d['summary'],bag_sha256=d['sources'][str(n.parent/d['step']/'evidence.bag')]))
summary=json.loads((n/'measured_j3_negative_excursion.json').read_text())
assert all(sha(Path(src))==h for src,h in summary['sources'].items())
fail=next(n.parent.glob('gen36_board_a03_s21*/terminal.json'))
d=json.loads(fail.read_text());assert d['commands_published']==0 and d['status']=='failed'
hashes.update({str(fail):sha(fail),'original_station_index':sha(n/'station_measurements_index.json'),'measured_j3_negative_excursion.json':sha(n/'measured_j3_negative_excursion.json')})
p=n/'j3_station_index_extension.json'
with p.open('x') as f:json.dump(dict(steps=steps,windows=rows,sources_sha256=hashes,skipped_21_reason=d['reason'],
                                       total_accepted=sum(r['accepted'] for r in rows),total_rejected=sum(r['rejected'] for r in rows)),f,indent=2)
v=json.loads(p.read_text());assert len(v['windows'])==12 and len(v['steps'])==6
print(v['total_accepted'],v['total_rejected'],sha(p))
