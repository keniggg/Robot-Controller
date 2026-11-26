"""Audit completed analyses by stamp and count, and publish a compact index."""
import csv,hashlib,json,sys
from pathlib import Path

N = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/gen36_board_resume_real_a03')
def sha(path):
    h=hashlib.sha256()
    with path.open('rb') as f:
        for block in iter(lambda:f.read(1<<20),b''):h.update(block)
    return h.hexdigest()
steps=[];summary=[];sources={}
for i in range(1,21):
    f=N/('native_depth_s%02d.json'%i)
    d=json.loads(f.read_text());a,b=d['sides']
    r=d['summary']
    assert len(a['frames'])>=8 and len(b['frames'])>=8
    for x in (a,b):
        stamps=[row['stamp_ns'] for row in x['frames']]
        assert stamps==sorted(set(stamps))
        assert all(x['window_ns'][0]<=v<=x['window_ns'][1] for v in stamps)
        assert all(row['joint_stamps'][0]<=row['stamp_ns']<=row['joint_stamps'][1] for row in x['frames'])
    steps.append(dict(step=i,source=str(f),sha256=sha(f),station_rows=r['frames'],raw_bag_sha256=d['sources'][str(N.parent/d['step']/'evidence.bag')]))
    for suffix,side in [('pre',a),('post',b)]:
        count=len(side['frames'])
        summary.append(dict(step=i,side=suffix,source_window_lo_ns=side['window_ns'][0],source_window_hi_ns=side['window_ns'][1],
                            accepted=count,rejected=len(side['rejected']),board_corners_min=min(x['board_corners'] for x in side['frames']),
                            rgb_rms_max_px=max(x['rgb_rms_px'] for x in side['frames']),
                            depth_spatial_holdout_max_p95_mm=max(x['depth_spatial_holdout_abs_p95_mm'] for x in side['frames'])))
for name in ('analyze_new_board_step.py','native_depth_new_board_step.py','compare_a03_endpoints.py','step_batch_offline.py','seal_station_comparison.py'):
    src=Path(__file__).with_name(name);dest=N/name
    if not dest.exists():
        with dest.open('xb') as f:f.write(src.read_bytes())
    assert sha(dest)==sha(src)
    sources[name]=sha(dest)
for name in ('measured_j2_excursion.json','measured_j4_excursion.json','measured_j1_excursion.json'):
    v=json.loads((N/name).read_text())
    assert all(sha(Path(src))==value for src,value in v['sources'].items())
    sources[name]=sha(N/name)
with (N/'station_measurements.csv').open('x',newline='') as f:
    writer=csv.DictWriter(f,fieldnames=list(summary[0]));writer.writeheader();writer.writerows(summary)
sources['station_measurements.csv']=sha(N/'station_measurements.csv')
with (N/'station_measurements_index.json').open('x') as f:
    json.dump(dict(steps=steps,files=sources,total_accepted_windows_frames=sum(r['accepted'] for r in summary),total_rejected=sum(r['rejected'] for r in summary),
                   orientation_convention='All rotation matrices in sides.pnp and sides.depth_pose represent T_optical_board; each maps coordinates of fixed board into the local optical frame.',
                   scope='Offline on sealed, completed one-axis runs. Original timestamps, real measured brackets, full per-frame RGB/PnP and depth-supported outputs retained. Graph/robot untouched.'),f,indent=2)
print(len(steps),'steps,',len(summary),'windows,',sum(r['accepted'] for r in summary),'accepted exposures and',sum(r['rejected'] for r in summary),'rejected.')
