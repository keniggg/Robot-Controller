"""Read reconstructed actual pixels and report measured height coverage only."""
import hashlib
import json
from pathlib import Path
import sys

import cv2
import numpy as np

W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
sys.path.insert(0,str(W/'tools'))
from experiment_storage import select
P=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/bilateral_view_recovery_20261125t015448z/replay_source')
select('ssd',path=P).validate(P)
d=json.loads((P/'inputs.json').read_text())
with np.load(P/'inputs.npz',allow_pickle=False) as data:
    a={k:data[k] for k in data}
for k,v in a.items():
    assert hashlib.sha256(np.ascontiguousarray(v).tobytes()).hexdigest()==d['arrays_sha256'][k]
k=d['source']['camera'];z=a['depth_raw'].astype(float)*k['depth_scale'];ys,xs=np.indices(z.shape)
points=np.stack(((xs-k['cx'])*z/k['fx'],(ys-k['cy'])*z/k['fy'],z),axis=-1)
points=points@a['base_from_optical'][:3,:3].T+a['base_from_optical'][:3,3]
geo=d['source']['geometry'];height=points@np.array(geo['support_normal_base'])+geo['support_offset_m']
mask=a['object_mask']>0
ring=(cv2.dilate(mask.astype('uint8'),np.ones((21,21),'uint8'))>0)&~mask
bins=[-5,2,5,10,15,18,22,30,50]
report=dict(request_id=d['request_id'],snapshot_stamp_ns=d['snapshot_stamp_ns'],
    raw_depth_sha256=d['arrays_sha256']['depth_raw'],
    raw_mask_sha256=d['arrays_sha256']['object_mask'],
    plane_normal=geo['support_normal_base'],plane_offset_m=geo['support_offset_m'],
    height_definition='point_base dot current support_normal + current support_offset',
    bins_mm=bins, regions={}, physical_steps=0, optimizer_executed=False,
    limitations=['Mask and 10-pixel outer ring are pixel populations, not identified sidewall surfaces.',
       'Positive depth alone does not certify surface accuracy or contact.',
       'This single frame cannot attribute missing side depth to hardware, exposure, preset, incidence or material.',
       'No reconstructed or predicted samples were added.'])
for label,m in [('original_mask',mask),('outside_10px_ring',ring)]:
    valid=m&(z>0);h=height[valid]*1000
    report['regions'][label]=dict(total_pixels=int(m.sum()),valid_depth_pixels=int(valid.sum()),
        valid_fraction=float(np.mean(z[m]>0)),height_median_mm=float(np.median(h)),
        height_histogram=np.histogram(h,bins)[0].tolist(),
        measured_height_5_to_15mm=int(np.count_nonzero((h>5)&(h<15))))
report['script_sha256']=hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
with (P/'raw_pixel_height_analysis.json').open('x') as f:
    json.dump(report,f,indent=2,allow_nan=False);f.write('\n')
print(json.dumps(report['regions']))
