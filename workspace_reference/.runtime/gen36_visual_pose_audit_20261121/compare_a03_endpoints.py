"""Compare frozen excursion endpoints and return-to-origin observations."""
from pathlib import Path
import argparse,csv,hashlib,json
import numpy as np
from native_depth_new_board_step import BASE, angle, compare, direction, load_math

p=argparse.ArgumentParser();p.add_argument('name');p.add_argument('pairs',nargs='+',help='A_B: first input of step A to final output of step B');args=p.parse_args()
out=BASE/'gen36_board_resume_real_a03'
fitter,rigid=load_math();sources={}
def get(st,side):
    f=out/('native_depth_s%02d.json'%st);raw=f.read_bytes();sources[str(f)]=hashlib.sha256(raw).hexdigest()
    return json.loads(raw)['sides'][side]
values=[]
for pair in args.pairs:
    start,end=map(int,pair.split('_'))
    a,b=get(start,0),get(end,1)
    row=compare(a,b)
    for key in ('pnp','depth_pose'):
        ca=np.asarray(a['T_base_optical'])@np.asarray(a[key]);cb=np.asarray(b['T_base_optical'])@np.asarray(b[key])
        ref=np.array([.09,.0675,0,1])
        row[key+'_fixed_board_center_delta_mm']=((cb-ca)@ref*1000)[:3].tolist()
        row[key+'_fixed_board_center_distance_mm']=float(np.linalg.norm(((cb-ca)@ref)[:3])*1000)
        row[key+'_fixed_board_normal_change_deg']=direction(ca[:3,2],cb[:3,2])
    # Use common measured 3-D intersections, with no metric board dimensions in the motion estimate.
    by_frame=[]
    for va in a['frames']:
        src=dict(zip(va['ids'],va['xyz']))
        for vb in b['frames']:
            dst=dict(zip(vb['ids'],vb['xyz']))
            common=sorted(src.keys()&dst.keys())
            if len(common)<6:continue
            c,r=rigid([src[i] for i in common],[dst[i] for i in common])
            by_frame.append([angle(c[:3,:3]),r['rms_mm'],len(common)])
    assert by_frame
    quant=np.percentile(by_frame,[5,50,95],axis=0)
    row['matched_ids_direct_3d_fit']={'correlated_frame_pairs':len(by_frame),'percentiles':[5,50,95],
        'rotation_angle_deg':quant[:,0].tolist(),'residual_rms_mm':quant[:,1].tolist(),'common_corners':quant[:,2].tolist()}
    row.update(first_step_before=start,last_step_after=end)
    values.append(row)
    print(pair,'FK/RGB/depth deg',np.round([row['fk_deg'],row['rgb_deg'],row['depth_deg']],3).tolist(),
          'RGB/depth center mm',np.round([row['pnp_fixed_board_center_distance_mm'],row['depth_pose_fixed_board_center_distance_mm']],3).tolist(),
          'native 3d matched-only',np.round(quant[1],3).tolist(),flush=True)
dest=out/(args.name+'.json')
with dest.open('x') as f:json.dump(dict(sources=sources,source_code_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),pairs=values,
        scope='Cross-excursion direct endpoint comparison. Every first endpoint comes from before its named step, and second from after. Percentiles across correlated exposure pairs measure within-station repeatability only.'),f,indent=2,allow_nan=False)
