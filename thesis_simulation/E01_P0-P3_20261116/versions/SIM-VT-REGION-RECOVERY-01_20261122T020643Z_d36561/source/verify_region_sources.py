"""Read all sealed classification arrays back without importing the classifier."""
import argparse
import csv
import hashlib
import json
from pathlib import Path

import numpy as np


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def audit(root):
    seal=json.loads((root/'supervision/region_source_seal.json').read_bytes())
    summary=json.loads((root/'results/region_source_summary.json').read_bytes())
    source=root/'results/region_source_by_frame.csv'
    assert seal['status']=='PASS' and sha(source)==seal['source_table_sha256']
    with source.open(encoding='utf-8-sig',newline='') as f:
        rows=list(csv.DictReader(f))
    assert len(rows)==2026 and len(seal['rasters'])==1013
    classes=('R1_px','R2_px','R3_px','unknown_px')
    reasons=('r3_outside_xy_px','r3_scene_occlusion_px','r3_self_occlusion_px','r3_depth_clipped_px')
    scopes={'CONTACT_all':(0,1012),'historical_bad_49':(964,1012),'contact_13':(1000,1012)}
    actual_groups={}
    maps_differ=0
    for fid in range(1013):
        pair=rows[2*fid:2*fid+2]
        path=pair[0]['classification_map_path']
        assert pair[1]['classification_map_path']==path and path==f'supervision/region_sources/{fid:06d}.npz'
        fingerprint=sha(root/path)
        assert fingerprint==seal['rasters'][path] and all(r['classification_map_sha256']==fingerprint for r in pair)
        arrays=np.load(root/path,allow_pickle=False)
        assert set(arrays.files)=={'V1','V2','V1_r3_reason','V2_r3_reason'}
        maps_differ+=not np.array_equal(arrays['V1'],arrays['V2'])
        for r,name in zip(pair,('V1','V2')):
            assert r['method']==name and int(r['frame_id'])==fid
            p=arrays[name]
            q=arrays[name+'_r3_reason']
            assert p.dtype==q.dtype==np.uint8 and p.shape==q.shape==(489,653)
            c=np.bincount(p.ravel(),minlength=5)
            d=np.bincount(q.ravel(),minlength=5)
            assert len(c)==len(d)==5 and np.array_equal(q!=0,p==3)
            assert list(c[1:])==[int(r[k]) for k in classes]
            assert list(d[1:])==[int(r[k]) for k in reasons]
            assert int(c[1:].sum())==int(r['baseline_fn_px'])
            fov_unknown=(r['full_projection_ratio']=='')
            assert fov_unknown==(r['projection_ratio_status']=='unknown')
            for key,(start,end) in scopes.items():
                if start<=fid<=end:
                    hist=actual_groups.setdefault((key,name),np.zeros(7,dtype=np.int64))
                    hist[:4]+=c[1:]
                    hist[4]+=1
                    hist[5]+=fov_unknown
                    hist[6]+=c[1:].sum()
        arrays.close()
    for (scope,name),vals in actual_groups.items():
        expected=summary['counts'][scope][name]
        fields=(*classes,'exposures','full_projection_ratio_unknown_frames','baseline_fn_px')
        assert list(vals)==[expected[k] for k in fields]
    assert maps_differ==1013-summary['same_raster_V1_V2_frames']
    return dict(status='PASS',maps=1013,method_rows=2026,duplicate_methods_same_support=1013-maps_differ,
                unique_exposures=1013, independent_same_format_read_back=True, scored_r3_supported=False,
                source_table_sha256=seal['source_table_sha256'],map_seal_sha256=sha(root/'supervision/region_source_seal.json'))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    r=audit(p.parse_args().root.resolve(strict=True))
    print(json.dumps(r,ensure_ascii=False,indent=2))
