"""Independent endpoint descriptor matches. No model-guided matches or selection."""
import json
from pathlib import Path
import sys
import cv2
import numpy as np

root=Path(sys.argv[1]);out=Path(sys.argv[2]);cv2.setNumThreads(1)
out.mkdir(exist_ok=False)
for label in ('black_mat','bare_table'):
    d=json.loads((root/(label+'.json')).read_text())
    images=np.load(root/(label+'.npz'),allow_pickle=False)
    extractor=cv2.SIFT_create(nfeatures=4000,contrastThreshold=.02)
    ks=[];ds=[]
    for i in range(2):
        k,des=extractor.detectAndCompute(cv2.cvtColor(images['rgb'+str(i)],cv2.COLOR_BGR2GRAY),None)
        ks.append(k);ds.append(des)
    matcher=cv2.BFMatcher(cv2.NORM_L2)
    ab=matcher.knnMatch(ds[0],ds[1],k=2);ba=matcher.knnMatch(ds[1],ds[0],k=2)
    forward={m.queryIdx:m for m,n in ab if m.distance<.75*n.distance}
    back={m.queryIdx:m.trainIdx for m,n in ba if m.distance<.75*n.distance}
    matches=[m for q,m in forward.items() if back.get(m.trainIdx)==q]
    uv0=np.array([ks[0][m.queryIdx].pt for m in matches]);uv1=np.array([ks[1][m.trainIdx].pt for m in matches])
    # Archived target traces only provide a convex target region here. Never pretend
    # this is the original segmentation mask; full-set PnP and heldouts are recorded.
    old_inside=np.array(d['inside'],bool);hull=cv2.convexHull(np.array(d['uv0'],np.float32)[old_inside])
    inside=[cv2.pointPolygonTest(hull,tuple(map(float,p)),False)>=0 for p in uv0]
    d.update(uv0=uv0.tolist(),uv1=uv1.tolist(),inside=inside,
             method='SIFT mutual nearest matches, Lowe ratio .75 each way, all kept; no FK/plane filtering',
             inside_region='Convex hull of archived on-target traces, not segmentation mask',
             detected_counts=[len(k) for k in ks],match_count=len(matches),
             original_trace_metadata=str(root/(label+'.json')),opencv=cv2.__version__)
    d.pop('cycle_px')
    with (out/(label+'.json')).open('x') as f:json.dump(d,f,indent=2,allow_nan=False)
    # Explicit immutable raw source link saves duplicate payloads in this new result dir.
    (out/(label+'.npz')).symlink_to(root/(label+'.npz'))
    image=cv2.drawMatches(images['rgb0'],ks[0],images['rgb1'],ks[1],matches,None,
                          flags=cv2.DrawMatchesFlags_NOT_DRAW_SINGLE_POINTS)
    assert cv2.imwrite(str(out/(label+'_matches.png')),image)
    print(label,'features',d['detected_counts'],'matches',len(matches),'target hull',sum(inside),flush=True)
