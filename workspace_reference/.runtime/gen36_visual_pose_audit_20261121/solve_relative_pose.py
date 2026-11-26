"""Offline image/depth motion with untouched table planes as held-out witnesses."""
import argparse
import hashlib
import json
from pathlib import Path
import sys
import tarfile

import cv2
import numpy as np

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('directory', type=Path)
parser.add_argument('output', type=Path)
args = parser.parse_args()
M = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance')
sys.path.insert(0, str(M/'gen36_a04_offline_model_comparison_20261121'))
from compare_frozen_pairs import MODELS, OPT, EVID, metric, sha
cv2.setNumThreads(1)

def angle(r):
    return float(np.rad2deg(np.linalg.norm(metric.from_matrix(r).as_rotvec())))

def summary(x):
    x=np.asarray(x)
    return dict(n=int(x.size), p50=float(np.median(x)), p95=float(np.percentile(x,95)),
                maximum=float(np.max(x))) if x.size else dict(n=0)

def depth_points(uv, depth, scale, K):
    out=[]; valid=[]; diagnostics=[]
    for u,v in uv:
        x,y=np.rint([u,v]).astype(int)
        patch=depth[max(0,y-1):y+2,max(0,x-1):x+2].astype(float)*scale
        good=patch[(patch>.07)&(patch<1.2)]
        ok=good.size>=6 and np.ptp(good)<=.003
        z=float(np.median(good)) if len(good) else 0.
        out.append([(u-K[0,2])*z/K[0,0],(v-K[1,2])*z/K[1,1],z])
        valid.append(ok)
        diagnostics.append(dict(nonzero_count=int(len(good)), median_m=z,
                                range_mm=float(np.ptp(good)*1000) if len(good) else None, accepted=bool(ok)))
    return np.array(out),np.array(valid),diagnostics

def project(T,points,K):
    pts=points@T[:3,:3].T+T[:3,3]
    return (pts@K.T)[:,:2]/pts[:,2,None]

def fit(points, uv, K, indexes):
    points=np.ascontiguousarray(points[indexes],dtype=np.float64)
    uv=np.ascontiguousarray(uv[indexes],dtype=np.float64)
    if len(points)<8:
        return None
    cv2.setRNGSeed(1729)
    ok,r,t,inl=cv2.solvePnPRansac(points,uv,K,None,iterationsCount=1000,
                                reprojectionError=2.,confidence=.999,flags=cv2.SOLVEPNP_EPNP)
    if not ok or inl is None or len(inl)<6:
        return None
    ix=inl[:,0]
    ok,r,t=cv2.solvePnP(points[ix],uv[ix],K,None,r,t,True,flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok:
        return None
    T=np.eye(4);T[:3,:3]=cv2.Rodrigues(r)[0];T[:3,3]=t[:,0]
    assert np.isfinite(T).all() and np.linalg.det(T[:3,:3])>.999999
    if np.min((points@T[:3,:3].T+T[:3,3])[:,2])<=0:
        return None
    return T,np.asarray(indexes)[ix]

models={}
for name,(u,us,x,xs) in MODELS.items():
    assert sha(u)==us and sha(x)==xs
    models[name]=(metric.MetricFk(u.read_text()),metric.handeye(x)[0])
fk,eye=models['deployed']
witness_hashes={}
def witnesses(label):
    if label=='bare_table':
        p=M/'gen36_coordinate_chain_audit_20261121_a01/current_witnesses.json'
        d=json.loads(p.read_bytes());witness_hashes[str(p)]=sha(p)
        cam0=fk(d['anchor_feedback_rad'])@eye
        plane0=OPT.T@cam0.T@np.array(d['anchor_plane'])
        points0=np.array([d['anchor_position'],*d['anchor_footprint']])
        points0=np.column_stack([points0,np.ones(len(points0))])@np.linalg.inv(cam0@OPT).T
        planes=[OPT.T@np.array(r['plane_camera']) for r in d['rows']]
    else:
        p=EVID/'perception/replay.json'
        d=json.loads(p.read_bytes());witness_hashes[str(p)]=sha(p)
        fact=M/'gen36_a04_offline_model_comparison_20261121/factorial.json'
        f=json.loads(fact.read_text());witness_hashes[str(fact)]=sha(fact)
        cam0=np.array(f['results']['deployed']['base_camera_by_stamp'][str(d['initial_source_ns'])])
        plane0=OPT.T@cam0.T@np.array(d['immutable_plane'])
        points0=np.array([d['anchor'],*d['footprint']])
        points0=np.column_stack([points0,np.ones(len(points0))])@np.linalg.inv(cam0@OPT).T
        planes=[OPT.T@np.array(r['plane_camera']) for r in d['rows'] if r['observed']]
    return plane0,points0,np.array(planes)

results={}
for label in ('black_mat','bare_table'):
    d=json.loads((args.directory/(label+'.json')).read_text())
    arrays=np.load(args.directory/(label+'.npz'),allow_pickle=False)
    fx,fy,cx,cy=d['intrinsics'];K=np.array([[fx,0,cx],[0,fy,cy],[0,0,1.]])
    uv0,uv1=np.array(d['uv0']),np.array(d['uv1'])
    xyz0,ok0,diag0=depth_points(uv0,arrays['depth0'],d['depth_scale'],K)
    xyz1,ok1,diag1=depth_points(uv1,arrays['depth1'],d['depth_scale'],K)
    mask=np.array(d['inside'],bool)
    p0,w0,planes=witnesses(label)
    motions={name:np.linalg.solve(m(d['q'][1])@x@OPT,m(d['q'][0])@x@OPT) for name,(m,x) in models.items()}
    def evaluate(T):
        errors=[]
        for p1 in planes:
            mapped=T.T@p1;mapped/=np.linalg.norm(mapped[:3])
            p=p0/np.linalg.norm(p0[:3])
            if mapped[:3]@p[:3]<0:mapped=-mapped
            errors.append(float(np.max(np.abs(w0@(mapped-p)))*1000))
        common=ok0&ok1
        xyz_error=np.linalg.norm(xyz0[common]@T[:3,:3].T+T[:3,3]-xyz1[common],axis=1)*1000
        return dict(T_endoptical_startoptical=T.tolist(),rotation_deg=angle(T[:3,:3]),
                    translation_mm=float(np.linalg.norm(T[:3,3])*1000),
                    reprojection_all_valid_px=summary(np.linalg.norm(project(T,xyz0[ok0],K)-uv1[ok0],axis=1)),
                    endpoint_3d_residual_mm=summary(xyz_error),
                    heldout_table_witness_mm=summary(errors),per_frame_table_witness_mm=errors,
                    pose_difference_from_models={n:dict(rotation_deg=angle(T[:3,:3]@v[:3,:3].T),
                      translation_mm=float(np.linalg.norm(T[:3,3]-v[:3,3])*1000)) for n,v in motions.items()})
    res=dict(features=len(uv0),usable_source_depth=int(ok0.sum()),usable_target_depth=int(ok1.sum()),
             usable_both_depth=int((ok0&ok1).sum()),depth_source_samples=diag0,depth_target_samples=diag1,
             models={n:evaluate(T) for n,T in motions.items()},fits={})
    for group,gmask in [('target_only',mask),('all',np.ones(len(mask),bool))]:
        indexes=np.flatnonzero(ok0&gmask)
        fitted=fit(xyz0,uv1,K,indexes)
        if fitted is None:
            res['fits'][group]=dict(status='insufficient_support',n=len(indexes));continue
        T,inliers=fitted;v=evaluate(T)
        v.update(inlier_indexes=inliers.tolist(),train_indexes=indexes.tolist(),cross_validation=[])
        for fold in range(3):
            train=indexes[np.arange(len(indexes))%3!=fold]
            test=indexes[np.arange(len(indexes))%3==fold]
            f=fit(xyz0,uv1,K,train)
            if f is None:
                v['cross_validation'].append(dict(fold=fold,status='insufficient_support'));continue
            F,ii=f;row=evaluate(F)
            row.update(fold=fold,train_indexes=train.tolist(),test_indexes=test.tolist(),
                       heldout_reprojection_px=summary(np.linalg.norm(project(F,xyz0[test],K)-uv1[test],axis=1)))
            v['cross_validation'].append(row)
        backwards=fit(xyz1,uv0,K,np.flatnonzero(ok1&gmask))
        if backwards:
            B,ii=backwards;cycle=B@T
            v['reverse_fit']=evaluate(np.linalg.inv(B))
            v['roundtrip_pose_disagreement']=dict(rotation_deg=angle(cycle[:3,:3]),
               translation_mm=float(np.linalg.norm(cycle[:3,3])*1000))
        sv=np.linalg.svd(xyz0[indexes]-xyz0[indexes].mean(axis=0),compute_uv=False)
        v['source_geometry_singular_values_m']=sv.tolist()
        res['fits'][group]=v
    results[label]=res
    print(label, 'depth',int(ok0.sum()),int(ok1.sum()), 'target',int((ok0&mask).sum()),flush=True)
    for name,r in {**res['models'],**res['fits']}.items():
        print(name,{k:r.get(k) for k in ('rotation_deg','translation_mm','heldout_table_witness_mm','reprojection_all_valid_px','roundtrip_pose_disagreement')},flush=True)

report=dict(results=results,opencv=cv2.__version__,numpy=np.__version__,witness_sources=witness_hashes,
  protocol=dict(depth_patch='3x3, at least 6 valid depths in (0.07,1.2) m, range <=3 mm; median depth',
   fit='EPnP RANSAC 2 px, 1000 iterations, confidence .999, RNG 1729, iterative refinement on consensus',
   validation='3 folds by archived feature order modulo 3; backward fit independent of source depths',
   table_holdout='Frozen planes/footprint never fit motion. target_only excludes source support pixels.',
   limits='Sparse correlated tracks and RGB/depth calibration bias may limit accuracy; not robot calibration or motion authorization.'),
  source_script_sha256=sha(Path(__file__)),physical_commands=0)
with args.output.open('x') as h:
    json.dump(report,h,indent=2,allow_nan=False)
