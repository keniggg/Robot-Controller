"""Offline sampled-surface distance and closed-mesh containment diagnostics."""
import argparse
import gzip
import hashlib
import json
import os
from pathlib import Path
import time
import numpy as np
from mesh_diagnostic import module, triangles, fk


def topology(tri):
    vertices,index=np.unique(tri.reshape(-1,3),axis=0,return_inverse=True)
    f=index.reshape(-1,3)
    edges=np.sort(np.concatenate([f[:,[0,1]],f[:,[1,2]],f[:,[2,0]]]),axis=1)
    _,n=np.unique(edges,axis=0,return_counts=True)
    return dict(vertices=len(vertices),faces=len(tri),edge_count=len(n),nonmanifold_edges=int(np.count_nonzero(n!=2)),watertight=bool(np.all(n==2)))


def ray_inside(points,tri,direction):
    direction=np.asarray(direction,dtype=float);direction/=np.linalg.norm(direction)
    e1=tri[:,1]-tri[:,0];e2=tri[:,2]-tri[:,0]
    h=np.cross(direction,e2);a=(e1*h).sum(axis=1)
    valid=np.abs(a)>1e-14
    inv=np.zeros(len(a));inv[valid]=1./a[valid]
    result=[]
    for begin in range(0,len(points),32):
        s=points[begin:begin+32,None,:]-tri[None,:,0,:]
        u=np.einsum('pnc,nc->pn',s,h)*inv
        q=np.cross(s,e1)
        v=(q@direction)*inv
        t=np.einsum('pnc,nc->pn',q,e2)*inv
        hits=(valid[None,:]&(u>=0)&(v>=0)&(u+v<=1)&(t>1e-10)).sum(axis=1)
        result.extend((hits%2==1).tolist())
    return np.array(result,dtype=bool)


def distances(points,tri):
    a,b,c=tri[:,0],tri[:,1],tri[:,2]
    ab=b-a;ac=c-a
    normal=np.cross(ab,ac);norm2=(normal*normal).sum(axis=1)
    d00=(ab*ab).sum(axis=1);d01=(ab*ac).sum(axis=1);d11=(ac*ac).sum(axis=1)
    denominator=d00*d11-d01*d01
    valid=(norm2>1e-24)&(denominator>1e-24)
    out=[];idx=[]
    for begin in range(0,len(points),32):
        p=points[begin:begin+32,None,:];ap=p-a
        d20=np.einsum('pnc,nc->pn',ap,ab);d21=np.einsum('pnc,nc->pn',ap,ac)
        v=(d11*d20-d01*d21)/np.where(valid,denominator,1.)
        w=(d00*d21-d01*d20)/np.where(valid,denominator,1.)
        projected=valid[None,:]&(v>=0)&(w>=0)&(v+w<=1)
        nd=np.einsum('pnc,nc->pn',ap,normal)
        best=np.where(projected,nd*nd/np.where(valid,norm2,1.),np.inf)
        for start,end in [(a,b),(b,c),(c,a)]:
            edge=end-start;length=(edge*edge).sum(axis=1)
            parameter=np.clip(np.einsum('pnc,nc->pn',p-start,edge)/np.where(length>1e-24,length,1.),0,1)
            delta=p-start-parameter[:,:,None]*edge
            best=np.minimum(best,np.einsum('pnc,pnc->pn',delta,delta))
        ix=best.argmin(axis=1)
        idx.extend(ix.tolist());out.extend(np.sqrt(best[np.arange(len(ix)),ix]).tolist())
    return np.array(out),np.array(idx)


def main():
    p=argparse.ArgumentParser();p.add_argument('--workspace',required=True);p.add_argument('--receipts',required=True);p.add_argument('--output',required=True);p.add_argument('--surface-frame',required=True,choices=['current_snapshot_base_estimate','phase_reference_base_estimate'])
    args=p.parse_args();W=Path(args.workspace);out=Path(args.output);assert not out.exists()
    start=time.time();cpu=time.process_time()
    cad=module(W/'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/robot/finger_cad_separation.py');assets=cad._validated_assets()
    failures=[];surfaces={};sources={}
    for f in sorted(Path(args.receipts).glob('sha256/*/*.json.gz')):
        raw=gzip.decompress(f.read_bytes());sha=hashlib.sha256(raw).hexdigest();assert sha==f.name.split('.')[0]
        d=json.loads(raw);sources[sha]=str(f)
        if d['kind']=='frozen_contact_surface':surfaces[d['coordinate_frame']]=(sha,d)
        else:failures.append((sha,d))
    surface_sha,surface=surfaces[args.surface_frame]
    points=np.array(surface['points_base']);assert points.shape[1]==3
    ref=np.array(surfaces['phase_reference_base_estimate'][1]['points_base'])
    X=np.array(surface['snapshot_to_reference'])
    snapshot=np.array(surfaces['current_snapshot_base_estimate'][1]['points_base'])
    frame_diff=float(np.max(np.abs(snapshot@X[:3,:3].T+X[:3,3]-ref)))
    rows=[]
    for sha,d in failures:
        assert surface['snapshot_stamp_ns']==d['scene']['source_ns']
        q=np.array(d['first_failed_sample']['joint_positions_rad']);body=d['first_failed_sample']['body']
        T=fk(d['model']['xml'],d['checked_curve']['joint_names'],q)
        current=(points-T[:3,3])@T[:3,:3]
        # The reference body-name reversal is the unchanged validated mapping.
        t,asset=triangles(cad,assets,assets[cad._REFERENCE_URDF].decode(),cad._REFERENCE_URDF,
            'right_finger' if body=='left_finger' else 'left_finger',
            .025 if body=='left_finger' else -.025,-.5 if body=='left_finger' else .5,d['opening_m'])
        topo=topology(t);assert topo['watertight']
        dirs=([1.,.371,.173],[.127,1.,.423],[.211,.349,1.])
        inside=np.stack([ray_inside(current,t,v) for v in dirs])
        disagree=np.flatnonzero(np.any(inside!=inside[0],axis=0))
        dist,nearest=distances(current,t)
        ii=np.flatnonzero(np.all(inside,axis=0));near=np.argsort(dist)[:5]
        row=dict(receipt_sha256=sha,body=body,component='reference',asset=asset,topology=topo,
          observed_surface_point_count=len(points),inside_point_count=len(ii),inside_point_indices=ii.tolist(),
          ray_disagreement_indices=disagree.tolist(),minimum_surface_distance_m=float(dist.min()),
          observed_points_within_0p6mm_count=int(np.count_nonzero(dist<=.0006)),
          observed_points_within_sqrt3_times_0p6mm_count=int(np.count_nonzero(dist<=np.sqrt(3)*.0006)),
          nearest_points=[dict(index=int(k),point_base_m=points[k].tolist(),point_tool_m=current[k].tolist(),distance_m=float(dist[k]),triangle_index=int(nearest[k]),inside=bool(inside[0,k])) for k in near])
        rows.append(row)
        print(json.dumps(dict(sha=sha[:12],inside=len(ii),ray_disagreements=len(disagree),min_distance_mm=1000*dist.min(),near_0p6mm=row['observed_points_within_0p6mm_count'])),flush=True)
    result=dict(schema=1,diagnostic_only=True,execution_authorized=False,physical_success=False,
      limitations=['Observed points do not certify unobserved volume free.',
      'Near-mesh point distances do not include RGB-D registration or calibration uncertainty.',
      'No original collision margin is removed and no motion is authorized.'],
      surface_sha256=surface_sha,surface_frame=args.surface_frame,source_paths=sources,snapshot_to_reference_roundtrip_max_difference_m=frame_diff,
      script_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
      resource=dict(cpu_affinity=sorted(os.sched_getaffinity(0)),elapsed_s=time.time()-start,cpu_s=time.process_time()-cpu),results=rows)
    out.write_text(json.dumps(result,sort_keys=True,indent=2,allow_nan=False)+'\n')
    print('OUTPUT_SHA256',hashlib.sha256(out.read_bytes()).hexdigest(),flush=True)


if __name__=='__main__':main()
