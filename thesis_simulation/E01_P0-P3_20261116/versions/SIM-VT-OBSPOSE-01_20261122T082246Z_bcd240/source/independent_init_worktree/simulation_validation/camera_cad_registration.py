"""Read-only rigid registration of official D405 CAD to A's camera components.

No mechanics, calibration, transparency or admission flags are modified.
Report ambiguity and residuals; a best fit is not a calibrated optical frame.
"""
import argparse
import itertools
import json
import os
from pathlib import Path
import struct
import time

from .evidence import reference,write_new
from .camera_model_audit import triangle_hits


def triangles(np,path):
    raw=Path(path).read_bytes();count=struct.unpack('<I',raw[80:84])[0]
    if len(raw)!=84+50*count:raise ValueError('expected binary STL with exact triangle count')
    return np.frombuffer(raw,dtype=np.dtype([('normal','<f4',(3,)),('v','<f4',(3,3)),('attribute','<u2')]),offset=84,count=count)['v'].astype(float)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--official-stl',type=Path,required=True)
    parser.add_argument('--palm-stl',type=Path,required=True)
    parser.add_argument('--optical-diagnostic',type=Path,required=True)
    args=parser.parse_args()
    if os.environ.get('INTEGRATED_SANDBOX')!='1':raise RuntimeError('kernel-isolated analysis required')
    import numpy as np
    from scipy.spatial import cKDTree
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components
    out=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    ref=json.loads(args.optical_diagnostic.read_bytes())
    origin=np.array(ref['calibrated_pinhole_origin']);forward=np.array([-.03977481663336216,.003172496405352383,.9992036325135836])
    # The forward direction is reconstructed from the pinned original audit's
    # origin and first hit, not chosen to improve CAD registration.
    forward=np.array(ref['hits'][0]['hit'])-origin;forward/=np.linalg.norm(forward)
    mesh=triangles(np,args.palm_stl);source_tri=triangles(np,args.official_stl)*.001
    if reference(args.palm_stl)['sha256']!=ref['mesh']['sha256']:raise ValueError('A mesh identity mismatch')
    v,inv=np.unique(mesh.reshape(-1,3),axis=0,return_inverse=True);f=inv.reshape(-1,3)
    edges=np.concatenate([f[:,[0,1]],f[:,[1,2]],f[:,[2,0]]]);graph=coo_matrix((np.ones(len(edges)),(edges[:,0],edges[:,1])),shape=(len(v),len(v)))
    count,labels=connected_components(graph,directed=False);face_labels=labels[f[:,0]]
    intersected=sorted({int(face_labels[i]) for i,d,front in triangle_hits(np,mesh,origin,forward)})
    selected=np.isin(face_labels,intersected);target=np.unique(mesh[selected].reshape(-1,3),axis=0)
    source=np.unique(source_tri.reshape(-1,3),axis=0)
    target_tree=cKDTree(target);sc=source.mean(0);tc=target.mean(0)
    _,_,source_axes=np.linalg.svd(source-sc,full_matrices=False)
    _,_,target_axes=np.linalg.svd(target-tc,full_matrices=False)
    started=time.monotonic();rows=[]
    for permutation in itertools.permutations(range(3)):
        for signs in itertools.product((-1,1),repeat=3):
            rot=target_axes.T@np.eye(3)[:,permutation]@np.diag(signs)@source_axes
            if np.linalg.det(rot)<0:continue
            t=tc-rot@sc;previous=float('inf');iterations=0
            for iteration in range(100):
                if time.monotonic()-started>45:raise TimeoutError('bounded CAD registration exceeded 45 seconds')
                moved=source@rot.T+t;dist,indices=target_tree.query(moved)
                # Use every official vertex: no trimming of inconvenient faces.
                x=source-sc;y=target[indices];yc=y.mean(0)
                u,_,vt=np.linalg.svd(x.T@(y-yc));correction=np.eye(3);correction[-1,-1]=np.linalg.det(vt.T@u.T)
                rot=vt.T@correction@u.T;t=yc-rot@sc
                error=float(np.mean(dist**2));iterations=iteration+1
                if abs(previous-error)<1e-18:break
                previous=error
            moved=source@rot.T+t;dist=target_tree.query(moved)[0];back=cKDTree(moved).query(target)[0]
            rows.append(dict(rotation=rot.tolist(),translation=t.tolist(),iterations=iterations,
                rms_m=float(np.sqrt(np.mean(dist**2))),p95_m=float(np.percentile(dist,95)),max_m=float(max(dist)),
                reverse_rms_m=float(np.sqrt(np.mean(back**2))),reverse_p95_m=float(np.percentile(back,95)),
                nominal_optical_origin_m=(rot@np.array([.009,0.,-.0038])+t).tolist(),
                nominal_forward=(rot@np.array([0.,0.,1.])).tolist()))
    rows.sort(key=lambda r:r['rms_m']+r['reverse_rms_m'])
    for row in rows:
        row['origin_distance_from_current_handeye_m']=float(np.linalg.norm(np.array(row['nominal_optical_origin_m'])-origin))
        row['axis_angle_from_current_handeye_deg']=float(np.degrees(np.arccos(np.clip(np.dot(row['nominal_forward'],forward),-1,1))))
    best=rows[0];rot=np.array(best['rotation']);t=np.array(best['translation'])
    np.savez_compressed(out/'registered_geometry.npz',official_vertices=source,assembly_vertices=target,rotation=rot,translation=t,
                        current_optical_origin=origin,current_forward=forward)
    result=dict(schema=1,kind='official_D405_to_A_read_only_CAD_registration',
        sources=[reference(args.official_stl),reference(args.palm_stl),reference(args.optical_diagnostic)],
        component_count=int(count),intersected_components=intersected,source_vertices=len(source),target_vertices=len(target),
        initializations=len(rows),fits=rows,wall_sec=time.monotonic()-started,
        nominal_origin_source='official _d405.urdf.xacro: mesh front plane offset .0038m and left imager .009m; mesh z is forward',
        model_modified=False,calibration_modified=False,physical_optics_accepted=False,real_mj_step_calls=0)
    write_new(out/'results.json',result)
    print(json.dumps(dict(best=best,wall_sec=result['wall_sec'],model_modified=False),ensure_ascii=False))


if __name__=='__main__':main()
