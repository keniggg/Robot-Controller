#!/usr/bin/env python3
"""One-factor counterfactual for SDK inverse-Brown alignment, with frozen physical geometry."""
import argparse
import importlib.util
import json
from pathlib import Path

import numpy as np

from camera_audit import SDK_SO, checked, load, load_sdk, pinhole_k, pinhole_project, write
from sdk_sse_audit import model_factory, project


def distortion_pixel_projection(z, cfg, offset):
    """Apply scalar SDK color projection to the original SSE-transformed rays."""
    xyz, _ = project(z,cfg,offset)
    rgb=cfg[3]
    with np.errstate(divide='ignore',invalid='ignore'):
        x,y=(xyz[...,i]/xyz[...,2] for i in range(2))
    # Scalar rs2_project_point_to_pixel inverse Brown branch, unchanged
    # half-pixel/two-corner SSE footprint added afterwards.
    c=np.asarray(rgb['coeffs'],dtype=np.float32)
    rr=x*x+y*y
    f=1+c[0]*rr+c[1]*rr*rr+c[4]*rr*rr*rr
    x,y=x*f,y*f
    dx=x+2*c[2]*x*y+c[3]*(rr+2*x*x)
    dy=y+2*c[3]*x*y+c[2]*(rr+2*y*y)
    return np.stack([dx*np.float32(rgb['fx'])+np.float32(rgb['cx']),
                     dy*np.float32(rgb['fy'])+np.float32(rgb['cy'])],axis=-1)


def counterfactual(plane, scale, cfg):
    valid=plane>0
    z=plane.astype(np.float32)*np.float32(scale)
    start,stop=(np.rint(distortion_pixel_projection(z,cfg,offset)[valid]+.5).astype(np.int32) for offset in (-.5,.5))
    if not cfg[-1]:
        raise ValueError('analysis assumes the archived SSE two-corner footprint')
    counts=plane[valid]
    max_x,max_y=np.max(stop-start,axis=0)
    if max_x>15 or max_y>15:
        raise ValueError('unexpected footprint growth')
    h,w=plane.shape
    output=np.full((h,w),65536,dtype=np.int32)
    for oy in range(max(0,int(max_y))+1):
        for ox in range(max(0,int(max_x))+1):
            x,y=start[:,0]+ox,start[:,1]+oy
            inside=(x>=0)&(x<w)&(y>=0)&(y<h)&(x<=stop[:,0])&(y<=stop[:,1])
            np.minimum.at(output,(y[inside],x[inside]),counts[inside])
    return np.where(output==65536,0,output).astype(np.uint16)


def module_from(path):
    spec=importlib.util.spec_from_file_location('prior_geometry_numeric',path)
    module=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def analyze_geometry(rect, top, support, k, scale, corners, geometry):
    z=rect.astype(float)*scale
    good=top & support & (z>0)
    xyz=geometry.rect_points(z,k)
    normal,offset,fit=geometry.fit_plane(xyz[good])
    corner_points=geometry.intersect(corners,normal,offset,k)
    edges=geometry.measures(corner_points)
    return dict(count=int(good.sum()),supported_top_pixels=int((top & support).sum()),
                plane=fit,long_mm=edges['long_mm'],short_mm=edges['short_mm'],
                corners_camera_m=edges['corners_camera_m'])


def describe(values):
    return {k:float(v) for k,v in zip(['minimum','median','maximum'],np.quantile(values,[0,.5,1]))}


def main(root, prior, sdk_path):
    evidence={}
    source_input=checked(prior/'datasets/carton_real/index.json',evidence)
    frames=load(source_input)
    upstream_path=Path(frames[0]['origin']['upstream_metadata.json']['source_path'])
    cfg=load(checked(prior/'results/geometry/geometry_config.json',evidence))
    path_geometry_fn=checked(prior/'results/geometry/measure_visible_geometry.py',evidence)
    geometry=module_from(path_geometry_fn)
    profile=load(checked(upstream_path,evidence,frames[0]['origin']['upstream_metadata.json']['sha256']))['profile']
    sdk=load_sdk(checked(sdk_path,evidence))
    sse_cfg=model_factory(profile,sdk)
    scale=profile['depth_scale_m_per_unit']
    k=pinhole_k(profile['geometry_intrinsics'])
    support_path=checked(root/'results/camera/rectification_support.npz',evidence)
    with np.load(support_path,allow_pickle=False) as archive:
        source=archive['source_indices'].copy()
        target=archive['target_indices'].copy()
        support=archive['depth_support_mask'].copy()
    rows=[]
    for view in ('A','B'):
        settings=cfg['views'][view]
        corners=np.asarray(settings['corners_xy'],float)
        top,_,_=geometry.masks(support.shape,corners,settings['table_rect_xyxy'])
        for row in (r for r in frames if r['burst']==settings['session']):
            folder=Path(row['origin']['upstream_metadata.json']['source_path']).parent
            manifest=load(checked(folder/'manifest.json',evidence))['files']
            raw,baseline=(np.load(checked(folder/name,evidence,manifest[name]['sha256']),allow_pickle=False)
                          for name in ('depth_native.npy','depth_rectified_unfiltered.npy'))
            corrected_aligned=counterfactual(raw,scale,sse_cfg)
            corrected_rect=np.zeros_like(baseline)
            corrected_rect.ravel()[target]=corrected_aligned.ravel()[source]
            before=analyze_geometry(baseline,top,support,k,scale,corners,geometry)
            after=analyze_geometry(corrected_rect,top,support,k,scale,corners,geometry)
            meta=load(checked(folder/'metadata.json',evidence,row['origin']['metadata.json']['sha256']))
            T=np.asarray(meta['T_base_from_color_optical']['depth']['T_base_from_optical'])
            delta_z_mm=(corrected_rect.astype(float)-baseline)*scale*1000
            rows.append(dict(view=view,frame_id=row['frame_id'],sample_id=row['sample_id'],
                raw_input_path=str(folder/'depth_native.npy'),
                rectified_reference_path=str(folder/'depth_rectified_unfiltered.npy'),
                original=before,with_distortion=after,short_edge_difference_mm=after['short_mm']-before['short_mm'],
                long_edge_difference_mm=after['long_mm']-before['long_mm'],
                native_depth_source_counts_preserved=True,
                top_scoped_supported_depth_cells_changed=int(np.count_nonzero(top & support & (delta_z_mm!=0))),
                T_base_from_color_optical=T.tolist()))
    summaries={}
    for view in ('A','B'):
        part=[r for r in rows if r['view']==view]
        summaries[view]=dict(
            baseline_short_mm=describe([r['original']['short_mm'] for r in part]),
            adjusted_short_mm=describe([r['with_distortion']['short_mm'] for r in part]),
            paired_short_delta_mm=describe([r['short_edge_difference_mm'] for r in part]),
            paired_long_delta_mm=describe([r['long_edge_difference_mm'] for r in part]),
            baseline_plane_rms_mm=describe([r['original']['plane']['residual_rms_mm'] for r in part]),
            adjusted_plane_rms_mm=describe([r['with_distortion']['plane']['residual_rms_mm'] for r in part]),
            top_scoped_supported_depth_cells_changed=describe([r['top_scoped_supported_depth_cells_changed'] for r in part]))
    cross=[]
    for i,(row_a,row_b) in enumerate(zip([r for r in rows if r['view']=='A'],[r for r in rows if r['view']=='B'])):
        t_B_A=np.linalg.inv(np.asarray(row_b['T_base_from_color_optical'])) @ np.asarray(row_a['T_base_from_color_optical'])
        projected={}
        errors={}
        for label in ('original','with_distortion'):
            points=np.asarray(row_a[label]['corners_camera_m'])
            b_frame=points@t_B_A[:3,:3].T+t_B_A[:3,3]
            p=pinhole_project(b_frame,k)
            projected[label]=p
            errors[label]=np.linalg.norm(p-np.asarray(cfg['views']['B']['corners_xy']),axis=1)
        cross.append(dict(A_frame=row_a['sample_id'], B_frame=row_b['sample_id'], T_B_from_A=t_B_A.tolist(),
            A_to_B_baseline_xy=projected['original'].tolist(),A_to_B_distortion_xy=projected['with_distortion'].tolist(),
            projection_shift_px=np.linalg.norm(projected['with_distortion']-projected['original'],axis=1).tolist(),
            baseline_residual_px=errors['original'].tolist(),distortion_residual_px=errors['with_distortion'].tolist()))
    result=dict(method='freeze historical SDK intrinsics, columns-major extrinsics, saved T_B_from_A, raw depth counts, SSE rounding/min-Z collision and rectification index map. Reintroduce omitted inverse-Brown destination projection only, with historical plane fitter and fixed historical manual corners.',
        applicability='Supervised offline counterfactual sensitivity, not production repair or physical truth. A to B derived from first source plane and same B corner picks; B point cloud independently records conditional short-edge bias.',
        prior_geometry_scope='two historical visible-top polygons, no temporal or specimen independence',
        actual_data_mutated=False, rows=rows, summaries=summaries, paired_cross_view=cross,source_hashes=evidence)
    write(root/'results/camera/sdk_alignment_sensitivity.json',result)
    print(json.dumps(dict(first_cross_view=cross[0],summaries=summaries),ensure_ascii=False))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    p.add_argument('--prior',type=Path,required=True)
    p.add_argument('--sdk-module',type=Path,default=SDK_SO)
    a=p.parse_args()
    main(a.root.resolve(strict=True),a.prior.resolve(strict=True),a.sdk_module.resolve(strict=True))
