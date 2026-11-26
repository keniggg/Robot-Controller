#!/usr/bin/env python3
"""Offline numeric test of the archived RealSense depth-to-color align profile."""
import argparse
import json
from pathlib import Path

import numpy as np

from camera_audit import SDK_SO, checked, load, load_sdk, sdk_intr, write

SSE_SOURCE = 'https://github.com/realsenseai/librealsense/blob/v2.56.5/src/proc/sse/sse-align.cpp'
_point = np.float32


def model_factory(profile, sdk):
    raw = profile['native_depth_intrinsics']
    rgb = profile['color_intrinsics']
    if any(raw['coeffs']) or rgb['model'] != 'inverse_brown_conrady':
        raise ValueError('unexpected D405 distortion profile')
    ext = profile['depth_to_color_extrinsics']
    r = np.array(ext['rotation_column_major'],dtype=_point).reshape((3,3),order='F')
    t = np.array(ext['translation_m'],dtype=_point)
    fov_depth = sdk.rs2_fov(sdk_intr(sdk,raw))
    fov_color = sdk.rs2_fov(sdk_intr(sdk,rgb))
    footprint = any(raw[key]/fov_depth[k] < rgb[key]/fov_color[k] for k,key in enumerate(('width','height')))
    grid_y,grid_x = np.indices((raw['height'],raw['width']),dtype=_point)
    return r, t, raw, rgb, grid_x, grid_y, footprint


def project(z_count, cfg, offset):
    rotation, trans, raw, rgb, grid_x, grid_y, _ = cfg
    z = z_count
    x = ((grid_x + _point(offset) - _point(raw['cx']))/_point(raw['fx']))*z
    y = ((grid_y + _point(offset) - _point(raw['cy']))/_point(raw['fy']))*z
    xyz_color = np.stack([r[0]*x + (r[1]*y + (r[2]*z+t)) for r,t in zip(rotation,trans)],axis=-1)
    with np.errstate(divide='ignore',invalid='ignore'):
        normal = xyz_color[:,:,:2]/xyz_color[:,:,2:3]
    return xyz_color, normal * [_point(rgb['fx']),_point(rgb['fy'])] + [_point(rgb['cx']),_point(rgb['cy'])]


def replay(plane, scale, cfg):
    *_, footprint = cfg
    z = plane.astype(_point)*_point(scale)
    _, left = project(z, cfg, -.5)
    right = project(z,cfg,.5)[1] if footprint else left
    good = plane>0
    left = np.rint(left[good]+_point(.5)).astype(np.int32)
    right = np.rint(right[good]+_point(.5)).astype(np.int32)
    counts = plane[good]
    # Derivative of this profile near unavailable zero ranges can be large.
    # Range-bounded offsets rather than allocating a dense N-source array.
    max_y, max_x = np.max(right-left,axis=0)[::-1]
    if max_y > 15 or max_x > 15:
        raise ValueError('unexpected projective footprint')
    h,w = plane.shape
    sentinel=65536
    output=np.full((h,w),sentinel,dtype=np.int32)
    for oy in range(max(0,int(max_y))+1):
        for ox in range(max(0,int(max_x))+1):
            u,v=left[:,0]+ox,left[:,1]+oy
            pass_=(u>=0)&(u<w)&(v>=0)&(v<h)&(u<=right[:,0])&(v<=right[:,1])
            np.minimum.at(output,(v[pass_],u[pass_]),counts[pass_])
    return np.where(output==sentinel,0,output).astype(np.uint16)


def main(root, prior, sdk_path):
    evidence={}
    sdk=load_sdk(checked(sdk_path,evidence))
    frames=load(checked(prior/'datasets/carton_real/index.json', evidence))
    p=Path(frames[0]['origin']['upstream_metadata.json']['source_path'])
    profile=load(checked(p,evidence,frames[0]['origin']['upstream_metadata.json']['sha256']))['profile']
    cfg=model_factory(profile,sdk)
    ref=load(checked(prior/'results/geometry/geometry_config.json',evidence))
    kr=profile['rectification']['output_intrinsics']
    # Compare true RGB pullback ray target to hypothetical no-distortion
    # alignment at exactly the historical corners, using the original SDK
    # projected color ray. Result is a local analytic pixel-domain delta.
    c_model=sdk_intr(sdk,profile['color_intrinsics'])
    corner_domain_check={}
    for view in ('A','B'):
        corners=np.array(ref['views'][view]['corners_xy'],float)
        rays=np.column_stack(((corners[:,0]-kr['cx'])/kr['fx'],
                             (corners[:,1]-kr['cy'])/kr['fy'],np.ones(4)))
        no_dist=rays[:,:2]*[c_model.fx,c_model.fy]+[c_model.ppx,c_model.ppy]
        dist=np.array([sdk.rs2_project_point_to_pixel(c_model,ray) for ray in rays])
        diff=no_dist-dist
        corner_domain_check[view]=dict(rectified_corners_xy=corners.tolist(), scalar_distorted_rgb_xy=dist.tolist(),
            pinhole_projection_in_native_rgb_dimensions_xy=no_dist.tolist(), continuous_sse_minus_scalar_xy_px=diff.tolist(),
            displacement_magnitude_px=np.linalg.norm(diff,axis=1).tolist())
    rows=[]
    for row in frames:
        folder=Path(row['origin']['upstream_metadata.json']['source_path']).parent
        manifest=load(checked(folder/'manifest.json',evidence))['files']
        frame_profile=load(checked(folder/'upstream_metadata.json',evidence,row['origin']['upstream_metadata.json']['sha256']))['profile']
        if frame_profile.get('rectification',{}).get('digest')!=profile['rectification']['digest'] or frame_profile['depth_to_color_extrinsics']!=profile['depth_to_color_extrinsics'] or frame_profile['native_depth_intrinsics']!=profile['native_depth_intrinsics']:
            raise ValueError('input profile changed across frames')
        a,b=(np.load(checked(folder/name,evidence,manifest[name]['sha256']),allow_pickle=False) for name in ['depth_native.npy','depth_aligned_unfiltered.npy'])
        c=replay(a,profile['depth_scale_m_per_unit'],cfg)
        err=np.abs(b.astype(np.int64)-c.astype(np.int64))
        rows.append(dict(sample_id=row['sample_id'],aligned_path=str(folder/'depth_aligned_unfiltered.npy'),
            native_path=str(folder/'depth_native.npy'),exact_fraction=float((err==0).mean()),
            mismatched_pixels=int((err!=0).sum()), validity_mismatch=int(((b==0)!=(c==0)).sum()),
            max_abs_count_delta=int(err.max())))
    result=dict(script_sha256=checked(Path(__file__).resolve(),evidence) and evidence[str(Path(__file__).resolve())],
        method='NumPy float32 re-expression of SDK SSE alignment, historical inverse Brown color profile follows no-distortion default; never invokes device APIs',
        SDK_source=SSE_SOURCE, corner_hypothesis_scope='continuous color-plane shift at historical raw rays if inverse-Brown coefficients are omitted by SDK SSE align. This is not a measured image registration error, and does not include edge rasterization.',
        corner_domain_check=corner_domain_check, uses_two_corner_footprint=bool(cfg[-1]), checks=rows,
        independent_rgb_depth_registration_truth=False, exact_frames=sum(row['mismatched_pixels']==0 for row in rows),
        frames=len(rows), source_hashes=evidence)
    write(root/'results/camera/sdk_sse_alignment_audit.json',result)
    print(json.dumps({k:result[k] for k in ('uses_two_corner_footprint','corner_domain_check','exact_frames','frames')}))
    print('mismatch_count_per_frame', [r['mismatched_pixels'] for r in rows])


if __name__=='__main__':
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--root',type=Path,required=True)
    cli.add_argument('--prior',type=Path,required=True)
    cli.add_argument('--sdk-module',type=Path,default=SDK_SO)
    a=cli.parse_args()
    main(a.root.resolve(strict=True),a.prior.resolve(strict=True),a.sdk_module.resolve(strict=True))
