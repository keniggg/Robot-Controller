"""Rebuild historical rectification support using SDK math, never a device.

The complete source/target index digest must match historical metadata before
any empirical mask can be exported. Original depth arrays are read-only.
"""
import argparse, base64, hashlib, importlib.metadata, json, zlib
from pathlib import Path
import numpy as np
import pyrealsense2 as rs


def hash_file(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def canonical(d):return hashlib.sha256(json.dumps(d,sort_keys=True,separators=(',',':')).encode()).hexdigest()


def reconstruct_support(contract):
    src=contract['source_intrinsics'];out=contract['output_intrinsics'];offset=contract['canvas_translation_px']
    intrinsic=rs.intrinsics();intrinsic.width=src['width'];intrinsic.height=src['height']
    intrinsic.fx=src['fx'];intrinsic.fy=src['fy'];intrinsic.ppx=src['cx'];intrinsic.ppy=src['cy']
    intrinsic.model=getattr(rs.distortion,src['model']);intrinsic.coeffs=src['coeffs']
    u,v=np.meshgrid(np.arange(src['width']),np.arange(src['height']))
    pixels=np.c_[u.ravel(),v.ravel()].astype(float)
    rays=np.asarray([rs.rs2_deproject_pixel_to_point(intrinsic,p.tolist(),1.) for p in pixels])
    dest_u=np.rint(src['fx']*rays[:,0]+src['cx']+offset[0]).astype(np.int64)
    dest_v=np.rint(src['fy']*rays[:,1]+src['cy']+offset[1]).astype(np.int64)
    if (dest_u<0).any() or (dest_u>=out['width']).any() or (dest_v<0).any() or (dest_v>=out['height']).any():raise ValueError('historical_map_outside_declared_canvas')
    source=np.arange(u.size,dtype=np.int64);target=dest_v*out['width']+dest_u
    if len(np.unique(target))!=len(source):raise ValueError('historical_map_not_injective')
    digest=hashlib.sha256(source.tobytes()+target.tobytes()).hexdigest()
    if digest!=contract['depth_forward_map_sha256']:raise ValueError('SDK_reconstructed_map_digest_mismatch')
    support=np.zeros((out['height'],out['width']),bool);support.ravel()[target]=True
    rgb_encoded=base64.b64decode(contract['rgb_valid_mask_zlib_base64'],validate=True)
    # Historical bounded shape caps expansion; reject trailing/oversized streams.
    count=support.size;expected=(count+7)//8;decoder=zlib.decompressobj();packed=decoder.decompress(rgb_encoded,expected+1)
    if len(packed)!=expected or not decoder.eof or decoder.unconsumed_tail or decoder.unused_data:raise ValueError('rgb_support_encoding_invalid')
    rgb_support=np.unpackbits(np.frombuffer(packed,np.uint8))[:count].reshape(support.shape).astype(bool)
    if hashlib.sha256(rgb_support.tobytes()).hexdigest()!=contract['rgb_valid_mask_sha256']:raise ValueError('rgb_support_digest_mismatch')
    return source,target,support,rgb_support,digest


def build(source_root,output):
    source_root=Path(source_root);output=Path(output);output.mkdir(parents=True,exist_ok=True)
    first=next(source_root.glob('*/frames/*/upstream_metadata.json'))
    u=json.loads(first.read_text());contract=u['profile']['rectification']
    source,target,support,rgb_support,digest=reconstruct_support(contract)
    map_arrays={'source_indices':source,'target_indices':target,'depth_support_mask':support,'rgb_support_mask':rgb_support}
    np.savez_compressed(output/'rectification_support.npz',**map_arrays)
    camera_sig=canonical({'source_domain':'rectified_unfiltered','output_intrinsics':contract['output_intrinsics'],'rectification_digest':contract['digest']})
    index={'scope':'measured_condition_local','default_enabled':False,'source_root':str(source_root),'camera_signature':camera_sig,'source_domain':'rectified_unfiltered','output_shape':list(support.shape),'support_path':'rectification_support.npz','support_sha256':hash_file(output/'rectification_support.npz'),'map_digest':digest,'expected_map_digest':contract['depth_forward_map_sha256'],'map_digest_matched':True,'support_pixel_count':int(support.sum()),'structural_unmapped_depth_cells':int((~support).sum()),'rgb_support_pixel_count':int(rgb_support.sum()),'sdk_distribution_version':importlib.metadata.version('pyrealsense2'),'templates':[],'warning':'empirical source scene/raster only; no GT error model, no material/distance extrapolation, no iid target dropout interpretation'}
    for p in sorted(source_root.glob('*/frames/*/upstream_metadata.json')):
        meta=json.loads(p.read_text());c=meta['profile']['rectification']
        if c['depth_forward_map_sha256']!=digest or c['digest']!=contract['digest']:raise ValueError('mixed_historical_camera_configuration')
        f=p.parent;aligned=np.load(f/'depth_aligned_unfiltered.npy',allow_pickle=False);rect=np.load(f/'depth_rectified_unfiltered.npy',allow_pickle=False)
        if rect.shape!=support.shape or not np.array_equal(rect.ravel()[target],aligned.ravel()[source]) or np.any(rect[~support]):raise ValueError('historical_depth_not_exact_map_copy')
        loss=support & (rect==0)
        condition=f.parent.parent.name;stem=condition+'_'+f.name;np.savez_compressed(output/(stem+'.npz'),loss_mask=loss,support_mask=support)
        index['templates'].append({'condition_id':condition,'frame_id':f.name,'source_path':str(f/'depth_rectified_unfiltered.npy'),'source_sha256':hash_file(f/'depth_rectified_unfiltered.npy'),'metadata_path':str(p),'metadata_sha256':hash_file(p),'template_path':stem+'.npz','template_sha256':hash_file(output/(stem+'.npz')),'positive_depth_copy_verified':True,'loss_within_support_count':int(loss.sum()),'loss_ratio_within_support':float(loss.sum()/support.sum()),'structural_cells_excluded':True})
    (output/'mask_bank_index.json').write_text(json.dumps(index,ensure_ascii=False,indent=2)+'\n')
    return index

if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--source-root',required=True);parser.add_argument('--output',required=True);a=parser.parse_args()
    index=build(a.source_root,a.output)
    print(json.dumps({k:index[k] for k in ['scope','default_enabled','map_digest_matched','support_pixel_count','structural_unmapped_depth_cells','camera_signature']}))
