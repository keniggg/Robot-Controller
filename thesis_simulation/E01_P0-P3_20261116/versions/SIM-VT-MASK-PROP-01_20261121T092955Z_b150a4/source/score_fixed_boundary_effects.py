"""Separate image-edge and previously out-of-frame anchor support in fixed scores."""
import argparse
from collections import defaultdict
from pathlib import Path

import cv2
import numpy as np

from fixed_transform_comparison import (
    archive_file, binary_digest, coordinates, inside_footprints, LOCAL_MARGIN,
    METHODS, render_anchor, scores, unpack, writecsv, TRUTH_INDEX,
)
from recover_visual_sources import PARENT, read, sha, write
from replay_contact_baseline import asset, reader, require


def weighted(scores):
    tp, fp, fn=[sum(s[k] for s in scores) for k in ('tp_px','fp_px','fn_px')]
    return dict(tp_px=tp,fp_px=fp,fn_px=fn,iou_over_pooled_pixels=tp/(tp+fp+fn) if tp+fp+fn else None)


def main(root,parent):
    cv2.setNumThreads(1)
    realized = root/'predictions/fixed'
    unscored_path = realized/'fixed_transform_unscored.jsonl'
    seal = read(realized/'fixed_transform_prediction_seal.json')
    for filename,digest in seal['outputs'].items():
        asset(root,filename,digest)
    truth_receipt=archive_file(parent,TRUTH_INDEX)
    labels=list(reader(truth_receipt))
    with np.load(realized/'fixed_transform_masks.npz',allow_pickle=False) as packed:
        shape=tuple(packed['height_width'])
        experimental={m:packed[m] for m in METHODS}
    border=np.ones(shape,dtype=bool)
    border[LOCAL_MARGIN:-LOCAL_MARGIN,LOCAL_MARGIN:-LOCAL_MARGIN]=False
    logged=[]
    contexts={}
    verified=set()
    pooled=defaultdict(list)
    previous_i=None
    for row in reader(unscored_path):
        m,i=row['method'],row['frame_id']
        label=labels[i]
        require(row['frame_uid']==label['frame_uid'] and label['valid'],'Truth/observation join mismatch')
        if i!=previous_i:
            t=label['visible_mask']
            truth=np.load(asset(parent,t['path'],t['sha256'],verified),allow_pickle=False)
            previous_i=i
        if not row['original_mask_available'] or not row['fixed_mask_available']:
            continue
        old=np.load(asset(parent,row['original_mask_path'],row['original_mask_sha256'],verified),allow_pickle=False)
        new=unpack(experimental[m][i],shape)
        require(binary_digest(new)==row['fixed_mask_sha256'], 'Sealed raster changed')
        newly_present_known=np.zeros(shape,dtype=bool)
        if row['detector_anchor_reset']:
            contexts[m]={'coords':coordinates(old),
                         'outside':np.zeros(int(old.sum()),dtype=bool)}
        matrix=np.asarray(row['cumulative_matrix'],dtype=np.float64)
        ctx=contexts[m]
        if not row['detector_anchor_reset']:
            inside=inside_footprints(ctx['coords'],matrix,shape)
            reentry=inside & ctx['outside']
            require(np.count_nonzero(reentry)==row['anchor_pixel_footprints_reentered_after_intermediate_clip'],
                    'Known reentry support tally diverged')
            ctx['outside'] |= ~inside
            if reentry.any():
                candidate_seed=np.zeros(shape,dtype=bool)
                recovered=ctx['coords'][reentry].astype(np.int64)
                candidate_seed[recovered[:,1],recovered[:,0]]=True
                reentry_pixels=render_anchor(candidate_seed,matrix,shape)
                newly_present_known=reentry_pixels & new & ~old
        metrics={}
        for key,mask in (('border32',border),('interior32',~border)):
            for name,prediction in (('original',old),('fixed',new)):
                area_scores=scores(prediction&mask,truth&mask)
                metrics.update({f'{name}_{key}_{k}':v for k,v in area_scores.items()})
                pooled[m,'all',key,name].append(area_scores)
                if row['history_clip_possible']:
                    pooled[m,'history_clip_possible',key,name].append(area_scores)
        metrics['new_only_pixels_from_reprojected_prior_anchor_subset']=int(newly_present_known.sum())
        metrics['new_only_reprojected_prior_anchor_TP_px']=int((newly_present_known&truth).sum())
        metrics['new_only_reprojected_prior_anchor_FP_px']=int((newly_present_known&~truth).sum())
        logged.append(dict(method=m,frame_id=i,frame_uid=row['frame_uid'],sim_time_s=row['sim_time_s'],
                           history_clip_possible=row['history_clip_possible'],
                           known_anchor_footprints_reentry=row['anchor_pixel_footprints_reentered_after_intermediate_clip'],
                           original_visible_truth_sha256=label['visible_mask']['sha256'],
                           original_mask_sha256=row['original_mask_sha256'],
                           fixed_mask_sha256=row['fixed_mask_sha256'],**metrics))
    output=root/'results/fixed_transform_boundary_effects.csv'
    writecsv(output,logged)
    source={
        'status':'PASS', 'scope':'offline scoring of fixed rasters and previously observed anchor support',
        'aperture_half_width_px':LOCAL_MARGIN,'comparison_denominator_exposures_same_as_fixed_comparison':len(logged),
        'raw_capture_or_label_generation':False,
        'data_sources':{
            'sealed_prediction_manifest':sha(realized/'fixed_transform_prediction_seal.json'),
            'original_visible_truth_index':sha(truth_receipt),'scored_csv_sha256':sha(output),
        },
        'by_scope':{'/'.join(key):weighted(value) for key,value in pooled.items()},
        'channels':{
            m:{k:sum(r[k] for r in logged if r['method']==m) for k in (
                'new_only_pixels_from_reprojected_prior_anchor_subset',
                'new_only_reprojected_prior_anchor_TP_px','new_only_reprojected_prior_anchor_FP_px')}
            for m in METHODS
        },
        'interpretation':[
            'Edge is the union of 32-pixel strips adjacent to the image boundary at the scored frame.',
            'Reentry requires the projected footprint of an already observed anchor pixel to be fully inside now and outside the valid canvas in any preceding transform since the same anchor. Count new-only raster support backed by these coordinates.',
            'Counts pooled over pixel-occurrences and known exposures; shared V1/V2 frames are not independent.',
            'Reprojected prior-anchor support is not evidence of a previously unseen face.',
        ]
    }
    write(root/'results/fixed_transform_boundary_effects_receipt.json',source)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root',required=True,type=Path)
    parser.add_argument('--parent',type=Path)
    args=parser.parse_args()
    root=args.root.resolve(strict=True)
    main(root,(args.parent or root.parent/PARENT).resolve(strict=True))
