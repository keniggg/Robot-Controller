"""Repeat exactly five frozen bare-frame diagnostics in the original isolated process."""
import argparse
from collections import Counter
from contextlib import contextmanager
import csv
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import sys


def require(x,msg):
    if not x:
        raise RuntimeError(msg)


def sha(p):
    h=hashlib.sha256()
    with Path(p).open('rb') as f:
        for block in iter(lambda:f.read(1024*1024),b''):
            h.update(block)
    return h.hexdigest()


def load(path):
    return json.loads(path.read_bytes())


def write(p,obj):
    with p.open('x',encoding='utf-8') as stream:
        stream.write(json.dumps(obj,ensure_ascii=False,indent=2,allow_nan=False)+'\n')


def adapter_load(path):
    spec=importlib.util.spec_from_file_location('frozen_anchor_pilot02_adapter',str(path))
    obj=importlib.util.module_from_spec(spec)
    sys.modules[spec.name]=obj
    spec.loader.exec_module(obj)
    return obj


@contextmanager
def preprocessing_readback(events):
    from ultralytics.data.augment import LetterBox
    from ultralytics.engine.predictor import BasePredictor

    original_preprocess=BasePredictor.preprocess
    original_letterbox=LetterBox.get_params

    def letters(self,labels):
        p=original_letterbox(self,labels)
        events['letterbox'].append(dict(original_hw=list(p['orig_shape']),requested_hw=list(p['new_shape']),
            ratio_wh=[float(v) for v in p['ratio']],resized_wh=[int(v) for v in p['new_unpad']],
            padding_ltrb_px=[int(p[k]) for k in ('left','top','right','bottom')],
            pad_value=int(self.padding_value),auto_minimum_rect=bool(self.auto),center=bool(self.center),
            interpolation=int(self.interpolation),stride=int(self.stride)))
        return p

    def prep(self,im):
        out=original_preprocess(self,im)
        inp=im[0] if isinstance(im,(list,tuple)) and len(im)==1 else None
        events['preprocess'].append(dict(
            api='BasePredictor.preprocess',decoded_layout='BGR HWC' if inp is not None else None,
            decode_shape=list(inp.shape) if inp is not None else None,
            decode_u8_hash=hashlib.sha256(inp.tobytes()).hexdigest() if inp is not None else None,
            decode_dtype=str(inp.dtype) if inp is not None else None,
            actual_tensor_bchw=list(out.shape),tensor_channel_order='RGB' if inp is not None else None,
            tensor_dtype=str(out.dtype),device=str(out.device),tensor_min=float(out.min().item()),
            tensor_max=float(out.max().item()),
            tensor_bytes_sha256=hashlib.sha256(out.detach().cpu().contiguous().numpy().tobytes()).hexdigest()))
        return out

    BasePredictor.preprocess=prep
    LetterBox.get_params=letters
    try:
        yield
    finally:
        BasePredictor.preprocess=original_preprocess
        LetterBox.get_params=original_letterbox


def main(a):
    version=a.release.resolve()
    man=load(a.manifest)
    cfg_ref=man['frozen_runtime']['configuration_sha256']
    require(sha(a.config)==cfg_ref,'P1_CONFIGURATION_HASH_MISMATCH')
    require(len(man['comparisons'])==man['exact_frame_count']==5 and man['freeze_before_inference'],
            'P1_FIXED_CONTRAST_COUNT')
    require([f['contrast_id'] for f in man['comparisons']]==['view_a_01_000000','view_contact_01_000095',
                                                             'pilot02_000000','pilot02_000012','pilot02_000024'],
            'P1_FIXED_CONTRAST_IDENTITIES')
    v=adapter_load(a.adapter)
    cfg=v.prepare_vision_runtime(a.config)
    out=Path(os.environ['SIMULATION_VALIDATION_OUTPUT']).resolve()
    v.use_local_caches(out)
    consumer=v.InferenceConsumer(cfg,version)
    frames=[]
    new_mask_dir=out/'prediction_masks'
    new_mask_dir.mkdir()
    for contrast in man['comparisons']:
        name=contrast['contrast_id']
        assets=contrast['assets']
        opened={}
        roles=['rgb','depth','depth_support']
        for label in roles:
            src=assets[label]
            p=(version/src['packaged_path']).resolve(strict=True)
            require(version in p.parents and sha(p)==src['sha256'],'P1_BARE_ASSET_HASH_MISMATCH:'+label)
            opened[label]=p
        depth=consumer.np.load(opened['depth'],allow_pickle=False)
        support=consumer.np.load(opened['depth_support'],allow_pickle=False)
        bgr=consumer.cv2.imread(str(opened['rgb']),consumer.cv2.IMREAD_COLOR)
        require(bgr is not None and bgr.dtype==consumer.np.uint8 and bgr.shape==(*depth.shape,3)
                and depth.shape==support.shape and support.dtype==consumer.np.bool_,
                'P1_RAW_RGBD_SHAPE_TYPE_MISMATCH')
        decoded=dict(channel_order='BGR',layout='HWC',shape=list(bgr.shape),dtype=str(bgr.dtype),
                     min=[int(x) for x in bgr.min(axis=(0,1))],max=[int(x) for x in bgr.max(axis=(0,1))],
                     decoded_bytes_sha256=hashlib.sha256(bgr.tobytes()).hexdigest(),
                     decoder='same OpenCV IMREAD_COLOR as FrozenDetector.predict')
        events=dict(letterbox=[],preprocess=[])
        with preprocessing_readback(events):
            det,mask=consumer.infer(opened['rgb'],depth,support,contrast['rgbd_intrinsics'],True)
        if det['status']!='inference_error':
            require(len(events['preprocess'])==1 and len(events['letterbox'])==1 and
                    events['preprocess'][0]['decode_u8_hash']==decoded['decoded_bytes_sha256'],
                    'P1_DECODED_RASTER_DIFFERS_FROM_ACTUAL_PREPROCESS')
        require(det['input_sha256']==assets['rgb']['sha256'],'P1_PREDICTOR_INPUT_NOT_EXACT_BARE_FILE')
        roi=None
        historical_mask_exact=None
        confidence_delta=None
        bbox_matches=None
        if mask is not None:
            dest=new_mask_dir/(name+'.npy')
            with dest.open('xb') as stream:
                consumer.np.save(stream,mask,allow_pickle=False)
            roi=dict(file=dest.relative_to(out).as_posix(),sha256=sha(dest),mask_pixels=int(mask.sum()))
        if contrast['kind']=='hist_positive':
            matched=assets['prior_prediction_mask']
            orig=(version/matched['packaged_path']).resolve(strict=True)
            require(sha(orig)==matched['sha256'],'P1_ARCHIVED_MASK_CHANGED')
            old=consumer.np.load(orig,allow_pickle=False).astype(bool)
            historical_mask_exact=mask is not None and bool(consumer.np.array_equal(mask,old))
            if det['detector'] is not None:
                confidence_delta=det['detector']['confidence']-contrast['historical_confidence']
                bbox_matches=det['detector']['bbox']==contrast['historical_bbox_xywh']
            agrees=(det['status']=='qualified_anchor' and historical_mask_exact
                    and bbox_matches and confidence_delta is not None and abs(confidence_delta)<1e-6
                    and det['prediction_depth']['valid_depth_ratio']==contrast['historical_depth_ratio'])
        else:
            agrees=det['status']=='no_detection' and det['mask'] is None if 'mask' in det else det['status']=='no_detection' and mask is None
        row=dict(contrast_id=name,kind=contrast['kind'],source_version=contrast['source_version'],
                 run_id=contrast['run_id'],source_group_id=contrast['source_group_id'],frame_id=contrast['frame_id'],
                 source_step=contrast['source_step'],sim_time_s=contrast['sim_time_s'],
                 bare_rgb_sha256=assets['rgb']['sha256'],depth_sha256=assets['depth']['sha256'],
                 depth_support_sha256=assets['depth_support']['sha256'],
                 decoded_bare_rgb=decoded,current_preprocess_readback=events,
                 historical_tensor_measurement=None,historical_status=contrast['historical_status'],
                 historical_confidence=contrast['historical_confidence'],current_detector=det,
                 current_prediction_mask=roi,current_status=det['status'],
                 historical_mask_exact=historical_mask_exact,confidence_delta=confidence_delta,
                 bbox_matches=bbox_matches,agrees_with_historical=bool(agrees))
        frames.append(row)
        # Persist every attempt independently, including errors and mismatches.
        write(out/(name+'.json'),row)
    positives=[r for r in frames if r['kind']=='hist_positive']
    negatives=[r for r in frames if r['kind']=='pilot02_negative']
    if any(r['current_status']=='inference_error' for r in frames):
        status='P1_INFERENCE_ERROR'
    elif not all(r['agrees_with_historical'] for r in positives):
        status='P1_HISTORICAL_POSITIVE_NOT_REPRODUCED'
    elif not all(r['agrees_with_historical'] for r in negatives):
        status='P1_NEGATIVE_COMPARISON_DIFFERS'
    else:
        status='P1_CONTRASTS_PASS'
    fields=('contrast_id','kind','source_version','run_id','source_group_id','frame_id','source_step','sim_time_s',
            'bare_rgb_sha256','depth_sha256','historical_status','historical_confidence','current_status','current_confidence',
            'current_bbox_xywh','current_mask_pixels','prediction_depth_ratio','historical_mask_exact',
            'confidence_delta','bbox_matches','agrees_with_historical')
    with (out/'contrast_table.csv').open('x',encoding='utf-8',newline='') as stream:
        w=csv.DictWriter(stream,fields)
        w.writeheader()
        for row in frames:
            d=row['current_detector']
            v={k:row[k] for k in fields if k in row}
            v.update(current_confidence=d['detector']['confidence'] if d['detector'] else None,
                     current_bbox_xywh=d['detector']['bbox'] if d['detector'] else None,
                     current_mask_pixels=row['current_prediction_mask']['mask_pixels'] if row['current_prediction_mask'] else 0,
                     prediction_depth_ratio=d['prediction_depth']['valid_depth_ratio'] if d['prediction_depth'] else None)
            w.writerow(v)
    result=dict(status=status,formal_scope='sealed archival detector contrasts only',
                cases=len(frames),inference_calls=len(frames),
                model_and_wrapper_identity_match=True,
                positive_matches=sum(x['agrees_with_historical'] for x in positives),
                negative_matches=sum(x['agrees_with_historical'] for x in negatives),
                current_status_counts=dict(Counter(x['current_status'] for x in frames)),
                all_inputs_are_original_bare_rgb=True, comparison_manifest_sha256=sha(a.manifest),
                new_integrations=0,renders=0,formal_run_exposures=0,independent_source_groups_added=0,
                no_gt_used_for_prediction=True,next_candidate_screen_authorized_by_p1=status=='P1_CONTRASTS_PASS',
                reported_preprocess='observed from this exact forward, exception chain preserved; no reconstructed historical tensor',
                detector_rerun_provenance=consumer.detector.provenance)
    write(out/'p1_result.json',result)
    print(json.dumps(result,ensure_ascii=False),flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for k in ('release','config','adapter','manifest'):
        p.add_argument('--'+k,type=Path,required=True)
    main(p.parse_args())
