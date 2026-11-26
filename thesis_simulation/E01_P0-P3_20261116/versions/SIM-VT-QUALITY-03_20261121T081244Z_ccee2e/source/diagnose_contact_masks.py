"""Offline pixel and temporal audit of the sealed CONTACT-COOBS archive."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
from collections import Counter, defaultdict

import cv2
import numpy as np


PARENT = 'SIM-VT-CONTACT-COOBS-01_20261121T065251Z_efc508'
TRIAL = 'raw/contact_attempt_001/vision'
FOCUSED = (0, 275, 279, 333, 340, 341, 344, 345, 346, 620, 621, 790, 800, 802, 803, 814,
           850, 999, 1000, 1005, 1012)
IOU_LIMIT = .50


def digest(path):
    h = hashlib.sha256()
    with path.open('rb') as handle:
        for block in iter(lambda: handle.read(1048576), b''):
            h.update(block)
    return h.hexdigest()


def rows(path):
    with path.open(encoding='utf-8') as f:
        return [json.loads(line) for line in f]


def ref(root, path, expected=None):
    leaf = (root/path).resolve(strict=True)
    if root not in leaf.parents:
        raise ValueError(f'Input outside declared archive: {path}')
    found = digest(leaf)
    if expected is not None and expected != found:
        raise ValueError(f'Input hash mismatch: {path}')
    return leaf, found


def load_mask(root, entry):
    path, _ = ref(root, entry['path'], entry['sha256'])
    array = np.load(path, allow_pickle=False)
    if array.ndim != 2 or array.dtype != bool:
        raise ValueError(f'Expected recorded binary raster: {path}')
    return array


def emit_csv(path, data):
    if not data:
        raise ValueError('Cannot publish empty diagnostic table')
    with path.open('x', encoding='utf-8-sig', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=list(data[0]))
        writer.writeheader()
        writer.writerows(data)


def save(path, data):
    with path.open('x', encoding='utf-8') as f:
        json.dump(data, f, ensure_ascii=False, indent=2, allow_nan=False)
        f.write('\n')


def frac(a, b):
    return float(a/b) if b else None


def features(mask):
    if mask is None or not mask.any():
        return None, None
    v, u = np.nonzero(mask)
    return (float(u.mean()), float(v.mean())), (int(u.min()), int(v.min()), int(u.max()), int(v.max()))


def measures(pred, truth):
    if pred is None:
        return {k:None for k in ('tp_px','fp_px','fn_px','mask_iou','precision','recall','pred_px',
                'area_ratio','pred_center_uv','pred_bbox_xyxy','centroid_delta_uv','fp_bbox_xyxy','fn_bbox_xyxy',
                'fp_centroid_uv','fn_centroid_uv')}, None, None
    if pred.shape != truth.shape:
        raise ValueError('Archived masks differ in shape')
    false_pos, false_neg = pred & ~truth, ~pred & truth
    tp = int((pred & truth).sum())
    fp, fn, n_pred, n_truth = map(lambda x: int(x.sum()), (false_pos,false_neg,pred,truth))
    a,b = features(pred), features(truth)
    c,d = features(false_pos), features(false_neg)
    delta = tuple(x-y for x,y in zip(a[0], b[0])) if a[0] and b[0] else None
    return dict(tp_px=tp,fp_px=fp,fn_px=fn,mask_iou=frac(tp,tp+fp+fn) if n_pred else None,
                precision=frac(tp,tp+fp),recall=frac(tp,tp+fn) if n_pred else None,pred_px=n_pred,
                area_ratio=frac(n_pred,n_truth) if n_pred else None,pred_center_uv=a[0],pred_bbox_xyxy=a[1],
                centroid_delta_uv=delta,fp_bbox_xyxy=c[1],fn_bbox_xyxy=d[1],
                fp_centroid_uv=c[0],fn_centroid_uv=d[0]),false_pos,false_neg


def runs(pairs):
    sections=[]
    for frame, status in pairs:
        if not status:
            continue
        if sections and frame==sections[-1][-1]+1:
            sections[-1].append(frame)
        else:
            sections.append([frame])
    return sections


def rgb_code(vision, frame):
    path, _ = ref(vision,frame['rgb_path'],frame['rgb_sha256'])
    a = cv2.imread(str(path), cv2.IMREAD_COLOR)
    if a is None:
        raise ValueError(f'RGB decode failed: {path}')
    c = a.astype(np.int32)//32
    return c[...,0]+8*c[...,1]+64*c[...,2]


def appearance_probe(vision, frame, anchor, detector_mask, pred, truth):
    # Diagnostic probe only. Fixed coarse BGR code and one fixed ring. Profile
    # built strictly from the accepted detector anchor and its RGB image.
    prior = rgb_code(vision,anchor)
    now = rgb_code(vision,frame)
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE,(25,25))
    ring = cv2.dilate(detector_mask.astype('uint8'),kernel).astype(bool) & ~detector_mask
    if not ring.any():
        return {}
    on = np.bincount(prior[detector_mask],minlength=512)
    off = np.bincount(prior[ring],minlength=512)
    palette_seen = on[now]>0
    enriched = on[now]*int(ring.sum())>off[now]*int(detector_mask.sum())
    subsets = {'TP':pred&truth,'FP':pred&~truth,'predicted':pred}
    return dict(anchor_ring_radius_px=12, bin_width_uint8=32, use='illustrative offline evidence; no Q2 threshold selection',
                positive_anchor_palette_fraction={k:frac(int((palette_seen&m).sum()),int(m.sum())) for k,m in subsets.items()},
                positive_vs_ring_enriched_fraction={k:frac(int((enriched&m).sum()),int(m.sum())) for k,m in subsets.items()})


def evaluate(root,parent):
    vision=(parent/TRIAL).resolve(strict=True)
    out=root/'results/diagnosis'
    out.mkdir(parents=True,exist_ok=True)
    cv2.setNumThreads(1)
    frames=rows(vision/'frames.jsonl')
    predictions=rows(vision/'tracking_q1.jsonl')
    detections=rows(vision/'detections.jsonl')
    visible=rows(parent/'supervision/visible_frames.jsonl')
    archived={}
    with (parent/'results/coobs/exposure_evaluation.csv').open(encoding='utf-8-sig',newline='') as f:
        for claim in csv.DictReader(f):
            archived[int(claim['frame_id']),claim['method']]=claim
    pindex={(r['frame_id'],r['method']):r for r in predictions}
    if not (len(frames)==len(detections)==len(visible)==1013 and len(pindex)==len(archived)==2026):
        raise ValueError('Incomplete source ledger')
    ledger=[]
    packed=defaultdict(lambda:{'fp':[],'fn':[]})
    highlights=[]
    previous={}
    for i,(f,d,t) in enumerate(zip(frames,detections,visible)):
        if (f['frame_id']!=i or d['frame_id']!=i or t['frame_id']!=i or
                f['frame_uid']!=d['frame_uid'] or f['frame_uid']!=t['frame_uid'] or
                f['capture_state_sha256']!=t['snapshot_sha256'] or t['valid'] is not True):
            raise ValueError(f'Incompatible archive exposure identity at {i}')
        g=load_mask(parent,t['visible_mask'])
        if int(g.sum())!=t['visible_area_px']:
            raise ValueError(f'Visible area receipt mismatch {i}')
        g_center,g_box=features(g)
        old=f if i==0 else frames[i-1]
        for m in ('V1','V2'):
            p=pindex[i,m]
            if p['frame_uid']!=f['frame_uid']:
                raise ValueError('Wrong method row identity')
            mask=load_mask(vision,p['mask']) if p['mask'] else None
            q,fp,fn=measures(mask,g)
            archive_iou=archived[i,m]['mask_iou']
            if q['mask_iou']!=(float(archive_iou) if archive_iou else None):
                raise ValueError(f'Archived IoU does not match pixel recomputation at {(i,m)}')
            for cause, raster in (('fp',fp),('fn',fn)):
                binary=raster if raster is not None else np.zeros_like(g)
                packed[m][cause].append(np.packbits(binary.ravel(order='C'),bitorder='little'))
            earlier=previous.get(m)
            previous[m]=p['mask']
            a=p['last_detector_anchor_frame']
            metrics=p['diagnostics']
            feat=p['features']
            path=p['mask']['path'] if p['mask'] else None
            def sha(entry):
                return entry['sha256'] if entry else None
            record=dict(frame_id=i,method=m,trial_id=f['run_id'],exposure_uid=f['frame_uid'],
                source_step=f['source_step'],sim_time_s=f['source_time_s'],delivered_sim_time_s=f['delivery_time_s'],
                phase=f['phase'],active_contact=t['recorded_robot_target_contact'],
                parent_source_group=t['source_group_id'],rgb_path=str(Path(TRIAL)/f['rgb_path']),
                rgb_sha256=f['rgb_sha256'],depth_path=str(Path(TRIAL)/f['depth_path']),depth_sha256=f['depth_sha256'],
                prev_rgb_hash_changed=(f['rgb_sha256']!=old['rgb_sha256']) if i else None,
                prev_depth_hash_changed=(f['depth_sha256']!=old['depth_sha256']) if i else None,
                pred_path=str(Path(TRIAL)/path) if path is not None else None,pred_sha256=sha(p['mask']),
                visible_truth_path=t['visible_mask']['path'],visible_truth_sha256=t['visible_mask']['sha256'],
                visible_px=int(g.sum()),visible_center_uv=g_center,visible_bbox_xyxy=g_box,
                full_projection_ratio=t['fov_coverage_ratio'],fov_ratio_status=t['fov_method'],
                fov_truncated=t['fov_truncated'],**q,
                q0_state=p['q0_state'],q1_state=p['q1_state'],q1_reason=p['q1_reason'],q_age_state=p['q_age_state'],
                q1_active_reveal_edges=feat['reveal_active_edges'],q1_cur_border_margin_px=feat['border_margins_px'],
                q1_history_touch=feat['historical_edge_touch'],q1_outside_support_px=feat['outside_support_pixels'],
                prediction_origin=p['evidence_kind'],tracker_status=p['visual_quality_status'],
                tracker_valid=p['tracker_valid'],last_detector_anchor=a,last_detector_anchor_age_s=p['last_detector_anchor_age_s'],
                visual_observation_age_s=p['visual_observation_age_s'],previous_track_frame_id=metrics.get('previous_track_frame_id'),
                refreshed_current_evidence=(p['evidence_frame_id']==i and p['is_new_observation']),
                repeated_pred_raster_vs_previous_frame=bool(i and earlier and p['mask'] and sha(earlier)==sha(p['mask'])),
                anchor_delivery_accepted=f['accepted_detector_anchor'],detector_status=f['detection_status'],
                detected_features=metrics.get('features_detected'),inliers=metrics.get('features_inlier_count'),
                inlier_fraction=metrics.get('features_inlier_fraction'),
                inlier_span_xy=metrics.get('supported_feature_spread_xy'),
                fb_median_px=metrics.get('forward_backward_error_median_px'),
                reprojection_median_px=metrics.get('ransac_error_median_px'),
                affine_scale=metrics.get('affine_scale'),
                dense_geometry_retained_fraction=metrics.get('geometric_mask_retained_fraction'),
                valid_metric_depth_fraction_of_mask=metrics.get('predicted_depth_coverage_of_mask'),
                passes_iou=(q['mask_iou']>=IOU_LIMIT) if q['mask_iou'] is not None else None)
            ledger.append(record)
            if i in FOCUSED and m=='V1':
                if a is None or not detections[a]['accepted_detector_anchor']:
                    raise ValueError('Diagnostic anchor not an accepted delivered detector mask')
                anchor=frames[a]
                if anchor['delivery_step'] > f['delivery_step']:
                    raise ValueError('Future anchor in offline appearance diagnostic')
                anchor_mask=load_mask(vision,detections[a]['mask'])
                highlights.append({**record,'probe':appearance_probe(vision,f,anchor,anchor_mask,mask,g)})
    for m,cases in packed.items():
        np.savez_compressed(out/f'error_rasters_{m}.npz',
            fp_packed=np.stack(cases['fp']),fn_packed=np.stack(cases['fn']),shape=np.array(g.shape),
            frame_ids=np.arange(len(frames),dtype=np.int32),
            pred_available=np.array([r['pred_sha256'] is not None for r in ledger if r['method']==m]))
    emit_csv(out/'pixel_quality_full.csv',ledger)
    save(out/'observed_appearance_probe.json',highlights)
    score={}
    for m in ('V1','V2'):
        s=[r for r in ledger if r['method']==m]
        bad=runs((r['frame_id'],r['passes_iou'] is False) for r in s)
        repeated=runs((r['frame_id'],r['repeated_pred_raster_vs_previous_frame']) for r in s)
        score[m]={
            'candidate_quality_counts':dict(Counter('good' if r['passes_iou'] is True else 'bad' if
                                    r['passes_iou'] is False else 'unavailable' for r in s)),
            'bad_intervals_inclusive':[(a[0],a[-1]) for a in bad],
            'bad_while_full_projection_inside':sum(r['passes_iou'] is False and r['fov_truncated'] is False for r in s),
            'bad_while_projection_truncated':sum(r['passes_iou'] is False and r['fov_truncated'] is True for r in s),
            'same_pred_raster_different_rgb':sum(bool(r['repeated_pred_raster_vs_previous_frame'] and
                                                     r['prev_rgb_hash_changed']) for r in s),
            'same_pred_raster_different_depth':sum(bool(r['repeated_pred_raster_vs_previous_frame'] and
                                                       r['prev_depth_hash_changed']) for r in s),
            'longest_constant_mask_runs':[(a[0]-1,a[-1]) for a in sorted(repeated,key=len,reverse=True)[:5]],
            'contact_exposures':sum(r['active_contact'] is True for r in s),
            'contact_iou_range':[min(r['mask_iou'] for r in s if r['active_contact'] is True),
                                 max(r['mask_iou'] for r in s if r['active_contact'] is True)],
            'q1_counts':dict(Counter(r['q1_state'] for r in s)),
            'fallback_count':sum(r['tracker_status']=='rejected' for r in s),
            'null_full_projection_ratio_count':sum(r['full_projection_ratio'] is None for r in s),
        }
    refs=[str(Path(TRIAL)/leaf) for leaf in ('frames.jsonl','detections.jsonl','tracking_q1.jsonl')]
    refs+=['supervision/visible_frames.jsonl','results/coobs/exposure_evaluation.csv']
    save(out/'pixel_quality_receipt.json',dict(status='SEALED_CANDIDATE_SUPERVISION_AUDIT_PASS',
        total_rows=len(ledger),physical_exposures=len(frames),pixel_evaluation_threshold=IOU_LIMIT,
        absent_prediction_iou_null=True, bit_planes=dict(format='np.packbits',bitorder='little',
        coordinates='flatten C shape (height,width), per frame. Zero rows with no mask are distinguished by pred_available'),
        source_parent=parent.name,sources={name:digest(parent/name) for name in refs},by_method=score,
        n_new_yolo_calls=0,n_new_renders=0,n_new_mj_steps=0))


if __name__=='__main__':
    ps=argparse.ArgumentParser(description=__doc__)
    ps.add_argument('--root',type=Path,required=True)
    ps.add_argument('--parent',type=Path)
    ns=ps.parse_args()
    root=ns.root.resolve(strict=True)
    evaluate(root,(ns.parent or root.parent/PARENT).resolve(strict=True))
