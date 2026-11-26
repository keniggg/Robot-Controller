"""Full CONTACT fixed-transform comparison. Produce rasters before loading supervision."""
import argparse
import base64
from collections import Counter
import csv
import hashlib
from io import BytesIO
import json
from pathlib import Path
import zlib

import cv2
import numpy as np

from mask_propagation import AffineChain, render_anchor
from recover_visual_sources import PARENT, VISION, read, sha, write
from replay_contact_baseline import asset, canonical, reader, require


Q03 = 'SIM-VT-QUALITY-03_20261121T081244Z_ccee2e'
METHODS = ('V1', 'V2')
LOCAL_FIRST = 789
LOCAL_LAST = 815
LOCAL_MARGIN = 32
IOU_MIN = 0.50
TRUTH_INDEX = 'supervision/visible_frames.jsonl'


def mkdirs(root):
    root.joinpath('predictions/fixed').mkdir(parents=True, exist_ok=True)


def archive_file(parent, relative):
    entry = str(relative)
    expected = {}
    for line in (parent/'SHA256SUMS').read_text(encoding='utf-8').splitlines():
        digest, name = line.split('  ', 1)
        expected[name.removeprefix('./') if hasattr(name, 'removeprefix') else name[2:] if name.startswith('./') else name] = digest
    return asset(parent, entry, expected[entry])


def binary_digest(mask):
    if mask is None:
        return None
    stream = BytesIO()
    np.save(stream, mask, allow_pickle=False)
    return hashlib.sha256(stream.getvalue()).hexdigest()


def region(mask):
    if mask is None:
        return 0, None
    yy, xx = np.nonzero(mask)
    if len(xx) == 0:
        return 0, None
    return int(len(xx)), [float(xx.mean()), float(yy.mean())]


def coordinates(mask):
    yy, xx = np.nonzero(mask)
    return np.column_stack((xx, yy)).astype(np.float64)


def inside_footprints(xy, matrix, shape):
    """Evaluate all filled pixel-cell footprints in half-pixel raster coordinates."""
    center = xy @ matrix[:2, :2].T + matrix[:2, 2]
    radius = .5*np.abs(matrix[:2, :2]).sum(axis=1)
    max_pixel_edge = np.array((shape[1]-.5, shape[0]-.5))
    return ((center - radius >= -.5) & (center + radius <= max_pixel_edge)).all(axis=1)


def recursive_warp(mask, affinity):
    affinity = np.asarray(affinity, dtype=np.float64)
    h, w = mask.shape
    return cv2.warpAffine(mask.astype(np.uint8), affinity, (w, h),
                          flags=cv2.INTER_NEAREST, borderMode=cv2.BORDER_CONSTANT,
                          borderValue=0).astype(bool)


def depth_support(trace, shape):
    stage = trace.get('v2_geometry', {})
    require(stage.get('valid') is True, 'Frozen V2 did not accept original geometry')
    packed = stage['frozen_support']
    require(tuple(packed['height_width']) == shape, 'Frozen V2 support shape changed')
    raw = zlib.decompress(base64.b64decode(packed['data'], validate=True))
    support = np.unpackbits(np.frombuffer(raw, dtype=np.uint8), count=shape[0]*shape[1],
                            bitorder='little').reshape(shape).astype(bool)
    require(int(support.sum()) == packed['pixels'], 'Frozen V2 support count mismatch')
    return support


def pack(mask, shape):
    if mask is None:
        return np.zeros((shape[0]*shape[1]+7)//8, dtype=np.uint8)
    return np.packbits(mask.ravel(order='C'), bitorder='little')


def unpack(packed, shape):
    return np.unpackbits(packed, count=shape[0]*shape[1], bitorder='little').reshape(shape).astype(bool)


def read_orig(vision, row, cache):
    identity = row['mask']
    if not identity:
        return None
    path = asset(vision, identity['path'], identity['sha256'], cache)
    mask = np.load(path, allow_pickle=False)
    require(mask.ndim == 2 and mask.dtype == bool and int(mask.sum()) == identity['area_px'],
            'Original archived mask geometry mismatch')
    return mask


def exact_window_check(full_records, q03):
    previous = archive_file(q03, 'results/baseline/flow_trace.jsonl')
    overlaps = 0
    for row in reader(previous):
        same = full_records[row['frame_id'], row['method']]
        ref = row['reference']
        require(same['reference_frame_id'] == ref['previous_reference_frame_id'] and
                same['next_reference_frame_id'] == ref['current_reference_frame_id'] and
                same['detector_anchor_frame_id'] == ref['accepted_anchor_frame_id'],
                'Independent baseline reference mismatch')
        if 'flow' in row:
            a = row['flow']['affine_old_to_new']
            b = same['flow']['transform_matrix']
            require(a == b, 'Independent baseline transform mismatch')
            if a is not None:
                require(all(x.hex()==y.hex() for ar,br in zip(a,b) for x,y in zip(ar,br)),
                        'Independent affine IEEE-754 mismatch')
            overlaps += 1
    return overlaps, sha(previous)


def local_diagnostic(original, traces, base_rows):
    domains = {
        'full_archived_reference': original.copy(),
        'interior_reference_32px': original.copy(),
    }
    interior = domains['interior_reference_32px']
    interior[:LOCAL_MARGIN] = interior[-LOCAL_MARGIN:] = False
    interior[:, :LOCAL_MARGIN] = interior[:, -LOCAL_MARGIN:] = False
    data, rasters = [], {}
    for domain, anchor in domains.items():
        chain = AffineChain()
        chain.reset(LOCAL_FIRST, anchor)
        _, center_initial = region(anchor)
        anchor_xy = coordinates(anchor)
        recursive = anchor.copy()
        history_clip = False
        rasters[domain] = []
        for i in range(LOCAL_FIRST, LOCAL_LAST+1):
            record = base_rows[i,'V1']
            if i == LOCAL_FIRST:
                matrix = np.eye(3)
                affine = None
                painted = anchor
                source = None
            else:
                trace = traces[i,'V1']
                source = trace['reference_frame_id']
                affinity = trace['flow']['transform_matrix']
                require(not trace['new_detector_anchor'] and source == i-1 and affinity is not None,
                        'Local timeline lacks exact consecutive transition')
                affine = np.asarray(affinity)
                painted, matrix = chain.propose(source, i, affine, anchor.shape)
                old_clip = not inside_footprints(coordinates(recursive), affine, anchor.shape).all()
                new_clip = not inside_footprints(anchor_xy, matrix, anchor.shape).all()
                history_clip |= bool(old_clip or new_clip)
                chain.commit(i, matrix)
                recursive = recursive_warp(recursive, affine)
                if domain == 'full_archived_reference':
                    require(binary_digest(recursive) == record['mask']['sha256'],
                            'Local V1 recurrence did not reproduce original bitmap')
            rasters[domain].append((pack(recursive,original.shape), pack(painted,original.shape)))
            tcenter = matrix[:2,:2] @ np.array(center_initial) + matrix[:2,2]
            a_area, a_center = region(recursive)
            b_area, b_center = region(painted)
            previous_id = None if source is None else int(source)
            row = dict(
                frame_id=i, frame_uid=record['frame_uid'], method='V1', domain=domain,
                sim_time_s=record['source_time_s'], transform_from_frame_id=previous_id,
                transform_to_frame_id=i, local_reference_frame_id=LOCAL_FIRST,
                detector_anchor_frame_id=record['last_detector_anchor_frame'],
                history_clip_possible=history_clip,
                recursive_area_px=a_area, cumulative_area_px=b_area,
                changed_pixels=int((recursive ^ painted).sum()),
                recursive_mask_sha256=binary_digest(recursive),
                cumulative_mask_sha256=binary_digest(painted),
                cumulative_matrix=json.dumps(matrix.tolist(), separators=(',',':')),
            )
            for name, measured in [('recursive',a_center),('cumulative',b_center),('theoretical',tcenter)]:
                for axis,k in enumerate('uv'):
                    row[f'{name}_centroid_delta_{k}_px'] = float(measured[axis]-center_initial[axis])
            data.append(row)
    return data, rasters


def writecsv(path, records):
    with path.open('x', encoding='utf-8-sig',newline='') as stream:
        fields = list(records[0])
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(records)


def generate(root, parent, q03):
    cv2.setNumThreads(1)
    out = root/'results/fixed_trace_original'
    receipt = read(out/'causal_replay_receipt.json')
    require(receipt['status']=='PASS' and receipt['counts']['flow_trace_rows']==2026,
            'Full fixed-transform baseline trace not certified')
    for item in receipt['outputs'].values():
        asset(root,item['path'],item['sha256'])
    rows = {(x['frame_id'],x['method']):x for x in reader(out/'causal_replay_rows.jsonl')}
    traces = {(x['frame_id'],x['method']):x for x in reader(out/'flow_trace.jsonl')}
    require(set(rows)==set(traces)=={(i,m) for i in range(1013) for m in METHODS},
            'Incomplete baseline/contact evidence')
    independent_pairs, independent_identity = exact_window_check(traces, q03)
    mkdirs(root)
    vision = (parent/VISION).resolve(strict=True)
    frame_rows = list(reader(archive_file(parent, f'{VISION}/frames.jsonl')))
    detection_rows = list(reader(archive_file(parent, f'{VISION}/detections.jsonl')))
    chains = {m:AffineChain() for m in METHODS}
    contexts = {}
    arrays = {m:[] for m in METHODS}
    records, coverage = [], Counter()
    seen = set()
    local_mask = None
    for i in range(1013):
        observed = frame_rows[i]
        for m in METHODS:
            base, trace = rows[i,m], traces[i,m]
            require(base['frame_uid']==observed['frame_uid']==detection_rows[i]['frame_uid'],
                    'Obs original mask, detector and frame identity are not aligned')
            old = read_orig(vision,base,seen)
            chain = chains[m]
            H = trace.get('flow', {}).get('transform_matrix')
            C = None
            fell_out = reentered = A_removed = B_removed = 0
            clipped_now = previous_v2_active = False
            ctx = contexts.get(m)
            if trace['new_detector_anchor']:
                require(old is not None and trace['detector_anchor_frame_id']==i, 'Detector seed identity')
                require(base['mask']['sha256']==detection_rows[i]['mask']['sha256'],
                        'Original seed raster differs from delivered detector')
                chain.reset(i,old)
                C = np.eye(3)
                B = old
                xy = coordinates(old)
                shape = old.shape
                ctx = dict(mask=old, reference=i, anchor_xy=xy,
                           ever_outside=np.zeros(len(xy),dtype=bool), clip=False,
                           v2_active=False)
                contexts[m] = ctx
            elif old is not None:
                require(ctx is not None and H is not None and
                        trace['reference_frame_id']==ctx['reference']==trace['flow']['transform_from_frame_id'] and
                        trace['flow']['transform_to_frame_id']==trace['next_reference_frame_id']==i and
                        trace['flow']['optical_flow_valid'], 'Disconnected original transform chain')
                require(trace['original_tracker_status']=='tracker_update', 'Original baseline did not update')
                B,C = chain.propose(trace['reference_frame_id'], i, np.asarray(H), old.shape)
                A = recursive_warp(ctx['mask'],H)
                clipped_A = not inside_footprints(coordinates(ctx['mask']), np.asarray(H), old.shape).all()
                in_domain = inside_footprints(ctx['anchor_xy'], C, old.shape)
                fell_out = int((~in_domain).sum())
                reentered = int((in_domain & ctx['ever_outside']).sum())
                ctx['ever_outside'] |= ~in_domain
                clipped_now = bool(clipped_A or fell_out)
                ctx['clip'] |= clipped_now
                if m=='V2':
                    support = depth_support(trace, old.shape)
                    A_removed = int((A & ~support).sum())
                    B_removed = int((B & ~support).sum())
                    A &= support
                    B &= support
                    previous_v2_active = ctx['v2_active']
                    ctx['v2_active'] |= bool(A_removed or B_removed)
                require(np.array_equal(A,old),f'Original recurrence mismatch {i}/{m}')
                chain.commit(i,C)
                ctx['mask'],ctx['reference'] = old,i
                coverage[f'validated_unchanged_original_recurrence_{m}'] += 1
            else:
                # Preserve real original losses. A latent prediction is not
                # manufactured on a disconnected or invalid transform edge.
                chain.clear()
                contexts.pop(m,None)
                B,ctx = None,None
            if i==LOCAL_FIRST and m=='V1':
                local_mask=old.copy()
            old_area,old_center = region(old)
            new_area,new_center = region(B)
            mask_present = new_area>0
            if not mask_present:
                B=None
            arrays[m].append(pack(B,shape))
            v2_active=ctx['v2_active'] if ctx else None
            history=ctx['clip'] if ctx else None
            if C is None:
                scope='TRANSFORM_UNAVAILABLE_OR_ORIGINAL_CHAIN_FAILED'
            elif m=='V2' and v2_active:
                scope='V2_FIXED_H_WITH_ARCHIVED_SUPPORT_AND_POSTPROCESS_HISTORY_COUPLING'
            elif history:
                scope='FIXED_H_HISTORY_CLIP_POSSIBLE'
            else:
                scope='FIXED_H_NO_HISTORY_CLIP_OR_ACTIVE_V2_REMOVALS'
            coverage[f'{m}_scope_{scope}'] += 1
            records.append(dict(
                sequence='CONTACT', branch='nominal', method=m, frame_id=i, frame_uid=base['frame_uid'],
                sim_time_s=base['source_time_s'], delivery_sim_s=base['delivery_time_s'],
                source_step=base['source_step'], delivery_step=base['delivery_step'],
                transform_from_frame_id=trace.get('flow',{}).get('transform_from_frame_id'),
                transform_to_frame_id=trace.get('flow',{}).get('transform_to_frame_id'),
                reference_frame_id=trace['reference_frame_id'],
                next_reference_frame_id=trace['next_reference_frame_id'],
                detector_anchor_frame_id=trace['detector_anchor_frame_id'],
                detector_anchor_exposure_s=trace['detector_anchor_exposure_s'],
                detector_anchor_delivery_s=trace['detector_anchor_delivery_s'],
                detector_anchor_source_step=trace['detector_anchor_source_step'],
                detector_anchor_delivery_step=trace['detector_anchor_delivery_step'],
                detector_anchor_reset=trace['new_detector_anchor'],
                transform_valid=bool(C is not None and H is not None),
                transform_type=trace.get('flow',{}).get('transform_type'),
                transform_dtype=trace.get('flow',{}).get('transform_dtype'),
                transform_matrix=H, cumulative_matrix=C.tolist() if C is not None else None,
                cumulative_dtype='float64' if C is not None else None,
                original_tracker_status=trace['original_tracker_status'],
                original_mask_available=old_area>0, fixed_mask_available=mask_present,
                original_mask_path=f'{VISION}/{base["mask"]["path"]}' if base['mask'] else None,
                original_mask_sha256=base['mask']['sha256'] if base['mask'] else None,
                fixed_mask_sha256=binary_digest(B), fixed_mask_branch_key=m, fixed_mask_branch_index=i,
                original_area_px=old_area, fixed_area_px=new_area, fixed_area_delta_px=new_area-old_area,
                original_centroid_u_px=old_center[0] if old_center else None,
                original_centroid_v_px=old_center[1] if old_center else None,
                fixed_centroid_u_px=new_center[0] if new_center else None,
                fixed_centroid_v_px=new_center[1] if new_center else None,
                fixed_centroid_delta_u_px=new_center[0]-old_center[0] if new_center and old_center else None,
                fixed_centroid_delta_v_px=new_center[1]-old_center[1] if new_center and old_center else None,
                mask_xor_px=int((old^B).sum()) if old is not None and B is not None else old_area+new_area,
                current_clip_possible=clipped_now, history_clip_possible=history,
                anchor_pixel_footprints_outside_current_raster=fell_out,
                anchor_pixel_footprints_reentered_after_intermediate_clip=reentered,
                v2_original_stage_removed_px=A_removed, v2_fixed_stage_removed_px=B_removed,
                v2_previous_filter_history_coupled=previous_v2_active if m=='V2' else None,
                v2_filter_history_coupled=v2_active if m=='V2' else None,
                method_scope=scope,
                raw_rgb_path=f'{VISION}/{observed["rgb_path"]}',
                raw_rgb_sha256=base['raw_rgb_sha256'],
                raw_depth_path=f'{VISION}/{observed["depth_path"]}',
                raw_depth_sha256=base['raw_depth_sha256'],
                raw_support_sha256=base['raw_support_sha256'],
            ))
    local, local_rasters = local_diagnostic(local_mask,traces,rows)
    local_csv = root/'results/fixed_transform_local_790_815.csv'
    writecsv(local_csv,local)
    index = root/'predictions/fixed/fixed_transform_unscored.jsonl'
    with index.open('xb') as stream:
        for row in records:
            stream.write(canonical(row))
    packed = root/'predictions/fixed/fixed_transform_masks.npz'
    np.savez_compressed(packed,height_width=np.asarray(shape), **{m:np.stack(arrays[m]) for m in METHODS})
    local_packed = root/'predictions/fixed/fixed_transform_local_masks.npz'
    np.savez_compressed(local_packed,height_width=np.asarray(shape),
        **{key:np.array(rasters) for key,rasters in local_rasters.items()})
    summary = {
        'status':'OBSERVATION_ONLY_FIXED_PROPAGATIONS_SEALED',
        'source_versions':{'original_contact':parent.name,'independent_quality03':q03.name},
        'records':len(records),'observed_exposures':len(frame_rows),'same_output_recurrence_reconstructed':True,
        'runtime':{'opencv':cv2.__version__,'numpy':np.__version__},
        'exact_affines_same_in_overlapping_quality03_audit_windows':independent_pairs,
        'quality03_window_flow_sha256':independent_identity,
        'original_trace_receipt_sha256':sha(out/'causal_replay_receipt.json'),
        'counts':dict(coverage),
        'scoring_labels_loaded':False,'new_yolo_calls':0,'new_renders':0,'new_physical_steps':0,
        'notes':[
            'All transforms reconstructed with original reference masks and accepted observation sequence. Neither variant influences estimation or performs quality gates.',
            'Mask transfer uses frozen OpenCV INTER_NEAREST, forward source-to-destination transform, BORDER_CONSTANT zero; homogeneous float64 composition is H_reference_to_current times C_anchor_to_reference.',
            'V2 uses the original dense projected support and the original current valid-depth raster prior to intersecting the proposal. Changing the latent anchor support can change pruning history. Rows with any V2 removal since the detector anchor are flagged as mixed.',
            'Historical clipping is a conservative flag from transformed half-pixel support footprints of both original recurrence support and the float-anchor trajectory. Reentered anchor footprints are a projection diagnostic, not new observed target pixels.',
            'Local f789→815 comparison sets a diagnostic start at the previously archived track raster, independent of detector reseed. Margin 32 pixels is a fixed analysis aperture. No actual state is reinitialized at f789.',
        ],
        'outputs':{p.relative_to(root).as_posix():sha(p) for p in (index,packed,local_csv,local_packed)}
    }
    write(root/'predictions/fixed/fixed_transform_prediction_seal.json',summary)
    print(json.dumps(summary,indent=2,ensure_ascii=False))


def scores(mask, truth):
    if mask is None:
        return dict(iou=None, tp_px=None, fp_px=None, fn_px=None, precision=None, recall=None)
    tp, fp, fn = (int(x.sum()) for x in (mask & truth,mask & ~truth,~mask & truth))
    return dict(iou=tp/(tp+fp+fn) if tp+fp+fn else None,tp_px=tp,fp_px=fp,fn_px=fn,
                precision=tp/(tp+fp) if tp+fp else None,recall=tp/(tp+fn) if tp+fn else None)


def state(value):
    return 'missing' if value is None else 'good' if value>=IOU_MIN else 'bad'


def stats(data):
    comparison = [d for d in data if d['original_iou'] is not None and d['fixed_iou'] is not None]
    deltas = [d['fixed_iou']-d['original_iou'] for d in comparison]
    found = Counter(f'{state(d["original_iou"])}_to_{state(d["fixed_iou"])}' for d in data)
    return dict(
        exposure_count=len(data), both_candidates=len(comparison), transitions=dict(found),
        count_strict_iou_gain=sum(x>0 for x in deltas),count_strict_iou_loss=sum(x<0 for x in deltas),
        count_equal_iou=sum(x==0 for x in deltas),
        mean_iou_delta=float(np.mean(deltas)) if deltas else None,
        median_iou_delta=float(np.median(deltas)) if deltas else None,
        old_iou_range=[min(d['original_iou'] for d in comparison),max(d['original_iou'] for d in comparison)] if comparison else None,
        fixed_iou_range=[min(d['fixed_iou'] for d in comparison),max(d['fixed_iou'] for d in comparison)] if comparison else None,
    )


def evaluate(root,parent):
    out = root/'predictions/fixed'
    receipt=read(out/'fixed_transform_prediction_seal.json')
    require(receipt['status']=='OBSERVATION_ONLY_FIXED_PROPAGATIONS_SEALED' and not receipt['scoring_labels_loaded'],
            'Fixed candidate rasters do not have a supervision-free seal')
    for relative, digest in receipt['outputs'].items():
        asset(root,relative,digest)
    visible_index = archive_file(parent, TRUTH_INDEX)
    labels = list(reader(visible_index))
    require(len(labels)==1013, 'Invalid supervision length')
    index = list(reader(out/'fixed_transform_unscored.jsonl'))
    score = []
    vision = (parent/VISION).resolve(strict=True)
    originals, truths = set(), set()
    with np.load(out/'fixed_transform_masks.npz',allow_pickle=False) as bundle:
        shape=tuple(bundle['height_width'])
        masks={m:bundle[m] for m in METHODS}
    for row in index:
        i,m=row['frame_id'],row['method']
        label=labels[i]
        require(label['frame_id']==i and label['frame_uid']==row['frame_uid'] and label['valid'],
                'Supervision identity differs from observed frame')
        ref=label['visible_mask']
        truth=np.load(asset(parent,ref['path'],ref['sha256'],truths),allow_pickle=False)
        require(truth.shape==shape and truth.dtype==bool and int(truth.sum())==label['visible_area_px'],
                'Original visible raster shape, type, or area mismatch')
        prediction=unpack(masks[m][i],shape) if row['fixed_mask_available'] else None
        require(binary_digest(prediction)==row['fixed_mask_sha256'], 'Fixed candidate raster changed after seal')
        prior=None
        if row['original_mask_available']:
            original_relative=Path(row['original_mask_path']).relative_to(VISION).as_posix()
            prior=np.load(asset(vision,original_relative,row['original_mask_sha256'],originals),allow_pickle=False)
        identity=dict(visible_truth_path=ref['path'],visible_truth_sha256=ref['sha256'],
                      visible_area_px=label['visible_area_px'],contact_at_exposure=label['recorded_robot_target_contact'],
                      full_projection_ratio=label['fov_coverage_ratio'])
        row.update(identity)
        for prefix,mask in [('original',prior),('fixed',prediction)]:
            row.update({f'{prefix}_{key}':value for key,value in scores(mask,truth).items()})
        row['iou_delta']=(row['fixed_iou']-row['original_iou']
                          if row['fixed_iou'] is not None and row['original_iou'] is not None else None)
        row['transition']=f'{state(row["original_iou"])}_to_{state(row["fixed_iou"])}'
        for key in ('transform_matrix','cumulative_matrix'):
            if row[key] is not None:
                row[key]=json.dumps(row[key],separators=(',',':'))
        score.append(row)
    summary={}
    for m in METHODS:
        subset=[r for r in score if r['method']==m]
        summary[m]={'all':stats(subset),
                    'no_history_clip_and_no_active_v2_removals':stats([r for r in subset if r['method_scope']==
                            'FIXED_H_NO_HISTORY_CLIP_OR_ACTIVE_V2_REMOVALS']),
                    'history_clip_possible':stats([r for r in subset if r['history_clip_possible'] is True]),
                    'v2_filter_history_coupled':stats([r for r in subset if r['v2_filter_history_coupled'] is True]),
                    'contact_1000_1012':stats([r for r in subset if 1000<=r['frame_id']<=1012]),
                    'early_341_344':stats([r for r in subset if 341<=r['frame_id']<=344]),
                    'anchor_345':stats([r for r in subset if r['frame_id']==345]),
                    'late_803_1012':stats([r for r in subset if 803<=r['frame_id']<=1012]),
                    'possible_reentry_footprints_at_exposure':sum(
                        r['anchor_pixel_footprints_reentered_after_intermediate_clip']>0 for r in subset)}
    signed_csv=root/'results/fixed_transform_comparison.csv'
    writecsv(signed_csv,score)
    with (root/'results/fixed_transform_local_790_815.csv').open(encoding='utf-8-sig', newline='') as stream:
        local_rows=list(csv.DictReader(stream))
    local={}
    for domain in ('full_archived_reference','interior_reference_32px'):
        local[domain]=next(r for r in local_rows if r['frame_id']==str(LOCAL_LAST) and r['domain']==domain)
    require(local['interior_reference_32px']['history_clip_possible']=='False',
            'Local interior aperture was not clipping-free under exact control')
    summary_data=dict(status='FIXED_TRANSFORM_EVALUATED',source_version=parent.name,
        metric_scope='paired fixed-original-transform masks; original valid trajectories; no gating comparison or new live tracking',
        valid_visible_masks=len(labels),
        sealed_candidate_receipt_sha256=sha(out/'fixed_transform_prediction_seal.json'),
        input_visible_index_sha256=sha(visible_index), output_csv_sha256=sha(signed_csv),
        frozen_iou_min=IOU_MIN, methods=summary, local_final_at_815=local)
    write(root/'results/fixed_transform_receipt.json', summary_data)
    print(json.dumps(summary_data,indent=2,ensure_ascii=False))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('stage',choices=('generate','score'))
    parser.add_argument('--root',required=True,type=Path)
    parser.add_argument('--parent',type=Path)
    parser.add_argument('--quality03',type=Path)
    args=parser.parse_args()
    root=args.root.resolve(strict=True)
    parent=(args.parent or root.parent/PARENT).resolve(strict=True)
    quality03=(args.quality03 or root.parent/Q03).resolve(strict=True)
    if args.stage=='generate':
        generate(root,parent,quality03)
    else:
        evaluate(root,parent)
