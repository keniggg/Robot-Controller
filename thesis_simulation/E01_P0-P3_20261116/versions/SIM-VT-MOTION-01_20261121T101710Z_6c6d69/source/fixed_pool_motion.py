"""Fixed pre-fit pool A0/A1 comparison. Generation stays separate from supervision."""
import argparse
import csv
from collections import Counter
from functools import lru_cache
import importlib.util
import json
import math
from pathlib import Path
import sys

import cv2
import numpy as np

from mask_propagation import cumulative_transform, render_anchor
from regression_inputs import CONTACT, SealedParents, csv_rows, digest, json_obj, jsonl, require
from replay_contact_baseline import canonical


MASKPROP = 'SIM-VT-MASK-PROP-01_20261121T092955Z_b150a4'
BASELINE = 'predictions/motion_baseline/CONTACT__nominal'
BASELINE_PARENT = 'predictions/causal/CONTACT__nominal'
WORK = 'predictions/motion_fixed_pool'
HOOK = 'source_snapshot/motion_variant/tracker_motion_hook.py'
FIT_CFG = 'source_snapshot/frozen_visual/tracking_frozen.json'
PROTOCOL = 'configs/fixed_pool_motion_protocol.json'
SCORE_FIELDS = ('iou', 'fp', 'fn', 'tp', 'precision', 'recall', 'area')
FROZEN_SEED = 'ransac_seed'
DEFAULT_WINDOWS = {'pre_failure': [940, 963], 'residual_failure': [964, 1012], 'contact': [1000, 1012]}


def save(path, data):
    with path.open('x', encoding='utf-8') as stream:
        json.dump(data, stream, indent=2, ensure_ascii=False, allow_nan=False)
        stream.write('\n')


def open_hook(path):
    name = 'fixed_motion_frozen_pool_dispatch'
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


def verify_asset(parent_root, ref):
    path = parent_root / ref['path']
    require(path.is_file() and parent_root in path.resolve().parents and path.resolve()==path,
            'Noncanonical sensor asset path')
    require(digest(path)==ref['sha256'], 'Archive bytes changed '+ref['path'])
    return path


def np_load(path):
    return np.load(path, allow_pickle=False)


def shape_span(points):
    return np.ptp(points, axis=0).tolist() if len(points) else None


def hull_area(points):
    return float(cv2.contourArea(cv2.convexHull(points))) if len(points)>=3 else (0.0 if len(points) else None)


def distribution(a,b):
    return {'span_src':shape_span(a),'span_dst':shape_span(b),'px_hull_src':hull_area(a),'px_hull_dst':hull_area(b)}


def affine_stats(matrix):
    if matrix is None:
        return {'linear_part':None,'determinant':None,'scale':None,'shear':None,'translation_xy':None}
    a=np.asarray(matrix, dtype=np.float64)
    linear=a[:2,:2]
    det=float(np.linalg.det(linear))
    v,w=linear[:,0],linear[:,1]
    norm=float(np.linalg.norm(v)*np.linalg.norm(w))
    return {'linear_part':linear.tolist(), 'determinant':det,'scale':math.sqrt(det) if det>0 else None,
            'shear':float(v@w)/norm if norm else None,'translation_xy':a[:2,2].tolist()}


def baseline_binding(root):
    newdir=root/BASELINE
    path=newdir/'motion_matches.jsonl'
    receipt_path=newdir/'causal_replay_receipt.json'
    rec=json_obj(receipt_path)
    require(rec['status']=='PASS' and rec['motion_matches_sha256']==digest(path) and
            rec.get('supervision_loaded') is False, 'Instrumented baseline not sealed')
    return path, rec


def freeze(root):
    """Seal only author-selected scope and source, before fixed predictions or scores."""
    parent=SealedParents(root.parent)
    cfg=json_obj(root/FIT_CFG)
    script_paths=(PROTOCOL, HOOK, FIT_CFG, 'source/motion_context_veto.py','source/mask_propagation.py',
                  'source/fixed_pool_motion.py','source/motion_reference.py')
    files={path:digest(root/path) for path in script_paths if path!=PROTOCOL}
    save(root/PROTOCOL, {
        'status':'FROZEN_BEFORE_FIXED_GENERATION_AND_SUPERVISION',
        'paired_arms':'A0 unchanged prefit pool; A1 any explicitly context endpoint removed',
        'shared_stage':'same frozen TrackerSuite._fit_pool, similar partial affine + existing support, warp and postfit V2 checks',
        'seed':cfg[FROZEN_SEED], 'paired_seed_rule':'Reset OpenCV to original configured seed immediately before either fit.',
        'reset_and_failure':'admitted anchors use identical parent candidate; no alternate estimator; current arm never installs a reference for the next exposure',
        'scope':'full CONTACT 1013 recorded exposures, both V1 and V2, original reference and original anchor-to-reference C',
        'windows':DEFAULT_WINDOWS,'reference_mode':'only after predictions locked, independent same-body point visibility eligibility defined in motion_reference.py',
        'fit_source_bound':files,
        'archived_parent_rows':parent.ref(MASKPROP,BASELINE_PARENT+'/causal_rows.jsonl'),
        'archived_sensor_roster':parent.ref(MASKPROP,'configs/candidate_inputs/CONTACT__nominal.json'),
        'no_mujoco_steps':True,'no_render':True,'no_yolo':True
    })


def check_freeze(root,frozen):
    require(frozen['status']=='FROZEN_BEFORE_FIXED_GENERATION_AND_SUPERVISION','Missing fixed protocol')
    for relative,expected in frozen['fit_source_bound'].items():
        require(digest(root/relative)==expected,'Frozen fixed protocol input changed '+relative)


def make_tracker(hook,cfg):
    class FixedArm(hook.TrackerSuite):
        def _capture_motion_fit(self, affine, inliers, residual, hit):
            self.raw_fit={'affine':affine.tolist() if affine is not None else None,
                          'opencv_inliers':inliers.reshape(-1).tolist() if inliers is not None else None,
                          'fit_hit':hit.astype(bool).tolist() if hit is not None else None,
                          'residual':residual.tolist() if residual is not None else None}

        def _rasterize(self, previous, current, affine):
            self.candidate_transform=cumulative_transform(affine,self.reference_transform)
            return render_anchor(self.anchor_mask,self.candidate_transform,current.gray.shape)

        def _observe_affine(self, affine):
            # The ordinary MASK-PROP hook observes the validated matrix before rasterization.
            # _capture_motion_fit already records raw estimates (including rejected fits).
            return None

        def evaluate(self,previous,current,anchor_mask,reference_transform,old_xy,new_xy,method):
            self.anchor_mask=anchor_mask
            self.reference_transform=reference_transform
            self.raw_fit=None
            self.candidate_transform=None
            diagnostics={}
            mask=None
            error=None
            cv2.setRNGSeed(self.cfg[FROZEN_SEED])
            try:
                if len(old_xy)<self.cfg['min_inliers']:
                    raise hook.Reject('too_few_forward_backward_consistent_features')
                warp,old_hit,new_hit=self._fit_pool(previous,current,old_xy,new_xy,diagnostics)
                mask=warp if method=='V1' else self._geometry(previous,current,warp,old_hit,new_hit,diagnostics)
            except (hook.Reject,cv2.error) as cause:
                error=str(cause) if isinstance(cause,hook.Reject) else 'opencv_failure'
            return dict(failure=error,raw_fit=self.raw_fit,cumulative=self.candidate_transform.tolist()
                        if self.candidate_transform is not None else None,diagnostics=diagnostics),mask

    return FixedArm(cfg)


def generate(root):
    from motion_context_veto import veto_votes

    frozen=json_obj(root/PROTOCOL)
    check_freeze(root,frozen)
    path, base_receipt=baseline_binding(root)
    outputs=root/WORK
    outputs.mkdir(parents=True)
    masksdir=outputs/'masks'
    masksdir.mkdir()
    previous_parent=root.parent/MASKPROP
    roster=json_obj(verify_asset(root.parent,frozen['archived_sensor_roster']))['frames']
    parent_rows={(r['method'],r['frame_id']):r for r in jsonl(verify_asset(root.parent,frozen['archived_parent_rows']))}
    require(len(parent_rows)==2026 and len(roster)==1013, 'Incomplete archived row set')
    roster={row['frame_id']:row for row in roster}
    cfg=json_obj(root/FIT_CFG)
    require(frozen['seed']==cfg[FROZEN_SEED],'RNG setting drift')
    hook=open_hook(root/HOOK)
    tracker=make_tracker(hook,cfg)

    @lru_cache(maxsize=6)
    def sensor(id_):
        record=roster[id_]
        depth=np_load(verify_asset(root.parent,record['depth']))
        support=np_load(verify_asset(root.parent,record['support']))
        shape=depth.shape
        valid=(support & np.isfinite(depth) & (depth>=cfg['depth_metric_min_m'])
               & (depth<=cfg['depth_metric_max_m']))
        # Fitting begins after LK. Its raster only reads shape; V2 reads the original aligned depth.
        gray_shape=np.empty(shape,dtype=np.uint8)
        return hook.Frame(id_,record['source_step'],record['source_time_s'],record['delivery_step'],
                          record['delivery_time_s'],gray_shape,depth,support,valid,
                          hook._intrinsics(record,shape),hook._pose(record,cfg['pose_orthogonality_tolerance']))

    @lru_cache(maxsize=7)
    def evidence(method,id_):
        ref=parent_rows[(method,id_)]['candidate_mask']
        return np_load(verify_asset(previous_parent,ref)) if ref else None

    @lru_cache(maxsize=4)
    def anchor(id_):
        return np_load(verify_asset(root.parent,roster[id_]['accepted_anchor']))

    log=outputs/'fixed_pool_predictions.jsonl'
    n=Counter()
    with log.open('xb') as stream:
        for observed in jsonl(path):
            fid=observed['frame_id']
            method=observed['method']
            old=parent_rows[method,fid]
            require(old['frame_uid']==observed['frame_uid'] and observed['candidate_mask_source_sha256']==
                    (old['candidate_mask'] or {}).get('sha256'),'Instrumented baseline references wrong candidate')
            pool=observed['matches']
            src=np.asarray([p['old_xy'] for p in pool],dtype=np.float32).reshape(-1,2)
            dst=np.asarray([p['new_xy'] for p in pool],dtype=np.float32).reshape(-1,2)
            kept=(veto_votes([p['old_vote'] for p in pool],[p['new_vote'] for p in pool])
                  if pool else np.empty(0,dtype=bool))
            require(kept.shape==(len(pool),), 'Veto helper changed shape')
            require(all(kept[i]==('context' not in (p['old_vote'],p['new_vote']))
                        for i,p in enumerate(pool)), 'Veto helper changed policy')
            old_mask=old['candidate_mask']
            matrix=old['transform']['C_anchor_to_current']
            stage='paired_fixed_pool' if pool else ('anchor_passthrough' if old['detector_valid'] else 'no_prefit_pool')
            record=dict(sequence='CONTACT',branch='nominal',method=method,frame_id=fid,frame_uid=old['frame_uid'],
                        source_time_s=old['source_time_s'],source_step=old['source_step'],delivery_step=old['delivery_step'],
                        reference_frame_id=observed['reference_frame_id'],detector_anchor_frame_id=observed['detector_anchor_frame_id'],
                        appearance_reference_frame_id=observed['appearance_reference_frame_id'],
                        appearance_reference_status=observed['appearance_reference_status'],
                        stage=stage,pool_count=len(pool),kept=kept.tolist(),
                        original_reference_sha256=None,
                        a0_dist=distribution(src,dst),a1_dist=distribution(src[kept],dst[kept]),
                        a0_mask=old_mask,a1_mask=old_mask,a0=None,a1=None)
            if stage=='paired_fixed_pool':
                ref=observed['reference_frame_id']
                last_anchor=observed['detector_anchor_frame_id']
                require(ref is not None and ref<fid and last_anchor is not None and last_anchor<=ref,
                        'Illegal actual reference chain')
                refrow=parent_rows[method,ref]
                C=np.asarray(refrow['transform']['C_anchor_to_current'], dtype=np.float64)
                require(C.shape==(3,3),'Fixed pair lacks recorded anchor-to-reference transform')
                original=hook.State(sensor(ref),evidence(method,ref))
                record['original_reference_sha256']=refrow['candidate_mask']['sha256']
                current=sensor(fid)
                source_mask=anchor(last_anchor)
                result_a0,mask_a0=tracker.evaluate(original,current,source_mask,C,src,dst,method)
                result_a1,mask_a1=tracker.evaluate(original,current,source_mask,C,src[kept],dst[kept],method)
                # A0 uses freshly fitted motion, not the sealed parent matrix. Rollback if exact identity differs.
                require(result_a0['failure']==old.get('visual_reject_reason') and
                        (mask_a0 is None and old_mask is None or mask_a0 is not None and
                         np.array_equal(mask_a0,evidence(method,fid))),
                        'Fixed A0 diverged from original accepted candidate '+str((method,fid)))
                require(result_a0['raw_fit']['affine']==old['transform']['H_reference_to_current'],
                        'Shared A0 fitter A0 differed at '+str((method,fid)))
                require(result_a0['cumulative']==matrix,'Fixed A0 cumulative transform changed')
                path_mask=masksdir/f'{method}_{fid:06d}.npy'
                a1mask=None
                if mask_a1 is not None:
                    if np.array_equal(mask_a1,mask_a0):
                        a1mask={**old_mask,'base':'MASKPROP_PARENT'}
                    else:
                        with path_mask.open('xb') as output:
                            np.save(output,mask_a1,allow_pickle=False)
                        a1mask=dict(path=path_mask.relative_to(root).as_posix(),sha256=digest(path_mask),
                                    area_px=int(mask_a1.sum()),base='MOTION_VERSION')
                record.update(a0=result_a0,a1=result_a1,a1_mask=a1mask,a0_cumulative=matrix,
                              a1_cumulative=result_a1['cumulative'])
                n['a0_exact_fits']+=1
                n['points']+=len(pool)
                n['vetoed']+=int((~kept).sum())
                n['filter_changed_pool_pairs']+=int(not kept.all())
                n['a1_failed']+=int(result_a1['failure'] is not None)
                n['a1_fit_attempted']+=int(result_a1['raw_fit'] is not None)
            else:
                record.update(a0_cumulative=matrix,a1_cumulative=matrix)
                n[stage]+=1
            if record['a0_mask']:
                record['a0_mask']={**record['a0_mask'],'base':'MASKPROP_PARENT'}
            if record['a1_mask'] and 'base' not in record['a1_mask']:
                record['a1_mask']={**record['a1_mask'],'base':'MASKPROP_PARENT'}
            record['a0_single_stats']=affine_stats((record['a0'] or {}).get('raw_fit',{}).get('affine'))
            record['a1_single_stats']=affine_stats(((record['a1'] or {}).get('raw_fit') or {}).get('affine'))
            record['a0_cumulative_stats']=affine_stats(record['a0_cumulative'])
            record['a1_cumulative_stats']=affine_stats(record['a1_cumulative'])
            n['rows']+=1
            stream.write(canonical(record))
    require(n['rows']==2026,'Incomplete fixed pair outputs')
    receipt=dict(status='PASS',scope='fixed original prefit pool',supervision_loaded=False,
                 baseline_match_log_sha256=digest(path),fixed_prediction_log_sha256=digest(log),
                 fixed_protocol_sha256=digest(root/PROTOCOL),counts=dict(n),fit_seed=cfg[FROZEN_SEED],
                 online_runtime=False,new_yolo_calls=0,new_mj_steps=0,new_renders=0)
    save(outputs/'fixed_prediction_seal.json',receipt)
    print(json.dumps(receipt,ensure_ascii=False))


def values(pred,truth):
    if pred is None:
        return dict.fromkeys(SCORE_FIELDS)
    tp=int((pred & truth).sum())
    fp=int((pred & ~truth).sum())
    fn=int((~pred & truth).sum())
    area=int(pred.sum())
    total=tp+fp+fn
    return dict(iou=tp/total if total else None,fp=fp,fn=fn,tp=tp,
                precision=tp/(tp+fp) if tp+fp else None,recall=tp/(tp+fn) if tp+fn else None,area=area)


def csvout(path, records):
    with path.open('x',encoding='utf-8-sig',newline='') as stream:
        fields=list(records[0])
        w=csv.DictWriter(stream,fieldnames=fields)
        w.writeheader()
        w.writerows(records)


def summarize_gt_point(mask,points):
    rounded=np.rint(points).astype(int)
    if not len(points):
        return np.empty(0,dtype=bool)
    u,v=rounded.T
    require(((u>=0)&(u<mask.shape[1])&(v>=0)&(v<mask.shape[0])).all(),'Archived prefit point outside image')
    return mask[v,u]


def classify_kept(old_vote,new_vote):
    if 'context' in (old_vote,new_vote):
        return 'context_at_both' if old_vote==new_vote else 'context_at_reference' if old_vote=='context' else 'context_at_current'
    return 'target_both' if old_vote==new_vote=='target' else 'at_least_one_unknown'


def fit_hit(raw,id_):
    fit=raw.get('raw_fit')
    if not fit or fit['fit_hit'] is None or id_ is None:
        return None
    return fit['fit_hit'][id_]


def paired_score(root):
    from motion_reference import MotionTruth

    fixed=root/WORK
    seal=json_obj(fixed/'fixed_prediction_seal.json')
    pred=fixed/'fixed_pool_predictions.jsonl'
    f=digest(pred)
    require(seal['status']=='PASS' and seal['supervision_loaded'] is False and
            seal['fixed_prediction_log_sha256']==f, 'Unsealed fixed pool prediction')
    parent=SealedParents(root.parent)
    frozen=json_obj(root/PROTOCOL)
    check_freeze(root,frozen)
    obs_path,_=baseline_binding(root)
    require(digest(obs_path)==seal['baseline_match_log_sha256'],'Baseline prefit predictions modified after pairing')
    roster=json_obj(verify_asset(root.parent,frozen['archived_sensor_roster']))['frames']
    dyn=MotionTruth(root,parent,roster)
    base_score={(r['method'],int(r['frame_id'])):r for r in csv_rows(parent.path(MASKPROP,'results/causal_replay_per_frame.csv'))
                if r['sequence']=='CONTACT'}
    windows=frozen['windows']
    diagnostics=[]
    scores=[]
    motion_rows=[]
    anchor_coverage=[]
    totals={}
    point_rows_path=root/'results/context_veto_by_match.csv'
    point_fields=['sequence','branch','method','frame_id','frame_uid','reference_frame_id','detector_anchor_frame_id',
                  'appearance_reference_frame_id','match_id','old_x','old_y','new_x','new_y','fb_error_px','old_vote','new_vote',
                  'kept','veto_reason','a0_inlier','a1_inlier','original_prefit_valid','old_visible_target',
                  'new_visible_target','has_aligned_depth','depth_geometry_compatible','geometry_reprojection_error_px',
                  'geometry_depth_error_m','a0_fit_residual_px','a1_fit_residual_px','point_reference_status',
                  'point_reference_face','point_reference_u','point_reference_v','lk_same_point_error_px']
    with point_rows_path.open('x',encoding='utf-8-sig',newline='') as sink:
        point_out=csv.DictWriter(sink,fieldnames=point_fields)
        point_out.writeheader()
        for r,raw in zip(jsonl(pred),jsonl(obs_path)):
            fi,me=r['frame_id'],r['method']
            require((fi,me,r['frame_uid'])==(raw['frame_id'],raw['method'],raw['frame_uid']),'Paired roster drift')
            truth=dyn.truth(fi)
            arms={}
            for tag in ['a0','a1']:
                ref=r[tag+'_mask']
                pred_mask=np_load(verify_asset(root.parent/MASKPROP if ref['base']=='MASKPROP_PARENT' else root,ref)) if ref else None
                arms[tag]=pred_mask
            computed={tag:values(arms[tag],truth) for tag in arms}
            require(abs(computed['a0']['iou']-float(base_score[me,fi]['new_iou']))<1e-12,
                    'Fixed A0 score fails archived 964/49 reconciliation')
            a=(r['a0'] or {})
            b=(r['a1'] or {})
            scope_flags={w:limits[0]<=fi<=limits[1] for w,limits in windows.items()}
            origin_keys=('sequence','branch','method','frame_id','frame_uid','reference_frame_id',
                         'detector_anchor_frame_id','appearance_reference_frame_id','appearance_reference_status',
                         'source_time_s','source_step','delivery_step','stage')
            score={k:r[k] for k in origin_keys}
            score.update(n_pool=r['pool_count'],n_retained=sum(r['kept']),n_vetoed=r['pool_count']-sum(r['kept']),
                         a0_failure=a.get('failure'),a1_failure=b.get('failure'),
                         a0_inliers=a.get('diagnostics',{}).get('features_inlier_count'),
                         a1_inliers=b.get('diagnostics',{}).get('features_inlier_count'),
                         **scope_flags)
            for tag in ('a0','a1'):
                score.update({f'{tag}_{k}':v for k,v in computed[tag].items()})
                for k,v in r[tag+'_dist'].items():
                    score[f'{tag}_{k}']=json.dumps(v,separators=(',',':')) if isinstance(v,list) else v
                for stage in ('single','cumulative'):
                    for k,v in r[f'{tag}_{stage}_stats'].items():
                        score[f'{tag}_{stage}_{k}']=json.dumps(v,separators=(',',':')) if isinstance(v,list) else v
                record=r[tag] or {}
                fit=record.get('raw_fit') or {}
                score[f'{tag}_affine_json']=json.dumps(fit.get('affine'),separators=(',',':'))
                score[f'{tag}_cumulative_json']=json.dumps(r[tag+'_cumulative'],separators=(',',':'))
                score[f'{tag}_candidate_path']=(r[tag+'_mask'] or {}).get('path')
                score[f'{tag}_candidate_sha256']=(r[tag+'_mask'] or {}).get('sha256')
                score[f'{tag}_postdepth_retained_fraction']=record.get('diagnostics',{}).get('geometric_mask_retained_fraction')
                score[f'{tag}_flow_fit_median_px']=record.get('diagnostics',{}).get('ransac_error_median_px')
            counts=Counter()
            ref=r['reference_frame_id']
            pool=raw['matches']
            if pool:
                old_xy=np.asarray([p['old_xy'] for p in pool],dtype=np.float64)
                new_xy=np.asarray([p['new_xy'] for p in pool],dtype=np.float64)
                old_inside=summarize_gt_point(dyn.truth(ref),old_xy)
                new_inside=summarize_gt_point(truth,new_xy)
                ref_result=dyn.reference(ref,fi,old_xy)
                valid=np.asarray([s=='REFERENCE_VISIBLE_SAME_RIGID_FACE' for s in ref_result['status']])
                common=valid.copy()
                motion=np.full(len(pool),np.nan)
                if valid.any():
                    motion[valid]=np.linalg.norm(new_xy[valid]-ref_result['xy'][valid],axis=1)
                for tag in ('a0','a1'):
                    fit=(r[tag] or {}).get('raw_fit')
                    if not fit or fit['affine'] is None or (r[tag] or {}).get('failure'):
                        common[:]=False
                error={}
                for tag in ('a0','a1'):
                    if common.any():
                        fit=np.asarray(r[tag]['raw_fit']['affine'])
                        error[tag]=np.linalg.norm(old_xy[common]@fit[:,:2].T+fit[:,2]-ref_result['xy'][common],axis=1)
                    else:
                        error[tag]=np.empty(0)
                motion_rows.append(dict(sequence='CONTACT',branch='nominal',method=me,frame_id=fi,
                    reference_frame_id=ref,frame_uid=r['frame_uid'],n_pool=len(pool),n_reference_eligible=int(valid.sum()),
                    n_common_model_points=int(common.sum()),
                    independent_motion_error='evaluated_on_common_visible_rigid_points' if common.any() else 'unavailable',
                    a0_mean_px=float(error['a0'].mean()) if common.any() else None,
                    a1_mean_px=float(error['a1'].mean()) if common.any() else None,
                    a0_median_px=float(np.median(error['a0'])) if common.any() else None,
                    a1_median_px=float(np.median(error['a1'])) if common.any() else None,
                    raw_LK_median_px=float(np.median(motion[valid])) if valid.any() else None,
                    point_reference_status_histogram=json.dumps(dict(Counter(ref_result['status'])),ensure_ascii=False,sort_keys=True),
                    **scope_flags))
                selected_index=0
                for i, (p,keep) in enumerate(zip(pool,r['kept'])):
                    old_vote,new_vote=p['old_vote'],p['new_vote']
                    raw_fit0=a.get('raw_fit') or {}
                    raw_fit1=b.get('raw_fit') or {}
                    residual0=raw_fit0.get('residual')
                    residual1=raw_fit1.get('residual')
                    item={k:r[k] for k in ('sequence','branch','method','frame_id','frame_uid','reference_frame_id',
                                           'detector_anchor_frame_id','appearance_reference_frame_id')}
                    code=classify_kept(old_vote,new_vote)
                    re=ref_result['status'][i]
                    coords=ref_result['xy'][i]
                    point_out.writerow({**item,'match_id':p['match_id'],'old_x':p['old_xy'][0],'old_y':p['old_xy'][1],
                       'new_x':p['new_xy'][0],'new_y':p['new_xy'][1],'fb_error_px':p['fb_error_px'],
                       'old_vote':old_vote,'new_vote':new_vote,'kept':keep,'veto_reason':code,
                       'a0_inlier':fit_hit(a,i),'a1_inlier':fit_hit(b,selected_index) if keep else None,
                       'original_prefit_valid':True,'old_visible_target':bool(old_inside[i]),
                       'new_visible_target':bool(new_inside[i]),'has_aligned_depth':p['has_aligned_depth'],
                       'depth_geometry_compatible':p['depth_geometry_compatible'],
                       'geometry_reprojection_error_px':p['geometry_reprojection_error_px'],
                       'geometry_depth_error_m':p['geometry_depth_error_m'],
                       'a0_fit_residual_px':residual0[i] if residual0 is not None else None,
                       'a1_fit_residual_px':residual1[selected_index] if keep and residual1 is not None else None,
                       'point_reference_status':re,'point_reference_face':ref_result['face'][i],
                       'point_reference_u':coords[0] if valid[i] else None,
                       'point_reference_v':coords[1] if valid[i] else None,
                       'lk_same_point_error_px':float(motion[i]) if valid[i] else None})
                    counts['retained_points' if keep else 'vetoed_points']+=1
                    counts['retained_both_truth_inside' if keep else 'vetoed_both_truth_inside']+=int(old_inside[i] and new_inside[i])
                    counts['retained_any_truth_outside' if keep else 'vetoed_any_truth_outside']+=int(not(old_inside[i] and new_inside[i]))
                    counts['retained_unknown_pairs']+=int(keep and 'unknown' in (old_vote,new_vote))
                    counts['retained_both_target_votes']+=int(keep and old_vote==new_vote=='target')
                    counts['prefit_any_truth_outside']+=int(not(old_inside[i] and new_inside[i]))
                    original_inlier=fit_hit(a,i) is True
                    counts['a0_fitted_any_truth_outside']+=int(original_inlier and not(old_inside[i] and new_inside[i]))
                    counts['a0_inlier_context_pairs']+=int(original_inlier and not keep)
                    counts['prefit_old_context']+=int(old_vote=='context')
                    counts['prefit_new_context']+=int(new_vote=='context')
                    counts['prefit_old_unknown']+=int(old_vote=='unknown')
                    counts['prefit_new_unknown']+=int(new_vote=='unknown')
                    counts['prefit_old_target']+=int(old_vote=='target')
                    counts['prefit_new_target']+=int(new_vote=='target')
                    selected_index+=int(keep)
            keys_counts=('retained_points','vetoed_points','retained_both_truth_inside','vetoed_both_truth_inside',
                         'retained_any_truth_outside','vetoed_any_truth_outside','retained_unknown_pairs',
                         'retained_both_target_votes','prefit_any_truth_outside','a0_fitted_any_truth_outside',
                         'a0_inlier_context_pairs','prefit_old_context','prefit_new_context','prefit_old_unknown',
                         'prefit_new_unknown','prefit_old_target','prefit_new_target')
            score.update({k:counts[k] for k in keys_counts})
            scores.append(score)
            diagnostics.append({k:v for k,v in score.items() if k in origin_keys+keys_counts or
                                k.startswith(('n_','a0_span','a1_span','a0_px_hull','a1_px_hull','a0_single','a1_single',
                                              'a0_cumulative','a1_cumulative','a0_inliers','a1_inliers','a0_failure','a1_failure'))})
            if any(scope_flags.values()):
                aid=r['detector_anchor_frame_id']
                base=arms['a0']
                if aid is not None and base is not None:
                    anchor_dyn=dyn.anchor_coverage(fi,aid,truth,base)
                    anchor_coverage.append({**{k:score[k] for k in origin_keys}, **anchor_dyn, **scope_flags})
            for w,active in scope_flags.items():
                if active:
                    ag=totals.setdefault((me,w),Counter())
                    for k in counts:
                        ag[k]+=counts[k]
                    ag['fixed_pairs']+=bool(pool)
                    ag['frame_ct']+=1
                    ag['a1_failures']+=(b.get('failure') is not None)
                    ag['a1_mask_absent']+=arms['a1'] is None
                    ag['a1_iou_gains']+=computed['a1']['iou'] is not None and computed['a1']['iou']>computed['a0']['iou']
                    ag['a1_iou_losses']+=computed['a1']['iou'] is not None and computed['a1']['iou']<computed['a0']['iou']
                    ag['a1_good']+=computed['a1']['iou'] is not None and computed['a1']['iou']>=0.50
    require(len(scores)==2026,'Fixed scored row roster incomplete')
    require(all(len(x)==len(scores[0]) for x in scores),'Score shape drift')
    output_names=['fixed_pool_motion_comparison.csv','match_pool_audit.csv','motion_reference_error.csv',
                  'anchor_coverage_audit.csv','context_veto_by_match.csv']
    for name,rows in zip(output_names, [scores, diagnostics, motion_rows, anchor_coverage]):
        csvout(root/'results'/name,rows)
    slots={f'{method}:{scope}':dict(value) for (method,scope),value in totals.items()}
    receipt=dict(status='PASS',scope='fixed original prefit pools and separated scoring verification',
        per_scope=slots,result_sha256={n:digest(root/'results'/n) for n in output_names},
        fixed_prediction_sha256=f,independent_reference_blocker=dyn.geometry_error,
        supervised_source_hashes=dyn.source_hashes,novel_physical_data=False,
        independent_reference='verified rigid-body material point reprojection on visible common same-face depth support',
        rows=len(scores), new_mj_steps=0,new_renders=0,new_yolo_calls=0)
    save(root/'results/fixed_pool_motion_receipt.json',receipt)
    print(json.dumps(receipt,ensure_ascii=False))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('stage',choices=('freeze','generate','score'))
    parser.add_argument('--root',required=True,type=Path)
    args=parser.parse_args()
    {'freeze':freeze,'generate':generate,'score':paired_score}[args.stage](args.root.resolve(strict=True))
