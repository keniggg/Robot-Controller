"""Read-only post-seal geometry, depth, appearance and decoded-box comparisons."""
import csv
import hashlib
import json
from pathlib import Path

import cv2
import numpy as np
def rank(x):
    """Return average ranks for each distinct value, including all ties."""
    _, inv, sizes = np.unique(np.asarray(x),return_inverse=True,return_counts=True)
    return (np.cumsum(sizes) - (sizes-1)/2)[inv]


D = Path(__file__).resolve().parents[1]
P = D.parent / 'SIM-VT-M3-REAPPEAR-01_20261122T055733Z_d27877'
V = P / 'raw/contact_attempt_001/vision'
R = D / 'results/visibility'

def sha(path):
    h = hashlib.sha256()
    with path.open('rb') as f:
        for block in iter(lambda:f.read(1048576),b''):
            h.update(block)
    return h.hexdigest()

def read_jsonl(p):
    with p.open(encoding='utf-8') as f:
        return {r['frame_id']:r for r in map(json.loads,f)}

def read_csv(p):
    with p.open(encoding='utf-8-sig', newline='') as f:
        return list(csv.DictReader(f))

def write_csv(p,rows):
    with p.open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)

def checked(p, expected):
    assert sha(p)==expected,p
    return p

def gt_box(mask):
    y,x = np.where(mask)
    return np.array([x.min(),y.min(),x.max()+1,y.max()+1],float) if len(x) else None

def box_iou(box, other):
    low=np.maximum(box[:,:2],other[:2])
    high=np.minimum(box[:,2:],other[2:])
    overlap=np.prod(np.maximum(high-low,0),axis=1)
    union=np.prod(np.maximum(box[:,2:]-box[:,:2],0),axis=1)+np.prod(other[2:]-other[:2])-overlap
    return np.divide(overlap,union,out=np.zeros_like(overlap),where=union>0)

def feature_summary(rgb,lab,mask,prefix):
    out={}
    for k,im,names in [('rgb',rgb,'rgb'),('lab',lab,'Lab')]:
        vals=im[mask]
        for tag,stats in [('mean',vals.mean(axis=0)),('sd',vals.std(axis=0))]:
            for n,v in zip(names,stats):out[f'{prefix}_{k}_{n}_{tag}']=float(v)
    return out

def main():
    seal=D/'audit/detector_prediction_seal.json'
    assert seal.is_file()
    conf=json.loads((D/'configs/fixed_exposures.json').read_text())
    ids=conf['positive_reference_ids']+conf['negative_reference_ids']
    assert len(ids)==len(set(ids))==24
    f=read_jsonl(V/'frames.jsonl')
    v=read_jsonl(P/'supervision/visible_frames.jsonl')
    archive=read_jsonl(V/'detections.jsonl')
    history=sorted(k for k,r in archive.items() if r['accepted_detector_anchor'])
    stage={int(r['frame_id']):r for r in read_csv(D/'detector_stage_audit.csv')}
    candidates={i:[] for i in ids}
    with (D/'detector_candidates.csv').open(encoding='utf-8-sig',newline='') as stream:
        for r in csv.DictReader(stream):
            if str(r['finite_decode']).lower() in ('true','1','1.0'):
                candidates[int(r['frame_id'])].append((int(r['candidate_index']),float(r['carton_score']),
                    *[float(r[n]) for n in ('x1','y1','x2','y2')]))
    assert set(stage)==set(ids)
    R.mkdir(exist_ok=True)
    manifests=[]; evaluations=[]
    parent_files={}
    for path in (V/'frames.jsonl',V/'detections.jsonl',P/'supervision/visible_frames.jsonl',
                 P/'source_snapshot/frozen_visual/tracking_frozen.json'):
        parent_files[str(path.relative_to(P))]=sha(path)
    frozen=json.loads((P/'source_snapshot/frozen_visual/tracking_frozen.json').read_text())
    for i in ids:
        r,s,t=f[i],v[i],stage[i]
        assert r['source_step']==s['source_step'] and r['frame_uid']==s['frame_uid']
        assert s['valid'] and s['rgb_matches_online'] and s['depth_matches_online']
        image=checked(V/r['rgb_path'],r['rgb_sha256'])
        dep=checked(V/r['depth_path'],r['depth_sha256'])
        bgr=cv2.imread(str(image));assert bgr is not None
        rgb=cv2.cvtColor(bgr,cv2.COLOR_BGR2RGB)
        lab=cv2.cvtColor(bgr.astype('float32')/255,cv2.COLOR_BGR2LAB).astype('float64')
        depth=np.load(dep,allow_pickle=False)
        support=np.load(checked(V/r['support_path'],r['support_sha256']),allow_pickle=False)
        def mask(which):
            ref=s[which]
            return np.load(checked(P/ref['path'],ref['sha256']),allow_pickle=False).astype(bool)
        vis,project=mask('visible_mask'),mask('projected_mask')
        assert vis.shape==project.shape==depth.shape==support.shape
        h,w=vis.shape
        assert int(vis.sum())==s['visible_area_px'] and int(project.sum())==s['projected_area_px']
        # Nonshared pixels are reported in both directions to expose raster discrepancies.
        missing=int((project & ~vis).sum()); surplus=int((vis & ~project).sum())
        bg_radius=max(1,int(np.ceil(np.sqrt(vis.sum())/8)))
        # Fixed exterior ring with a 2-pixel guard; remove all pixels of the unoccluded projection.
        dist=cv2.distanceTransform((~vis).astype('uint8'),cv2.DIST_L2,cv2.DIST_MASK_PRECISE)
        bg=(dist>2)&(dist<=2+bg_radius)&~project
        assert bg.any() and vis.any()
        colors={**feature_summary(rgb,lab,vis,'target'),**feature_summary(rgb,lab,bg,'context')}
        delta=np.linalg.norm([colors[f'target_lab_{z}_mean']-colors[f'context_lab_{z}_mean'] for z in 'Lab'])
        geom=s['box_skin_fov_geometry']; x0,y0,x1,y1=geom['projected_box_uvuv']
        trunc=[n for n,q in [('left',x0<-.5),('right',x1>w-.5),('top',y0<-.5),('bottom',y1>h-.5)] if q]
        dr=vis&support
        valid=dr & np.isfinite(depth)&(depth>=frozen['depth_metric_min_m'])&(depth<=frozen['depth_metric_max_m'])
        box=gt_box(vis)
        bw,bh=box[2:]-box[:2]
        last=max(a for a in history if a<=i)
        man=dict(frame_id=i,frame_uid=r['frame_uid'],source_step=r['source_step'],simulation_time=r['source_time_s'],
          group='reference' if i in conf['positive_reference_ids'] else ('contact' if i>=1411 else 'precontact'),
          rgb_path=str(image),rgb_sha256=r['rgb_sha256'],depth_path=str(dep),depth_sha256=r['depth_sha256'],
          visible_gt_path=s['visible_mask']['path'],visible_gt_sha256=s['visible_mask']['sha256'],
          projected_gt_path=s['projected_mask']['path'],projected_gt_sha256=s['projected_mask']['sha256'],
          in_frame_full_projection_fraction=geom['fov_ratio'],full_envelope_px2=geom['full_area_px2'],
          envelope_in_frame_px2=geom['in_frame_area_px2'],unoccluded_in_frame_pixels=int(project.sum()),
          visible_pixels=int(vis.sum()),occluded_in_frame_pixels=missing,visible_outside_reference_pixels=surplus,
          visible_of_unoccluded=float((project&vis).sum()/project.sum()) if project.any() else None,
          fov_renderer_raster_ratio=s['fov_coverage_ratio'],printed_top_visible_px=s['printed_top_visible_pixels'],
          printed_top_projected_inframe_px=s['printed_top_projected_pixels'],optical_axis_depth_m=s['optical_axis_depth_m'],
          occluder_left_finger_pixels=s['occlusion_sources'].get('left_finger',0),occluder_right_finger_pixels=s['occlusion_sources'].get('right_finger',0),
          occluder_arm_pixels=s['occlusion_sources'].get('arm',0),occluder_support_pixels=s['occlusion_sources'].get('support',0),
          occluder_other_pixels=s['occlusion_sources'].get('other_scene',0),occluder_unidentified_pixels=s['occlusion_sources'].get('unidentified',0),
          truncation_state=geom['geometry_state'],crop_direction=','.join(trunc) or 'none',
          target_valid_depth_pixels=int(valid.sum()),target_depth_support_pixels=int(dr.sum()),
          target_depth_valid_over_support=float(valid.sum()/dr.sum()) if dr.any() else None,
          target_depth_valid_over_visible=float(valid.sum()/vis.sum()),target_depth_support_over_visible=float(dr.sum()/vis.sum()),
          original_schedule=r['detection_scheduled'],original_result=r['detection_status'],
          original_anchor=r['accepted_detector_anchor'],last_anchor_id=last,
          original_anchor_age_s=(r['source_step']-f[last]['source_step'])*.002)
        manifests.append(man)
        cand=np.array(candidates[i],float)
        assert len(cand) and np.isfinite(cand).all()
        overlap=box_iou(cand[:,2:],box); top=int(np.argmax(cand[:,1]))
        assert np.isclose(cand[top,1],float(t['max_carton_score']),atol=1e-7)
        matched=np.flatnonzero(overlap>=.50)
        best=int(matched[np.argmax(cand[matched,1])]) if len(matched) else None
        mref=t['accepted_mask_path']
        predmask=np.load(D/mref,allow_pickle=False).astype(bool) if mref else None
        mask_iou=float((predmask&vis).sum()/(predmask|vis).sum()) if predmask is not None else None
        ev={**man,'accepted_instance_mask_iou':mask_iou,'visible_x1':int(box[0]),'visible_y1':int(box[1]),'visible_x2_exclusive':int(box[2]),'visible_y2_exclusive':int(box[3]),
            'visible_bbox_w_px':int(bw),'visible_bbox_h_px':int(bh),'visible_bbox_aspect':float(bw/bh),
            'depth_median_m':float(np.median(depth[valid])) if valid.any() else None,'background_pixels':int(bg.sum()),
            'exterior_ring_width_px':bg_radius,'mean_colour_distance_Lab':float(delta),**colors,
            'max_carton_score':float(cand[top,1]),'max_score_index':int(cand[top,0]),'max_score_box_iou':float(overlap[top]),
            'boxes_iou_ge_half':len(matched),'best_matching_index':int(cand[best,0]) if best is not None else None,
            'best_matching_score':float(cand[best,1]) if best is not None else None,
            'best_matching_box_iou':float(overlap[best]) if best is not None else None,'max_geometric_box_iou':float(max(overlap)),
            'after_conf':int(t['after_conf']),'after_nms':int(t['after_nms']),
            'legal_anchor_diagnostic':t['legal_anchor'],'terminal_stage':t['terminal_stage'],
            'prediction_depth_valid_ratio':t['prediction_depth_valid_ratio']}
        evaluations.append(ev)
    write_csv(D/'frame_manifest.csv',manifests)
    write_csv(D/'detection_score_vs_visibility.csv',evaluations)
    subsets={'all':evaluations,'reference':evaluations[:4],'late':evaluations[4:],'contact':evaluations[-13:]}
    associations=[]
    for label,rows in subsets.items():
        for key in ('visible_pixels','visible_bbox_w_px','visible_bbox_h_px','in_frame_full_projection_fraction','mean_colour_distance_Lab','occluded_in_frame_pixels'):
            x=[r[key] for r in rows]; y=[r['max_carton_score'] for r in rows]
            rho=float(np.corrcoef(rank(x),rank(y))[0,1]) if len(set(x))>1 and len(set(y))>1 else None
            associations.append(dict(subset=label,exposures=len(x),physical_sources=1,metric=key,
                                    score='max_carton_score',spearman_rho=rho))
    write_csv(R/'descriptive_associations.csv',associations)
    inp={'archive':str(P),'parent_files':parent_files,'seal_sha256':sha(seal),'postseal_table_sha256':{n:sha(D/n) for n in (
        'detector_candidates.csv','detector_stage_audit.csv','configs/fixed_exposures.json','frame_manifest.csv','detection_score_vs_visibility.csv')},
        'count':len(evaluations),'source_groups':1,'status':'PASS'}
    (R/'metric_provenance.json').write_text(json.dumps(inp,ensure_ascii=False,indent=2)+'\n')
if __name__=='__main__':
    main()
